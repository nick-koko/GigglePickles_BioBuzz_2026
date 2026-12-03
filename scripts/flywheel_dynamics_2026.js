/* Offline companion to flywheel_dynamics_2026.py; no hardware/network APIs. */
(function (host) {
  'use strict';
  const RAD = 2 * Math.PI / 60;
  const defaults = {
    target_rpm: 3196, kp: .0009, ks: .09, kv: .000134,
    up_slew_per_s: 1.5, down_slew_per_s: 1.5, ff_gain_min: 1,
    ff_gain_max: 1.05, nominal_v: 12.5, voltage_filter_tau_s: .5,
    boost_start_floor: .75, boost_end_floor: .75, boost_delay_s: .18,
    boost_duration_s: .5, boost_voltage_scaled: false, boost_bypasses_slew: true,
    overspeed_taper_rpm: 0, period_s: .033, feed_s: 2,
    boost_command_lag_periods: 1, startup_profile:false, startup_up_per_s:10,
    startup_down_per_s:6, startup_threshold_rpm:200,startup_max_s:2,startup_exit_max_slope_rpm_s:200,
    gate_command_delay_s:0,gate_open_delay_s:0,gate_wait_extra_s:0,feeder_output_delay_s:0
  };
  const clip = (x, lo, hi) => Math.max(lo, Math.min(hi, x));
  const drag = (plant, omega) => plant.drag_nm + (plant.viscous_drag_nm_s_rad || 0) * Math.max(0, omega);
  function traceFunction(value) {
    if(typeof value==='function')return value;
    if(typeof value==='number')return ()=>value;
    if(!Array.isArray(value)||!value.length||value.some((p,i)=>p.length!==2||!p.every(Number.isFinite)||(i>0&&p[0]<=value[i-1][0])))
      throw Error('Trace must contain finite, strictly increasing time/value pairs');
    return t=>{let lo=0,hi=value.length;while(lo<hi){const mid=(lo+hi)>>1;if(value[mid][0]<=t)lo=mid+1;else hi=mid;}
      if(lo===0)return value[0][1];if(lo===value.length)return value[lo-1][1];
      const a=value[lo-1],b=value[lo];return a[1]+(b[1]-a[1])*(t-a[0])/(b[0]-a[0]);};
  }
  function simulate(plant, settings, load, voltage=12.5, duration=3.5, h=.001, initial={}) {
    const c = {...defaults, ...settings};
    const initialRPM=initial.initial_rpm||0,change=initial.target_change_s||0,ramp=initial.target_ramp_s||0;
    const traced=initial.target_trace===undefined?null:traceFunction(initial.target_trace);
    const targetAt=t=>traced?traced(t):initial.initial_target_rpm===undefined ? c.target_rpm :
      initial.initial_target_rpm+clip(ramp?(t-change)/ramp:Number(t>=change),0,1)*(c.target_rpm-initial.initial_target_rpm);
    const voltageAt=traceFunction(voltage),feed=c.feed_s+c.gate_command_delay_s+c.gate_open_delay_s+c.gate_wait_extra_s;
    let w=initialRPM*RAD, sensor=w, measured=w, power=initial.initial_power||0, request=power, floor=0;
    let filteredV=voltageAt(0), nextControl=0, previousControl=0, nextOutput=0;
    const history=[w], rows=[];
    let startup=c.startup_profile&&initialRPM<c.startup_threshold_rpm,stableSince=null,lastMeasured=initialRPM,handoff=null;
    let inBandSince=null, readyAt=null;
    const amps=load.amplitudes_nm, centers=load.centers_s, widths=load.widths_s;
    const gain=load.strength===undefined ? 1 : load.strength;
    const shift=load.shift_s || 0;
    const lo=Math.min(...centers.map((x,i)=>x-3*widths[i]))+shift;
    const hi=Math.max(...centers.map((x,i)=>x+3*widths[i]))+shift;
    const sumLoad=amps.map(()=>0), sumRPM=amps.map(()=>0), energy=amps.map(()=>0);
    let squared=0, totalLoad=0, minRPM=Infinity, maxRPM=0, fullPower=0,timeError2=0,contactSeconds=0;
    for(let n=0;n<=Math.ceil(duration/h);n++) {
      const t=Math.min(n*h,duration);
      const position=Math.max(0,n-(plant.sensor_delay_s||0)/h);
      const left=Math.min(Math.floor(position),history.length-1),right=Math.min(left+1,history.length-1);
      const fraction=position-left;
      measured=history[left]*(1-fraction)+history[right]*fraction;
      const target=targetAt(t);
      const v=voltageAt(t);
      if(!Number.isFinite(v)||v<=0||!Number.isFinite(target)||target<=0||target>6000)throw Error('Invalid voltage or enabled RPM trace');
      if(t+1e-10>=nextControl) {
        const dt=t===0 ? c.period_s : t-previousControl;
        filteredV+=dt/(c.voltage_filter_tau_s+dt)*(v-filteredV);
        const mrpm=measured/RAD;
        if(t<feed && t>=change+ramp) {
          if(Math.abs(mrpm-target)>75) inBandSince=null;
          else if(inBandSince===null) inBandSince=t;
          else if(readyAt===null && t-inBandSince>=.15) readyAt=t;
        }
        if(startup) {
          const stable=Math.abs(mrpm-target)<=50 && Math.abs(mrpm-lastMeasured)/dt<=c.startup_exit_max_slope_rpm_s;
          stableSince=stable ? (stableSince===null?t:stableSince) : null;
          if(t>=c.startup_max_s || t>=feed || (stableSince!==null && t-stableSince>=.15)){
            startup=false;handoff=t;
          }
        }
        const vg=clip(c.nominal_v/Math.max(1,filteredV),c.ff_gain_min,c.ff_gain_max);
        const ff=(c.ks+c.kv*target)*vg;
        request=clip(c.kp*(target-mrpm)+ff,0,1);
        const elapsed=t-feed-c.boost_command_lag_periods*c.period_s;
        const active=c.boost_duration_s>0 && c.boost_start_floor+c.boost_end_floor>0 &&
          c.boost_delay_s<=elapsed && elapsed<c.boost_delay_s+c.boost_duration_s;
        floor=0;
        if(active) {
          const ratio=(elapsed-c.boost_delay_s)/c.boost_duration_s;
          floor=c.boost_start_floor+ratio*(c.boost_end_floor-c.boost_start_floor);
          if(c.boost_voltage_scaled) floor*=c.nominal_v/Math.max(1,filteredV);
          floor=clip(floor,0,1);
          if(c.overspeed_taper_rpm>0) {
            const a=clip((target+c.overspeed_taper_rpm-mrpm)/c.overspeed_taper_rpm,0,1);
            floor=request+Math.max(0,floor-request)*a;
          }
        }
        const wanted=Math.max(request,floor);
        power=active && c.boost_bypasses_slew ? wanted :
          clip(wanted,power-(startup?c.startup_down_per_s:c.down_slew_per_s)*dt,
            power+(startup?c.startup_up_per_s:c.up_slew_per_s)*dt);
        power=clip(power,0,1);
        lastMeasured=mrpm;
        previousControl=t;nextControl+=c.period_s;
      }
      const rpm=w/RAD;
      const torque=amps.map((a,i)=>t<feed?0:gain*a*Math.exp(-.5*((t-feed-centers[i]-shift)/widths[i])**2)*
                            Math.max(0,w)/(load.reference_rpm*RAD));
      const tau=torque.reduce((a,b)=>a+b,0);
      if(Math.max(0,lo)<=t-feed && t-feed<=hi) {
        minRPM=Math.min(minRPM,rpm);maxRPM=Math.max(maxRPM,rpm);
        timeError2+=h*(rpm-target)**2;contactSeconds+=h;
        if(power>=.99) fullPower+=h;
        squared+=tau*h*(rpm-target)**2;totalLoad+=tau*h;
        torque.forEach((v,i)=>{sumLoad[i]+=v*h;sumRPM[i]+=v*h*rpm;energy[i]+=v*h*w;});
      }
      if(t+1e-10>=nextOutput) {
        rows.push({t_s:t,physical_rpm:rpm,measured_rpm:measured/RAD,power,
          controller_request:request,boost_floor:floor,voltage:v,filtered_v:filteredV,load_nm:tau,target_rpm:target,
          feed_phase:t<c.feed_s?'BEFORE_REQUEST':t<feed?'GATE_PREPARATION':'FEEDING',
          startup_active:startup,estimated_drive_current_a:Math.max(0,power*v-plant.ke_v_s_rad*w)/plant.resistance_ohm});
        nextOutput+=.01;
      }
      if(t>=duration)break;
      const step=Math.min(h,duration-t);
      const drive=plant.kt_nm_a/plant.resistance_ohm*Math.max(0,power*v-plant.ke_v_s_rad*w);
      w=Math.max(0,w+step*(drive-drag(plant,w)-tau)/plant.inertia_kg_m2);
      sensor+=-Math.expm1(-step/Math.max(.0001,plant.sensor_tau_s))*(w-sensor);
      history.push(sensor);
    }
    const proxy=sumLoad.map((den,i)=>den>0 ? sumRPM[i]/den : null);
    const sum=a=>a.reduce((x,y)=>x+y,0);
    const before=rows.filter(r=>r.t_s<feed);
    const summary={
      contact_window_rms_error_rpm:contactSeconds>0 ? Math.sqrt(timeError2/contactSeconds) : null,
      load_weighted_rms_error_rpm:totalLoad>0 ? Math.sqrt(squared/totalLoad) : null,
      load_weighted_mean_rpm:sum(sumLoad)>0 ? sum(sumRPM)/sum(sumLoad) : null,
      contact_proxy_rpms:proxy,
      contact_proxy_range_rpm:proxy.every(v=>v!==null) ? Math.max(...proxy)-Math.min(...proxy) : null,
      min_contact_rpm:Number.isFinite(minRPM)?minRPM:null,max_contact_rpm:maxRPM,
      load_work_j:sum(energy),full_power_during_contact_s:fullPower,
      shot_request_s:c.feed_s,gate_command_s:c.feed_s+c.gate_command_delay_s,feed_command_s:feed,
      feeder_output_s:feed+c.feeder_output_delay_s,
      contact_start_s:feed+Math.max(0,lo),contact_end_s:feed+hi,startup_handoff_s:handoff,
      measured_ready_75rpm_150ms_s:readyAt,
      peak_estimated_drive_current_a:Math.max(...rows.map(r=>r.estimated_drive_current_a))
    };
    if(before.length) {
      summary.rpm_at_feed=rows.reduce((a,b)=>Math.abs(a.t_s-feed)<=Math.abs(b.t_s-feed)?a:b).physical_rpm;
      summary.pre_feed_peak_rpm=Math.max(...before.map(r=>r.physical_rpm));
      const eligible=before.filter(r=>r.t_s>=change+ramp);
      summary.first_within_50_s=(eligible.find(r=>Math.abs(r.physical_rpm-r.target_rpm)<=50)||{}).t_s ?? null;
      summary.settled_within_50_s=(eligible.find((r,i)=>feed-r.t_s>=.25 && eligible.slice(i).every(s=>Math.abs(s.physical_rpm-s.target_rpm)<=50))||{}).t_s ?? null;
    }
    return {settings:c,rows,summary};
  }

  const controllerPresets={
    current:{down:1.5,up:1.5,boost:.75,boostEnd:.75,delay:.18,duration:.5,
      scaleBoost:false,ffMin:1,ffMax:1.05,taper:0,kp:.0009,startup:false,startUp:10,startDown:6},
  };
  controllerPresets['startup-only']={...controllerPresets.current,startup:true};
  controllerPresets['startup-scaled']={...controllerPresets['startup-only'],scaleBoost:true,ffMin:.9};
  controllerPresets.down={...controllerPresets.current,down:3};
  controllerPresets.scaled={...controllerPresets.current,scaleBoost:true,ffMin:.9};
  controllerPresets.combined={...controllerPresets.scaled,down:3};
  controllerPresets['earlier-ramp']={...controllerPresets.combined,boost:.8,boostEnd:.9,delay:.04,taper:100};
  controllerPresets.MODEL_CANDIDATE={...controllerPresets.current,startup:true,startUp:6,startDown:6,
    ffMin:.90,ffMax:1.10,scaleBoost:true,boost:.80,boostEnd:.90,delay:.04,taper:100};
  controllerPresets['tested-startup']={...controllerPresets.current,startup:true,startUp:6,startDown:6,ffMin:.90,ffMax:1.10};
  controllerPresets.historical={...controllerPresets.current,gateDelay:0,gateExtra:0,period:.033};
  controllerPresets['current-code']={...controllerPresets.MODEL_CANDIDATE,gateDelay:.1,gateExtra:.039,period:.039};
  controllerPresets['last-tested']={...controllerPresets['current-code']};
  for(const preset of Object.values(controllerPresets))Object.assign(preset,{gateDelay:preset.gateDelay??0,gateExtra:preset.gateExtra??0,period:preset.period??.033});
  const stateDefaults={...controllerPresets['current-code'],reference:'current-code',referenceLoad:'0.60',candidateLoad:'0.60',showVariation:false,
    weights:4,strength:1,shift:0,fourthShiftMs:0,width:1,feed:2,view:'sequence',preset:'current-code',showPower:true,
    calibration:'startup',aScenario:'auto-start',aVoltage:13.8,aInitial:0,aTarget:3100,aRamp:0,
    bScenario:'tele-late',bVoltage:11.8,bInitial:3150,bTarget:3350,bRamp:1};
  function compare(model,state={}) {
    const s={...stateDefaults,...state};
    const base=s.calibration==='startup' && model.startup_plant ? model.startup_plant : model.plant;
    const plant={...base,inertia_kg_m2:base.inertia_kg_m2+
      (s.weights-base.calibrated_weight_count)*base.weight_inertia_kg_m2};
    const evidence=model.feeder_evidence||{feeder_profiles:{},recorded_traces:[]};
    const cohort=id=>evidence.feeder_profiles[id];
    const adjust=load=>({...load,strength:s.strength,shift_s:s.shift,
      centers_s:load.centers_s.map((t,i)=>i===3?t+s.fourthShiftMs/1000:t),
      widths_s:load.widths_s.map(x=>x*s.width),amplitudes_nm:load.amplitudes_nm.map(x=>x/s.width)});
    const referenceLoad=adjust(cohort(s.referenceLoad)?.profile||model.load);
    const candidateLoad=adjust(cohort(s.candidateLoad)?.profile||model.load);
    const baseline=model.controller_baselines?.[s.reference];
    const referenceSettings=baseline?.controller||defaults;
    const candidateSettings={down_slew_per_s:s.down,up_slew_per_s:s.up,
      kp:s.kp,ff_gain_min:s.ffMin,ff_gain_max:s.ffMax,boost_start_floor:s.boost,
      boost_end_floor:s.boostEnd,boost_delay_s:s.delay,boost_duration_s:s.duration,
      boost_voltage_scaled:s.scaleBoost,overspeed_taper_rpm:s.taper,
      startup_profile:s.startup,startup_up_per_s:s.startUp,startup_down_per_s:s.startDown,
      gate_open_delay_s:s.gateDelay,gate_wait_extra_s:s.gateExtra,period_s:s.period};
    const panels=['a','b'].map(prefix=>{
      const recorded=evidence.recorded_traces.find(x=>'recorded:'+x.id===s[prefix+'Scenario']);
      const voltage=recorded?recorded.points.map(p=>[p[0],p[2]]):s[prefix+'Voltage'];
      const initialRPM=recorded?recorded.initial_rpm:s[prefix+'Initial'];
      const target=recorded?recorded.points[0][1]:s[prefix+'Target'];
      const firstVoltage=traceFunction(voltage)(0);
      const initial={initial_rpm:initialRPM,
        initial_power:recorded?recorded.initial_power:initialRPM>0?clip((plant.ke_v_s_rad*initialRPM*RAD+
          drag(plant,initialRPM*RAD)*plant.resistance_ohm/plant.kt_nm_a)/firstVoltage,0,1):0};
      if(recorded)initial.target_trace=recorded.points.map(p=>[p[0],p[1]]);
      else if(initialRPM>0)Object.assign(initial,{initial_target_rpm:initialRPM,target_change_s:.5,target_ramp_s:s[prefix+'Ramp']});
      const timing=recorded?{feed_s:recorded.request_s,gate_command_delay_s:recorded.gate_command_delay_s,
        gate_open_delay_s:recorded.gate_delay_s,gate_wait_extra_s:recorded.gate_wait_extra_s}: {feed_s:s.feed};
      const duration=recorded?recorded.points.at(-1)[0]:Math.max(3.5,s.feed+s.gateDelay+s.gateExtra+1);
      const current=simulate(plant,{...referenceSettings,target_rpm:target,...timing},referenceLoad,voltage,duration,.001,initial);
      const c={...candidateSettings,target_rpm:target,...timing};
      const candidate=simulate(plant,c,candidateLoad,voltage,duration,.001,initial);
      let variation=null;
      if(s.showVariation&&cohort(s.candidateLoad)) {
        const simulations=cohort(s.candidateLoad).observed_profiles.map(p=>simulate(plant,c,adjust(p.profile),voltage,duration,.001,initial));
        const percentile=(a,q)=>{a.sort((x,y)=>x-y);const x=(a.length-1)*q,i=Math.floor(x);return a[i]+(a[Math.min(i+1,a.length-1)]-a[i])*(x-i);};
        variation=candidate.rows.map((r,i)=>{const a=simulations.map(x=>x.rows[i].physical_rpm);return [percentile([...a],.1),percentile(a,.9)];});
      }
      return {prefix,initialRPM,target,voltage:firstVoltage,current,candidate,recorded,variation,duration,
        referenceLabel:baseline?.label||'Historical controller'};
    });
    return {state:s,panels};
  }
  function chartConfig(result,quantity='rpm') {
    const s=result.state, full=s.view==='sequence';
    const sets=result.panels.map(panel=>panel.current.rows.map((r,i)=>{
      const b=panel.candidate.rows[i];
      const values=quantity==='rpm'?[r.t_s,r.physical_rpm,b.physical_rpm,r.target_rpm]:
        [r.t_s,100*r.power,100*b.power,100*Math.max(b.controller_request,b.boost_floor)];
      if(quantity==='rpm'&&s.showVariation)values.push(...(panel.variation?.[i]||[b.physical_rpm,b.physical_rpm]));
      if(quantity==='rpm'&&result.panels.some(x=>x.recorded))values.push(panel.recorded?traceFunction(panel.recorded.points.map(p=>[p[0],p[3]]))(r.t_s):null);
      if(quantity==='power'&&result.panels.some(x=>x.recorded))values.push(panel.recorded?100*traceFunction(panel.recorded.points.map(p=>[p[0],p[4]]))(r.t_s):null);
      return values;
    }).filter(r=>full || panel.candidate.summary.feed_command_s-.15<=r[0] && r[0]<=panel.candidate.summary.feed_command_s+.85));
    const values=sets.flatMap(rows=>rows.flatMap(r=>r.slice(1))).filter(Number.isFinite);
    const ylo=quantity==='power'||full?0:Math.floor((Math.min(...values)-100)/100)*100;
    const yhi=quantity==='power'?100:Math.ceil((Math.max(...values)+100)/100)*100;
    const series=quantity==='rpm'?['Reference controller','Candidate','RPM target']:['Reference output','Candidate output','Candidate request'];
    if(quantity==='rpm'&&s.showVariation)series.push('Candidate fitted P10','Candidate fitted P90');
    if(quantity==='rpm'&&result.panels.some(x=>x.recorded))series.push('Logged encoder RPM');
    if(quantity==='power'&&result.panels.some(x=>x.recorded))series.push('Logged power output');
    return {charts:result.panels.map((panel,i)=>({id:'flywheel-'+quantity+'-'+panel.prefix,
      title:panel.prefix.toUpperCase()+' · '+panel.voltage.toFixed(1)+' V · '+panel.initialRPM+' → '+panel.target+' RPM',
      description:quantity==='rpm'?panel.referenceLabel+'. Request '+panel.candidate.summary.shot_request_s.toFixed(3)+' s; feed '+panel.candidate.summary.feed_command_s.toFixed(3)+' s. Fitted variation is descriptive, not scoring confidence.':
        'Motor power commands, percent. Candidate request includes boost before slew. Same time scale as RPM.',
      height:quantity==='rpm'?300:200,columns:['Seconds',...series],rows:sets[i],
      spec:{type:'line',x:'Seconds',y:series,xLabel:'Seconds after enable / scenario start',
        yLabel:quantity==='rpm'?'Estimated wheel RPM':'Power command (%)',startAtZero:false,
        yDomain:[ylo,yhi],xDomain:full?[0,Math.max(...result.panels.map(p=>p.duration))]:
          [Math.max(0,Math.min(...result.panels.map(p=>p.candidate.summary.feed_command_s))-.15),Math.max(...result.panels.map(p=>p.candidate.summary.feed_command_s))+.85],
        showLegend:true,valueDecimals:0}}))};
  }
  const api={defaults,stateDefaults,controllerPresets,traceFunction,simulate,compare,chartConfig};
  if(typeof module!=='undefined' && module.exports)module.exports=api;
  host.FlywheelModel2026=api;
})(typeof globalThis!=='undefined'?globalThis:this);
