/* Offline BIOBUZZ team strategy planner. No robot commands or network requests. */
(function (root) {
  'use strict';
  const VERSION=1, STORE='pickles.biobuzz.strategy.v1';
  const DEFAULTS=Object.freeze({step:0,phase:'teleop',routeFocus:'all',team:'Giggle Pickles',partner:'Partner',match:'',alliance:'red',matchType:'qualification',expected:'unknown',priority:'rp',opponent:'mixed',expectDefense:false,partnerAuto:'unknown',autoReliable:'unconfirmed',autoChoice:'auto',partnerTeleop:'unknown',partnerCadence:'fast',teleopChoice:'auto',ourSide:'left',closeSpot:'flower',partnerSpot:'fourth',pressureRole:'ours',underHiveCleared:false,hiveFace:'near',opponentHiveFace:'near',autoTips:2,balls:4,partnerBalls:0,parkCall:15,bothLeave:true,autoPark:true,bothPark:true,agreeAuto:false,agreeLanes:false,agreeCalls:false,agreePark:false,notes:''});
  const ENUMS={phase:['auton','teleop','endgame'],routeFocus:['all','collect','travel','shoot','exit'],alliance:['red','blue'],matchType:['qualification','playoff'],expected:['win','close','lose','unknown'],priority:['rp','win'],opponent:['mixed','stationary','mobile'],partnerAuto:['unknown','park','preloads','eight'],autoReliable:['unconfirmed','confirmed'],autoChoice:['auto','solo','eight','preloads'],partnerTeleop:['unknown','weak','stationary','mobile','turret'],partnerCadence:['fast','slow'],teleopChoice:['auto','horizontal','vertical','defense','pressure'],ourSide:['left','right'],closeSpot:['flower','second'],partnerSpot:['middle','fourth'],pressureRole:['ours','partner'],hiveFace:['near','far'],opponentHiveFace:['near','far']};
  const LABELS={horizontal:'Close lane + field scavenger',vertical:'Left / right field split',defense:'One scores. One holds a zone.',pressure:'Take the spot. Keep scoring.'};
  const AUTO={
    solo:{title:'Close start · 2.5-tip solo plan',mode:'solo',partner:'Leave the wall, then park in the agreed pocket. Keep our collection and fallback corridor clear.',steps:['Shoot the close-side opening load.','Collect and cycle both sides using the solo routine.','Use AprilTag hive checks to choose the next scoring side.','If a tip is missed, take the recovery branch to protect the two-tip target.','Park; tell the drive team how many tips actually completed.'],contract:'Partner parks and does not collect or shoot into our cycle. Our robot owns the recovery work.'},
    eight:{title:'Close start · partner supplies eight',mode:'eight',partner:'Reliably deliver eight balls into the agreed hive opening, then clear the shared corridor and park.',steps:['Start close and shoot our preloads.','Collect only the agreed close-side balls.','Partner supplies eight reliable shots on their assigned side.','Let the AprilTag decision confirm the hive state; use the help/recovery branch if needed.','Park and hand off the actual tip count and hive face.'],contract:'Three tips is the stretch outcome if the planned shots make it. Confirm partner accuracy and timing before selecting this plan.'},
    preloads:{title:'Far start · partner shoots 3–4, then parks',mode:'preloads',partner:'Shoot the agreed 3–4 preload balls, call/confirm the planned timing before Play, then park out of our route.',steps:['Partner handles the close-side 3–4-ball opening, then parks.','Our robot starts far and collects the remaining assigned balls.','Complete our two-tip contribution toward the three-tip alliance target.','Use AprilTag checks and the recovery branch to protect at least two completed alliance tips.','Park and hand off the actual hive state.'],contract:'Partner must stop after the agreed preload role. Confirm the far routine’s partner-preloads-only Init selection and timing.'}
  };
  function esc(v){return String(v).replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));}
  function clean(input={}){
    if(!input||typeof input!=='object'||Array.isArray(input))input={};
    const s={...DEFAULTS};
    for(const k of Object.keys(s)){
      if(!Object.prototype.hasOwnProperty.call(input,k))continue;
      const v=input[k];
      if(ENUMS[k]){if(ENUMS[k].includes(v))s[k]=v;}
      else if(typeof s[k]==='boolean'){if(typeof v==='boolean')s[k]=v;}
      else if(typeof s[k]==='string'){if(typeof v==='string')s[k]=v.slice(0,k==='notes'?2000:80);}
      else if(typeof v==='number'&&Number.isFinite(v)){
        const bounds={step:[0,3],autoTips:[0,3],balls:[0,4],partnerBalls:[0,4],parkCall:[5,40]}[k];
        if(bounds)s[k]=Math.max(bounds[0],Math.min(bounds[1],Math.round(v)));
      }
    }
    return s;
  }
  function recommendedAuto(s){return s.autoReliable!=='confirmed'?'solo':s.partnerAuto==='eight'?'eight':s.partnerAuto==='preloads'?'preloads':'solo';}
  function recommendedTeleop(s){
    if(['weak','unknown'].includes(s.partnerTeleop))return 'defense';
    if(s.opponent==='stationary'&&(s.matchType==='playoff'||s.priority==='win'))return 'pressure';
    return s.partnerTeleop==='turret'?'vertical':'horizontal';
  }
  function buildPlan(input){
    const s=clean(input),autoRec=recommendedAuto(s),teleRec=recommendedTeleop(s);
    const auto=s.autoChoice==='auto'?autoRec:s.autoChoice,tele=s.teleopChoice==='auto'?teleRec:s.teleopChoice;
    const warnings=[];
    if(auto==='eight'&&(s.partnerAuto!=='eight'||s.autoReliable!=='confirmed'))warnings.push('The close/partner-eight routine needs eight consistent partner shots. Confirm that commitment or use the solo plan.');
    if(auto==='preloads'&&(s.partnerAuto!=='preloads'||s.autoReliable!=='confirmed'))warnings.push('The far routine expects a reliable 3–4-ball partner opening followed by parking. Confirm the timing and route.');
    if(['horizontal','vertical','pressure'].includes(tele)&&['weak','unknown'].includes(s.partnerTeleop))warnings.push('This plan needs two useful scorers. Partner scoring is unconfirmed; keep the one-scorer/zone-defense fallback ready.');
    if(tele==='vertical'&&!s.underHiveCleared)warnings.push('Vertical shooting lanes are a practice draft. The diagram uses perimeter travel; the under-hive option stays off until clearance is tested.');
    const bothShoot=tele!=='defense';
    const cadence=bothShoot&&s.partnerCadence==='fast';
    const how={
      horizontal:{why:s.partnerTeleop==='stationary'?'A stationary partner gets a repeatable middle or fourth-row shooting pocket while we cycle the close lane.':'One robot harvests the close lane; the other keeps collecting the rest of the field.',ours:'Own loose-ball groups in the close lane. Shoot by the left flower or from right-wall row 2, then clear the pocket.',partner:'Scavenge the rest of the field. Use the agreed middle pocket or right-wall row 4; call every crossing into the close lane.',steps:['Collect the nearest useful group inside your assigned area.','Return by the agreed outer corridor. Call before crossing the other robot’s lane.','Stage at your assigned pocket and confirm the upward-facing cell.','Call your volley, shoot, then call CLEAR and leave promptly.','Recollect nearby groups; use the fallback lane if your area is empty.']},
      vertical:{why:'Two fast cyclers stay productive with left/right ownership and access to loose groups beyond the close lane.',ours:`Own the ${s.ourSide} half across both ends for collection, including opponent-side loose groups. Keep your return corridor on that side.`,partner:`Own the ${s.ourSide==='left'?'right':'left'} half. Do not cross for a single ball while the other robot is cycling.`,steps:['Collect groups on your assigned left/right half.','The robot with the direct active-cell approach uses the row-2 pocket.','The other uses the agreed front-of-goal or row-4 pocket; verify these draft lanes at practice.','Use a perimeter bypass unless the under-hive route has been proven clear. Call UNDERPASS before entering it.','After a tip, announce the new face and swap the agreed shooting roles without both crossing at once.']},
      defense:{why:'One reliable scoring robot keeps its cycle; the partner delays opponents from a fixed approach zone.',ours:'Collect useful groups anywhere and take the shortest clear return to a practiced shooting spot. Keep cycling.',partner:'Patrol the approach on the opponent’s upward-facing side. Slide back and forth across that lane; keep an escape path and do not chase.',steps:['Pick a short patrol line between the opponent and their preferred scoring approach.','Move sideways to hold the lane; do not follow them around the field.','When they leave your zone, reset to the patrol line.','Keep our collector’s return route open and call any crossing.','When the opponent hive changes sides, call the new patrol zone.']},
      pressure:{why:'Use their favorite stationary launch pocket while still adding our own score, forcing them to find a less comfortable position.',ours:s.pressureRole==='ours'?'Occupy their preferred shooting spot only while you can keep scoring into our own hive.':'Keep our normal collection-to-shot cycle moving while the partner takes the spot.',partner:s.pressureRole==='partner'?'Occupy their preferred shooting spot and keep scoring into our own hive.':'Keep collecting and scoring; do not wait beside the pressure robot.',steps:['Agree which robot takes the preferred opponent spot and which keeps cycling.','The pressure robot must have a practiced shot into our own hive from that position.','Collect nearby groups and keep scoring. This is productive spot occupation, not idle camping.','If the opponent moves away, hold the agreed useful pocket; do not turn this into a chase.','If the spot stops producing our score, call SWITCH and return to normal split cycling.']}
    }[tele];
    const parkingPoints=(s.bothLeave?6:0)+(s.autoPark?5:0)+(s.bothPark?10:0);
    const endgame=s.matchType==='playoff'&&s.balls>=3
      ?{title:'Playoffs: prioritize the loaded scoring chance',text:'Team rule: with three or more balls, take the final scoring opportunity instead of abandoning it to park. The coach still checks whether the shot can finish before time expires.',action:'FINAL LOAD → SCORE',park:false}
      :{title:'Finish the cycle. Go park.',text:s.matchType==='playoff'?'With fewer than three balls at the decision point, follow the agreed park call. Keep the partner’s parking pocket open.':`At the agreed ${s.parkCall}-second call, stop starting long collection trips, finish only a feasible cycle, and park both robots.`,action:'PARK CALL → BOTH PARK',park:true};
    const qualification=s.matchType==='qualification';
    const partnerParks=!(s.matchType==='playoff'&&s.partnerBalls>=3);
    return {s,autoRec,teleRec,auto,tele,autoPlan:AUTO[auto],title:LABELS[tele],...how,warnings,bothShoot,cadence,parkingPoints,parkingPotential:parkingPoints>=16,partnerParks,remainingTips:Math.max(0,7-s.autoTips),endgame,qualification,
      rpPotential:qualification?(s.expected==='win'?6:s.expected==='lose'?3:s.expected==='close'?4:6):null,
      calls:[['READY FOUR','A full load is staged. Confirm the active face and who shoots next.'],['SHOOTING',cadence?'Fast volleys alternate. The other robot holds its start until the agreed clear call.':'Announce the start; the other robot watches the hive and keeps its route clear.'],['CLEAR','Volley is finished. Leave the pocket and release it to the other robot.'],['HIVE FLIPPING','Pause launches, confirm the next upward-facing cell, then resume.'],['CROSSING / UNDERPASS','Name the lane before entering it. One robot passes; the other yields.'],['PARK CALL',`${s.parkCall} seconds is the planning call. Announce your pocket and leave room for both robots.`]]};
  }
  const C={ours:'#c2f46a',partner:'#55caff',opponent:'#ff909d',gold:'#f6ce78',ink:'#142d2a'};
  const pos=([x,y])=>`${x.toFixed(2)},${(144-y).toFixed(2)}`;
  function route(points,color,id,focus='all',kind='travel',dash=false){const dim=focus!=='all'&&focus!==kind;return `<polyline data-route="${kind}" points="${points.map(pos).join(' ')}" fill="none" stroke="${color}" stroke-width="1.35" stroke-linecap="round" stroke-linejoin="round" opacity="${dim?.18:.95}" ${dash?'stroke-dasharray="2 1.6"':''} marker-end="url(#${id}-${color===C.partner?'p':color===C.gold?'g':'a'})"/>`;}
  function pin(x,y,label,color){return `<g><circle cx="${x}" cy="${144-y}" r="3.7" fill="${color}" stroke="#17372b" stroke-width=".5"/><text x="${x}" y="${145.2-y}" text-anchor="middle" fill="#102d27" font-family="system-ui" font-size="3.1" font-weight="800">${esc(label)}</text></g>`;}
  function text(x,y,label,color='#f7fff2',anchor='start'){return `<text x="${x}" y="${144-y}" text-anchor="${anchor}" fill="${color}" stroke="#172526" stroke-width="1.1" paint-order="stroke" font-family="system-ui" font-size="3.1" font-weight="700">${esc(label)}</text>`;}
  function pocket(x,y,color){return `<circle cx="${x}" cy="${144-y}" r="6.5" fill="${color}" fill-opacity=".12" stroke="${color}" stroke-width=".65" stroke-dasharray="1 1"/>`;}
  function loop(collector,shot,color,id,focus){
    const left=shot[0]<72,cx=left?24:120,out=left?17:127;
    return pocket(...collector,color)+route([collector,[cx,collector[1]],[cx,shot[1]],shot],color,id,focus,'travel')
      +route([shot,[out,shot[1]],[out,collector[1]],collector],color,id,focus,'exit',true)
      +pin(...collector,'1',color)+pin(...shot,color===C.ours?'A':'P',color);
  }
  function layout(plan){
    const s=plan.s,near=s.hiveFace==='near',goal=[60,near?60:84];
    let ours,partner,collectA,collectP;
    if(plan.tele==='horizontal'){
      ours=s.closeSpot==='flower'?[12,36]:[132,36];partner=s.partnerSpot==='middle'?[60,near?36:112]:[132,84];collectA=[38,18];collectP=[110,120];
    }else if(plan.tele==='vertical'){
      const left=s.ourSide==='left';ours=[left?12:132,near?36:84];partner=s.partnerSpot==='middle'?[60,near?36:112]:[left?132:12,near?84:36];collectA=[left?28:112,near?18:124];collectP=[left?112:28,near?124:18];
    }else if(plan.tele==='pressure'){
      const pressureNear=s.opponentHiveFace==='near',pressure=[84,pressureNear?36:112],cycler=[12,near?36:108];ours=s.pressureRole==='ours'?pressure:cycler;partner=s.pressureRole==='partner'?pressure:cycler;collectA=s.pressureRole==='ours'?[110,pressureNear?18:126]:[28,near?18:126];collectP=s.pressureRole==='partner'?[110,pressureNear?18:126]:[28,near?18:126];
    }else{ours=[near?42:36,near?18:124];partner=[104,near?40:104];collectA=[28,near?24:120];collectP=null;}
    return {ours,partner,collectA,collectP,goal};
  }
  function renderField(plan,phase,data,options={}){
    const s=plan.s,id=`field-${phase}${options.suffix||''}`,focus=options.focus||s.routeFocus,near=s.hiveFace==='near',g=layout(plan);let shapes='',note='';
    if(phase==='teleop'){
      if(plan.tele==='horizontal')shapes+=`<rect x="0" y="96" width="144" height="48" fill="${C.ours}" opacity=".12"/><rect x="0" y="0" width="144" height="96" fill="${C.partner}" opacity=".08"/><line x1="0" y1="96" x2="144" y2="96" stroke="#ecf4cc" stroke-width=".5" stroke-dasharray="2 2"/>`;
      if(plan.tele==='vertical'){const left=s.ourSide==='left';shapes+=`<rect x="${left?0:72}" y="0" width="72" height="144" fill="${C.ours}" opacity=".11"/><rect x="${left?72:0}" y="0" width="72" height="144" fill="${C.partner}" opacity=".09"/><line x1="72" y1="0" x2="72" y2="144" stroke="#ecf4cc" stroke-width=".5" stroke-dasharray="2 2"/>`;}
      shapes+=loop(g.collectA,g.ours,C.ours,id,focus);
      if(plan.bothShoot)shapes+=loop(g.collectP,g.partner,C.partner,id,focus);
      else{
        const opponentNear=s.opponentHiveFace==='near',y=opponentNear?40:104;
        shapes+=`<rect x="78" y="${144-y-7}" width="54" height="14" rx="4" fill="${C.partner}" fill-opacity=".12" stroke="${C.partner}" stroke-width=".55" stroke-dasharray="2 1"/>`;
        shapes+=route([[82,y],[126,y],[86,y]],C.partner,id,focus,'travel')+pin(104,y,'P',C.partner)+pin(118,opponentNear?22:124,'O',C.opponent)+text(79,y+10,'PATROL THIS LANE',C.partner);
        note='Slide across the approach. Reset to your zone; do not chase.';
      }
      if(focus==='all'||focus==='collect')shapes+=pocket(...g.collectA,C.ours)+(plan.bothShoot?pocket(...g.collectP,C.partner):'');
      shapes+=route([g.ours,g.goal],C.ours,id,focus,'shoot',true);
      if(plan.bothShoot)shapes+=route([g.partner,g.goal],C.partner,id,focus,'shoot',true);
      if(plan.tele==='pressure'){const who=s.pressureRole==='ours'?g.ours:g.partner;shapes+=pocket(...who,C.opponent)+text(who[0],who[1]-9,'TAKE THEIR SPOT',C.opponent,'middle');note='Score into OUR hive while occupying their preferred launch pocket.';}
      if(plan.tele==='vertical'&&s.underHiveCleared){shapes+=route([[72,30],[72,114]],C.gold,id,focus,'travel',true)+text(75,76,'UNDERPASS',C.gold);note='Under-hive route is an agreed, clearance-tested option. Call it before entering.';}
      shapes+=pin(...g.goal,'↑',C.gold);
      shapes+=text(4,139,'FAR SIDE')+text(4,4,'CLOSE SIDE');
      if(plan.tele==='horizontal'){shapes+=text(4,40,'A: CLOSE-LANE COLLECTION',C.ours)+text(4,130,'P: REST-OF-FIELD COLLECTION',C.partner);}
      if(plan.tele==='vertical'){shapes+=text(5,134,s.ourSide==='left'?'A: LEFT HALF':'P: LEFT HALF',s.ourSide==='left'?C.ours:C.partner)+text(139,134,s.ourSide==='right'?'A: RIGHT HALF':'P: RIGHT HALF',s.ourSide==='right'?C.ours:C.partner,'end');}
    }else if(phase==='auton'){
      const a=plan.auto;
      const points=a==='solo'?[[54,9],[14,9],[28,24],[28,112],[36,120],[46,129],[22,120],[22,46],[43,14],[18,28],[18,108],[10,108]]
        :a==='eight'?[[54,9],[14,9],[13,46],[43,14],[18,28],[18,108],[10,108]]
        :[[36,133],[46,129],[30,112],[30,28],[13,46],[43,14],[18,24],[18,108],[10,108]];
      shapes+=route(points,C.ours,id,'all','travel')+pin(...points[0],'A',C.ours)+pin(14,9,'1',C.ours)+pin(43,14,'3',C.ours)+pin(10,108,'✓',C.ours);
      if(a!=='solo'){
        const ps=a==='eight'?[[54,134],[46,128],[36,112],[36,128],[18,128],[10,118]]:[[54,9],[44,16],[20,16],[20,118],[10,118]];
        shapes+=route(ps,C.partner,id,'all','travel',true)+pin(...ps[0],'P',C.partner);
        shapes+=text(a==='eight'?56:58,a==='eight'?136:12,a==='eight'?'PARTNER: 8':'PARTNER: 3–4',C.partner);
      }else shapes+=pin(10,118,'P',C.partner);
      shapes+=route([[43,14],[35,28],[35,120]],C.gold,id,'all','travel',true)+pin(36,120,'2',C.ours)+text(5,72,'RECOVER IF NEEDED',C.gold);
      shapes+=route([[43,14],[60,60]],C.ours,id,'all','shoot',true)+route([[36,120],[60,84]],C.ours,id,'all','shoot',true);
      note='Role and corridor sketch—not the programmed autonomous trajectory. Confirm the selected routine in Init.';
    }else{
      const spots=layout(plan);
      if(plan.endgame.park){
        shapes+=route(parkingRoute(spots.ours,[10,102]),C.ours,id,'all','exit')
          +(plan.partnerParks?route(parkingRoute(spots.partner,[10,120]),C.partner,id,'all','exit',true):route([spots.partner,spots.goal],C.partner,id,'all','shoot',true));
        shapes+=pin(10,102,'A',C.ours)+pin(...(plan.partnerParks?[10,120]:spots.partner),'P',C.partner)+text(4,92,'RESERVE BOTH POCKETS',C.gold);
      }else{
        shapes+=route([spots.ours,spots.goal],C.ours,id,'all','shoot',true)+pin(...spots.ours,'A',C.ours)+pin(...spots.goal,'↑',C.gold)+text(5,132,'PLAYOFF: FINISH THE LOAD',C.gold);
        shapes+=(plan.partnerParks?route(parkingRoute(spots.partner,[10,120]),C.partner,id,'all','exit',true):route([spots.partner,spots.goal],C.partner,id,'all','shoot',true))+pin(...(plan.partnerParks?[10,120]:spots.partner),'P',C.partner);
      }
      shapes+=`<rect x="0" y="24" width="12" height="24" fill="${C.gold}" fill-opacity=".18" stroke="${C.gold}" stroke-width=".7"/>`;
      note='Agree the order and physical fit of both parking pockets at practice. Keep the entry open.';
    }
    let grid='';for(let i=0;i<6;i++){grid+=text(-4,12+24*i,String(i+1),'#54706b','middle')+text(12+24*i,-6,'ABCDEF'[i],'#54706b','middle');}
    const markers=[['a',C.ours],['p',C.partner],['g',C.gold]].map(([k,c])=>`<marker id="${id}-${k}" viewBox="0 0 8 8" refX="7" refY="4" markerWidth="3.8" markerHeight="3.8" orient="auto-start-reverse"><path d="M0 0 L8 4 L0 8Z" fill="${c}"/></marker>`).join('');
    return `<svg viewBox="-11 -5 161 162" role="img" aria-labelledby="${id}-title ${id}-desc" xmlns="http://www.w3.org/2000/svg"><title id="${id}-title">${esc(phase)} plan: ${esc(plan.title)}</title><desc id="${id}-desc">Drivers at bottom. Rows one through six go away from drivers. A is our robot; P is partner. ${esc(note)}</desc><defs>${markers}<clipPath id="${id}-clip"><rect x="0" y="0" width="144" height="144" rx="2"/></clipPath></defs><rect x="0" y="0" width="144" height="144" rx="2" fill="#273333"/><g clip-path="url(#${id}-clip)"><image href="${data.field.imageDataUrl}" x="0" y="0" width="144" height="144" ${s.alliance==='blue'?'transform="rotate(180 72 72)"':''}/>${shapes}</g>${grid}<text x="72" y="155" text-anchor="middle" fill="#54706b" font-family="system-ui" font-size="3.2" font-weight="800" letter-spacing=".8">DRIVERS’ WALL · ROW 1 IS CLOSEST</text></svg>`;
  }
  function parkingRoute(start,target){
    return start[0]>96?[start,[124,start[1]],[124,132],[24,132],[24,target[1]],target]
      :[start,[24,start[1]],[24,target[1]],target];
  }
  function list(items,ordered=false){const tag=ordered?'ol':'ul';return `<${tag}>${items.map(x=>`<li>${esc(x)}</li>`).join('')}</${tag}>`;}
  function checks(s){return [['agreeAuto','We agreed autonomous roles and fallback clearance.'],['agreeLanes','We named collection lanes and both shooting pockets.'],['agreeCalls','We agreed who shoots first and what CLEAR means.'],['agreePark','We agreed the park call, entry order, and both pockets.']].map(([k,t])=>`<label class="check"><input type="checkbox" data-field="${k}" ${s[k]?'checked':''}>${esc(t)}</label>`).join('');}
  function planCards(p,data){
    const s=p.s,mode=data.auton[p.autoPlan.mode];
    const parkText=`Team checklist: both leave the wall, at least one autonomous park, both end-of-match parks. Planned LEAVE/PARK total: ${p.parkingPoints} points; standard SWARM threshold: 16.`;
    return `<div class="cards"><article class="card"><div class="tag">01 / Autonomous</div><h3>${esc(p.autoPlan.title)}</h3><p class="muted">Secure two. Stretch toward three. Count completed tips, not “2.5” progress.</p>${list(p.autoPlan.steps,true)}<details class="details"><summary>Partner agreement &amp; Driver Station routine</summary><p>${esc(p.autoPlan.contract)}</p><p><strong>Partner:</strong> ${esc(p.autoPlan.partner)}</p><p class="mono">${esc(mode.label)}</p><p>${esc(mode.initNote)}</p><p>Check the AprilTag-based recovery setting with the coach before Play. This page does not select a robot routine.</p></details></article>
      <article class="card"><div class="tag">02 / TeleOp cycle</div><h3>${esc(p.title)}</h3>${list(p.steps,true)}<p class="ruleline">Take groups, not long trips for one ball. The opponent’s flower is the last collection option when useful field groups are gone.</p></article>
      <article class="card full"><div class="tag">03 / Say it before you do it</div><h3>${p.cadence?'Two fast shooters: alternate volley starts.':'Keep the calls short. Keep the cycles moving.'}</h3><p>${p.cadence?'Do not begin both bursts together. Agree who goes first, wait for CLEAR, and pause if the hive starts tipping.':'A slower partner may need less start staggering, but both drive teams still announce shots, crossings, and hive changes.'}</p><div class="callouts">${p.calls.map(([a,b])=>`<div class="callout"><strong>${esc(a)}</strong><span>${esc(b)}</span></div>`).join('')}</div></article>
      <article class="card"><div class="tag">04 / Match objective</div><h3>${p.qualification?'Build toward seven total tips.':'Playoffs: match points decide the plan.'}</h3>${p.qualification?`<p>Seven includes autonomous. With <strong>${s.autoTips}</strong> planned/observed autonomous tips, aim for <strong>${p.remainingTips} more</strong> in TeleOp.</p><div class="rpgrid"><div class="rpbox"><strong>4 / 7</strong><small>tip milestones</small></div><div class="rpbox"><strong>${s.expected==='lose'?'3':s.expected==='close'?'4':'6'}</strong><small>${s.expected==='lose'?'RP if all bonuses, loss':s.expected==='close'?'RP if all bonuses, tie':s.expected==='unknown'?'maximum RP with a win':'RP if all bonuses, win'}</small></div><div class="rpbox"><strong>${p.parkingPoints}</strong><small>planned leave + park points</small></div></div><p>${esc(parkText)}</p><p class="small muted">Planned commitments: ${s.bothLeave?'both leave':'leave not confirmed'} · ${s.autoPark?'one auto park':'no auto park'} · ${s.bothPark?'both end parks':'both end parks not confirmed'}.</p>${p.parkingPotential?'':'<p><strong>Your planned parking actions fall short of 16. Revisit the alliance commitments.</strong></p>'}<p class="small muted">Targets, not guaranteed RP. Confirm event thresholds; premier events can differ.</p>`:'<p>Use the same lane and communication discipline. Ranking-point targets do not drive the playoff endgame choice.</p>'}</article>
      <article class="card"><div class="tag">05 / Endgame</div><h3>${esc(p.endgame.title)}</h3><p>${esc(p.endgame.text)}</p><div class="pill">${esc(p.endgame.action)}</div><p style="margin-top:12px">${s.matchType==='playoff'?`At the decision point: ours ${s.balls}, partner ${s.partnerBalls} balls assumed. Partner ${p.partnerParks?'plans to park':'prioritizes the final load'}. Update this before using the recommendation.`:`Team parking call: ${s.parkCall} seconds remaining. Adjust this planning buffer after practice.`}</p><p class="ruleline">The park RP is an alliance achievement. Say “PARKING LEFT/RIGHT” and leave the partner a usable entry.</p></article>
      ${s.expectDefense?'<article class="card full"><div class="tag">Opponent defense contingency</div><h3>Separate the shooting pockets.</h3><p>When both robots can score, use the agreed second-row and fourth-row positions so one defender cannot disrupt both at once. Call BLOCKED, keep the other robot cycling, and switch only after a clear acknowledgement.</p></article>':''}
      <article class="card full"><div class="tag">Before the match / teach it back</div><h3>Can both drive teams explain the same plan?</h3><div class="checks">${checks(s)}</div>${s.notes?`<p class="notes" style="margin-top:15px"><strong>Alliance notes</strong><br>${esc(s.notes)}</p>`:''}<p class="ruleline">Defense: zone the approach; don’t chase, damage, entangle, or exceed the 3-second pin limit. Keep a legal escape and disengage as required. Score only into our upward-facing cell; never interfere with the opponent hive’s tip. Routes do not establish legal clearance. Rules reference: BIOBUZZ TU13, §§10.5, G417, G419–G421.</p></article></div>`;
  }
  function renderResult(p,data){
    const s=p.s,phase=s.phase;
    const phaseTitle={auton:'Autonomous roles & recovery corridor',teleop:'TeleOp collection → shot → exit',endgame:'Endgame approach & parking pockets'}[phase];
    const roleA=phase==='auton'?p.autoPlan.title:phase==='endgame'?p.endgame.text:p.ours;
    const roleP=phase==='auton'?p.autoPlan.partner:phase==='endgame'?(p.partnerParks?'Reserve the second parking pocket. Announce your approach and yield at the shared entry.':'Partner has three or more balls: prioritize a feasible final scoring load under the same playoff rule.'):p.partner;
    return `<div class="planhero"><div><div class="eyebrow">${esc(s.team)} + ${esc(s.partner)} ${s.match?'· '+esc(s.match):''}</div><h2>${esc(p.title)}</h2><p>${esc(p.why)}</p></div><span class="modebadge">${s.matchType==='playoff'?'PLAYOFF PLAN':'QUALIFICATION PLAN'}</span></div>
      ${p.warnings.map(w=>`<div class="attention"><strong>Agree this before Play</strong>${esc(w)}</div>`).join('')}
      <div class="keyline"><div><span>Autonomous floor / stretch</span><strong>2 tips / 3 tips</strong></div><div><span>${p.qualification?'TeleOp tip target':'Endgame team rule'}</span><strong>${p.qualification?`${p.remainingTips} after ${s.autoTips} auto`:s.balls>=3?'3+ balls → score':'Below 3 → park'}</strong></div><div><span>Opening shooting call</span><strong>${p.cadence?'Alternate fast volleys':'Announce every volley'}</strong></div></div>
      <article class="mapcard"><div class="maphead"><h3>${phaseTitle}</h3><div class="tabs" role="tablist" aria-label="Field diagram phase">${['auton','teleop','endgame'].map(k=>`<button role="tab" aria-selected="${phase===k}" data-action="phase" data-value="${k}" aria-controls="field-panel">${{auton:'Auton',teleop:'TeleOp',endgame:'Endgame'}[k]}</button>`).join('')}</div></div>
      <div class="maplayout" id="field-panel" role="tabpanel" aria-label="${phaseTitle}"><div class="fieldframe">${renderField(p,phase,data)}</div><aside class="mapnotes"><div class="role"><div class="eyebrow">A / ${esc(s.team)}</div><h3>${phase==='teleop'?'Your cycle':'Your role'}</h3><p>${esc(roleA)}</p></div><div class="role partner"><div class="eyebrow">P / ${esc(s.partner)}</div><h3>Partner role</h3><p>${esc(roleP)}</p></div><p>${phase==='teleop'?'1 marks an example collection group. A/P mark shooting pockets. Solid arrows return to shoot; dashed routes exit. Dotted lines into the hive are shots, not driving paths.':'Paths show role allocation and bypass corridors. Confirm the real routine and clearance with the drive team.'}</p></aside></div>
      <div class="routelegend"><span><i class="swatch" style="background:${C.ours}"></i>A · our robot</span><span><i class="swatch" style="background:${C.partner}"></i>P · partner</span><span><i class="swatch" style="background:${C.gold}"></i>recovery / active cell</span><span>Rows 1–6 from the drivers</span></div>
      <div class="mapcontrols print-hide"><label>Our cell facing up <select data-field="hiveFace"><option value="near" ${s.hiveFace==='near'?'selected':''}>Close / drivers’ side</option><option value="far" ${s.hiveFace==='far'?'selected':''}>Far side</option></select></label>${['defense','pressure'].includes(p.tele)?`<label>Opponent cell up <select data-field="opponentHiveFace"><option value="near" ${s.opponentHiveFace==='near'?'selected':''}>Close side</option><option value="far" ${s.opponentHiveFace==='far'?'selected':''}>Far side</option></select></label>`:''}<label>Highlight <select data-field="routeFocus">${[['all','Whole cycle'],['collect','Collection groups'],['travel','Return corridor'],['shoot','Shots'],['exit','Exit route']].map(([v,t])=>`<option value="${v}" ${s.routeFocus===v?'selected':''}>${t}</option>`).join('')}</select></label></div>
      <p class="caption">${s.alliance==='blue'?'Blue-side driver view: artwork rotated 180°.':'Red-side driver view.'} Left/right are as drivers see them. Example routes, not autonomous trajectories or calibrated shot locations. Use practiced shooting positions and check the upward-facing cell.</p></article>
      ${planCards(p,data)}<div class="toolbar print-hide"><button class="button primary" data-action="export-html">Download offline match brief ↗</button><button class="button" data-action="print">Print / save PDF</button><button class="quiet" data-action="export-json">Save editable answers</button></div>`;
  }
  function choices(s,key,title,options,hint=''){
    return `<fieldset><legend>${title}</legend>${hint?`<span class="fieldhint">${hint}</span>`:''}<div class="choices">${options.map(([v,t,d])=>`<label class="choice"><input type="radio" name="${key}" data-field="${key}" value="${v}" ${s[key]===v?'checked':''}><span><strong>${t}</strong>${d?`<small>${d}</small>`:''}</span></label>`).join('')}</div></fieldset>`;
  }
  function select(s,key,title,options,hint=''){return `<label class="selectfield">${title}${hint?`<span class="fieldhint">${hint}</span>`:''}<select data-field="${key}">${options.map(([v,t])=>`<option value="${v}" ${String(s[key])===String(v)?'selected':''}>${t}</option>`).join('')}</select></label>`;}
  function toggle(s,key,label){return `<label class="check" style="margin-bottom:13px"><input type="checkbox" data-field="${key}" ${s[key]?'checked':''}>${label}</label>`;}
  const STEPS=[['Match','Your match','Set the objective and opponent picture.'],['Auton','Agree autonomous roles','Choose a reliable contribution, then a routine.'],['TeleOp','Own a lane. Keep cycling.','Choose who collects where and where both robots shoot.'],['Endgame','Finish with a shared call','Set the parking plan and teach it back.']];
  function renderQuestions(s){
    if(s.step===0)return `<div class="inlinefields"><label class="selectfield">Our robot<input type="text" data-field="team" maxlength="80" value="${esc(s.team)}"></label><label class="selectfield">Alliance partner<input type="text" data-field="partner" maxlength="80" value="${esc(s.partner)}"></label></div><label class="selectfield">Match / practice label<input type="text" data-field="match" maxlength="80" placeholder="e.g. Qual 12 or Saturday practice" value="${esc(s.match)}"></label>`
      +choices(s,'alliance','Driver-side field view',[['red','Red alliance','Drivers’ wall stays at the bottom.'],['blue','Blue alliance','Rotate the field artwork; left/right stay driver-relative.']])
      +choices(s,'matchType','What kind of match?',[['qualification','Qualification','Protect ranking points and keep both robots productive.'],['playoff','Playoff','Prioritize the result; use the loaded-ball endgame rule.']])
      +select(s,'expected','What do we expect?', [['unknown','Not sure yet'],['win','We expect to win'],['close','Close match / tie possible'],['lose','We expect to lose']])
      +choices(s,'priority','What should break a strategy tie?',[['rp','Secure the seven-tip / park plan','Keep the achievable bonuses in view.'],['win','Maximize match points','Consider productive spot pressure against a stationary scorer.']])
      +select(s,'opponent','Opponent we most need to account for',[['mixed','Mixed / unknown'],['stationary','Strong stationary shooter'],['mobile','Mobile / turret cycler']])
      +toggle(s,'expectDefense','We expect meaningful defense against us.');
    if(s.step===1)return choices(s,'partnerAuto','What can the partner reliably do in autonomous?',[
      ['unknown','Not confirmed','Use the solo routine until the partner commitment is clear.'],['park','Leave and park','We take responsibility for the scoring cycle.'],['preloads','Shoot 3–4, then park','We start far and collect the remaining assigned balls.'],['eight','Shoot eight consistently','We start close and collect our side’s balls.']])
      +choices(s,'autoReliable','Have we confirmed that commitment?', [['unconfirmed','Not yet','Discuss makes, exact timing, starting side, and parking route.'],['confirmed','Yes—we have a shared plan','Use demonstrated consistency, not a best-ever run.']])
      +choices(s,'autoChoice','Select our autonomous plan', [['auto','Use the recommended routine','Recommendation updates from the partner answers above.'],['solo','Close · solo 2.5-tip plan','Partner leaves and parks.'],['eight','Close · partner supplies eight','Both sides contribute toward three completed tips.'],['preloads','Far · partner preloads then parks','Our robot collects the rest and aims for two more.']])
      +`<p>Every plan aims to secure two tips and improve the chance of three. AprilTag checks select recovery; they do not guarantee a completed tip.</p>`;
    if(s.step===2)return choices(s,'partnerTeleop','What kind of TeleOp partner do we have?', [['unknown','Scoring not confirmed','Start with one reliable scorer and a useful zone role.'],['weak','Defense is more useful','They cannot shoot consistently enough to keep cycling.'],['stationary','Reliable stationary shooter','Favor a repeatable middle shooting pocket.'],['mobile','Reliable mobile scorer','Agree close-lane and field-scavenging ownership.'],['turret','Fast turret cycler','Try left/right ownership across both ends of the field.']])
      +select(s,'partnerCadence','Partner volley speed',[['fast','Fast burst — stagger our starts'],['slow','Slow delivery — announce and watch the hive']])
      +choices(s,'teleopChoice','Choose the TeleOp strategy', [['auto','Recommend from our answers','You can override the recommendation below.'],['horizontal','Horizontal split','Our close lane; partner scavenges the rest.'],['vertical','Vertical split','Left/right collection across both ends.'],['defense','One scorer + zone defense','Partner patrols an approach lane without chasing.'],['pressure','Productive spot pressure','One takes their favorite spot while still scoring; the other cycles.']])
      +select(s,'ourSide','Our collection half for a vertical split',[['left','Left half'],['right','Right half']])
      +select(s,'closeSpot','Our close-lane shooting pocket',[['flower','Left wall, beside the flower'],['second','Right wall, second tile row']])
      +select(s,'partnerSpot','Partner’s agreed scoring pocket',[['middle','Middle / in front of the active goal'],['fourth','Wall pocket in fourth tile row']],'Middle is preferred for a stationary partner when the practiced shot is available. Row 4 gives separation under defense.')
      +select(s,'pressureRole','Who takes the opponent’s preferred spot?',[['ours','Our robot; partner keeps cycling'],['partner','Partner; our robot keeps cycling']])
      +toggle(s,'underHiveCleared','We have clearance-tested and agreed the under-hive transit route.')
      +`<p>Collection ownership is an alliance agreement. A partner’s shooting pocket can be an agreed exception; call before crossing the collection boundary.</p>`;
    return select(s,'autoTips','Autonomous tips planned / actually completed',[[0,'0 — update the TeleOp target'],[1,'1'],[2,'2 — secure floor'],[3,'3 — stretch achieved']],'Update after autonomous. Partial tips do not count toward the seven.')
      +`<label class="selectfield">Parking call: seconds remaining<input type="number" min="5" max="40" step="1" data-field="parkCall" value="${s.parkCall}"><span class="fieldhint">${s.parkCall} seconds is a planning buffer, not a measured robot timing. Agree it after practice.</span></label>`
      +select(s,'balls','Balls aboard at the endgame decision',[[0,'0'],[1,'1'],[2,'2'],[3,'3'],[4,'4']],'Playoffs: three or more prioritizes the final scoring load. Qualifiers: protect the alliance park plan.')
      +select(s,'partnerBalls','Partner balls at the same decision',[[0,'0'],[1,'1'],[2,'2'],[3,'3'],[4,'4']],'Apply the playoff load rule independently to each robot.')
      +`<fieldset><legend>Alliance commitments</legend>${toggle(s,'bothLeave','Both robots leave the wall in autonomous.')}${toggle(s,'autoPark','At least one robot parks in autonomous.')}${toggle(s,'bothPark','Both robots park at the end of TeleOp.')}</fieldset>`
      +`<label class="selectfield">Notes to say to our partner<textarea data-field="notes" maxlength="2000" placeholder="Who shoots first? Which corridor is shared? What happens if a lane is empty?">${esc(s.notes)}</textarea></label><div class="attention"><strong>Teach it back</strong>Both drive teams should explain the roles, shots, crossings, and park call in their own words.</div>`;
  }
  function sourceHTML(data){return `<p>Built ${esc(data.builtDate)} · ${esc(data.revision)}. Team strategy from Ian’s December 12 briefing. Standard event thresholds verified against BIOBUZZ TU13; confirm event updates.</p><p><a href="https://ftc-resources.firstinspires.org/ftc/game/manual" target="_blank" rel="noopener">FIRST competition manual</a> · <a href="${esc(data.field.repository)}" target="_blank" rel="noopener">Pedro field artwork</a></p><p>Driver-relative tile diagram. It does not change Pedro coordinates or run robot code.</p><details><summary>Field artwork license / notice</summary><pre>${esc(data.field.licenseText)}\n${esc(data.field.noticeText)}</pre></details>`;}
  function reportHTML(input,data,css=''){
    const p=buildPlan(input),s=p.s;
    const figures=['auton','teleop','endgame'].map(phase=>`<section class="report-diagram"><div class="eyebrow">${phase==='auton'?'Autonomous':phase==='teleop'?'TeleOp':'Endgame'} / ${s.alliance} driver view</div><h2>${esc(phase==='auton'?p.autoPlan.title:phase==='teleop'?p.title:p.endgame.title)}</h2>${renderField(p,phase,data,{focus:'all',suffix:'-report'})}<p class="small muted">A = ${esc(s.team)}; P = ${esc(s.partner)}. Drivers at bottom, rows1–6 going away. Collection-to-shot and exit routes are illustrative; confirm clearance and practice-approved shooting positions.</p></section>`).join('');
    return `<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>${esc(s.team)} · ${esc(s.match||'Match')} brief</title><style>${css}</style></head><body><main class="reportbody"><div class="eyebrow">Pickles / offline alliance match brief</div><h1 class="report-title">${esc(s.team)} + ${esc(s.partner)}</h1><p>${esc(s.match||'Practice plan')} · ${s.matchType==='playoff'?'Playoff':'Qualification'} · ${s.alliance.toUpperCase()} · plan ${esc(data.revision)}</p>${p.warnings.map(w=>`<div class="attention">${esc(w)}</div>`).join('')}<article class="card"><div class="tag">Alliance role agreement</div><p><strong>A / ${esc(s.team)}:</strong> ${esc(p.ours)}</p><p><strong>P / ${esc(s.partner)}:</strong> ${esc(p.partner)}</p><p><strong>Autonomous partner:</strong> ${esc(p.autoPlan.partner)}</p></article>${planCards(p,data).replace(/<input type="checkbox"/g,'<input disabled type="checkbox"').replace(/<details class="details">/g,'<details class="details" open>')}${figures}<footer class="ruleline">Open this file in a browser with no connection needed. Print using your browser’s Print command. ${sourceHTML(data)}</footer></main></body></html>`;
  }
  function exportPayload(s){return {format:'pickles-biobuzz-strategy',version:VERSION,answers:clean(s)};}
  function importPayload(value){
    if(!value||value.format!=='pickles-biobuzz-strategy'||value.version!==VERSION||!value.answers||typeof value.answers!=='object'||Array.isArray(value.answers))throw Error('Choose a strategy answers file saved by this planner.');
    return clean(value.answers);
  }
  function mount(doc,data){
    let state={...DEFAULTS},saveMessage='Answers stay on this browser. Export to share with another device.';
    try{const saved=root.localStorage.getItem(STORE);if(saved){state=importPayload(JSON.parse(saved));saveMessage='Restored this browser’s saved plan.';}}catch(_){saveMessage='Browser saving unavailable. Use Save answers to keep this plan.';}
    function toast(t){doc.getElementById('toast').textContent=t;root.clearTimeout(toast.timer);toast.timer=root.setTimeout(()=>{doc.getElementById('toast').textContent='';},4500);}
    function persist(){try{root.localStorage.setItem(STORE,JSON.stringify(exportPayload(state)));saveMessage='Saved in this browser · export answers to share or back up.';}catch(_){saveMessage='Browser saving unavailable. Use Save answers to keep this plan.';}doc.getElementById('save-status').textContent=saveMessage;}
    function result(){doc.getElementById('result').innerHTML=renderResult(buildPlan(state),data);}
    function render(){
      doc.getElementById('step-heading').textContent=STEPS[state.step][1];doc.getElementById('step-description').textContent=STEPS[state.step][2];
      doc.getElementById('stepnav').innerHTML=STEPS.map(([name],i)=>`<button role="tab" data-action="step" data-value="${i}" aria-selected="${state.step===i}" aria-controls="questions">${i+1} · ${name}</button>`).join('');
      doc.getElementById('questions').innerHTML=renderQuestions(state);doc.querySelector('[data-action="previous"]').disabled=state.step===0;
      doc.querySelector('[data-action="next"]').textContent=state.step===3?'Review match plan ↗':'Next →';result();doc.getElementById('save-status').textContent=saveMessage;
    }
    function download(content,type,name){const blob=new Blob([content],{type}),url=URL.createObjectURL(blob),a=doc.createElement('a');a.href=url;a.download=name;doc.body.appendChild(a);a.click();a.remove();root.setTimeout(()=>URL.revokeObjectURL(url),1000);}
    function change(el,textOnly=false){
      const key=el.dataset.field;if(!Object.prototype.hasOwnProperty.call(DEFAULTS,key))return;
      let v=el.type==='checkbox'?el.checked:typeof DEFAULTS[key]==='number'?Number(el.value):el.value;
      if(typeof v==='number'&&!Number.isFinite(v))return;
      const next=clean({...state,[key]:v});
      if(key==='partnerTeleop'&&v==='stationary')next.partnerSpot='middle';
      if(key==='expectDefense'&&v)next.partnerSpot='fourth';
      state=next;persist();
      if(textOnly||el.type==='checkbox'||el.closest('#result'))result();else render();
      if(!textOnly){const target=Array.from(doc.querySelectorAll(`[data-field="${key}"]`)).find(e=>e.type!=='radio'||e.value===String(v));if(target)target.focus({preventScroll:true});}
    }
    doc.addEventListener('input',e=>{if(e.target.matches('input[type="text"],textarea'))change(e.target,true);});
    doc.addEventListener('change',e=>{if(e.target.dataset.field&&!e.target.matches('input[type="text"],textarea'))change(e.target);});
    doc.getElementById('questions').addEventListener('submit',e=>e.preventDefault());
    doc.addEventListener('click',e=>{
      const button=e.target.closest('[data-action]');if(!button)return;const action=button.dataset.action;
      if(action==='next'&&state.step===3){doc.getElementById('result').scrollIntoView({behavior:'smooth',block:'start'});return;}
      if(['next','previous','step'].includes(action)){state.step=action==='step'?Number(button.dataset.value):Math.max(0,Math.min(3,state.step+(action==='next'?1:-1)));state.phase=['teleop','auton','teleop','endgame'][state.step];persist();render();doc.getElementById('step-heading').setAttribute('tabindex','-1');doc.getElementById('step-heading').focus({preventScroll:true});}
      if(action==='phase'){state.phase=button.dataset.value;persist();result();const tab=doc.querySelector(`[data-action="phase"][data-value="${state.phase}"]`);if(tab)tab.focus({preventScroll:true});}
      if(action==='print'){
        const html=reportHTML(state,data,doc.querySelector('style').textContent),body=html.match(/<main class="reportbody">([\s\S]*)<\/main>/)[1];
        const report=doc.getElementById('print-report');report.innerHTML=body;doc.body.classList.add('printing-plan');
        root.addEventListener('afterprint',()=>{doc.body.classList.remove('printing-plan');report.innerHTML='';},{once:true});root.print();
      }
      if(action==='export-json'){download(JSON.stringify(exportPayload(state),null,2),'application/json','pickles-match-plan.json');toast('Editable answers downloaded. Load them on any copy of this planner.');}
      if(action==='export-html'){download(reportHTML(state,data,doc.querySelector('style').textContent),'text/html','pickles-match-brief.html');toast('Self-contained match brief downloaded, including all three field diagrams.');}
      if(action==='import')doc.getElementById('import-file').click();
      if(action==='new'&&root.confirm('Start a new match plan? Save answers first if you want to keep this one.')){state={...DEFAULTS,team:state.team};persist();render();toast('New match plan started. Confirm the partner and roles.');}
    });
    doc.getElementById('import-file').addEventListener('change',async e=>{
      const file=e.target.files[0];if(!file)return;
      try{if(file.size>100000)throw Error('Answers files should be smaller than 100 KB.');state=importPayload(JSON.parse(await file.text()));persist();render();toast('Plan loaded. Review the roles with your partner.');}catch(err){toast(err.message||'Could not read that plan.');}finally{e.target.value='';}
    });
    doc.getElementById('sources').innerHTML=sourceHTML(data);render();
    return {getState:()=>({...state}),setState:s=>{state=clean(s);persist();render();}};
  }
  const API={DEFAULTS,clean,buildPlan,recommendedAuto,recommendedTeleop,renderField,renderResult,renderQuestions,reportHTML,exportPayload,importPayload,mount,layout};
  if(typeof module==='object'&&module.exports)module.exports=API;
  root.PicklesStrategy=API;
  if(typeof document!=='undefined'&&typeof STRATEGY_DATA!=='undefined')mount(document,STRATEGY_DATA);
})(typeof globalThis!=='undefined'?globalThis:this);
