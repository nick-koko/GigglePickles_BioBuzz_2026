#!/usr/bin/env python3
"""Add feeder load surrogates from recorded power/RPM; no trajectory inference or plant refit.

NumPy/SciPy are offline analysis dependencies. Session-separated validation is
used where possible. Four smooth pulses are a response basis, not detected balls.
"""
import argparse
import csv
from dataclasses import asdict
import hashlib
import json
import math
from pathlib import Path
from statistics import median

import numpy as np
from scipy.optimize import least_squares

from fit_flywheel_dynamics_2026 import pack, replay
from flywheel_dynamics_2026 import Plant
from shot_timing_2026 import finite, shot_timing


def quantiles(values):
    a=np.array([v for v in values if v is not None and math.isfinite(v)])
    return dict(zip(['p10','p50','p90'],map(float,np.quantile(a,[.1,.5,.9])))) if len(a) else None


def prepare(root, date):
    cohorts={};sources=[];all_shots=[];configs={}
    for path in sorted(root.glob(date+'*/shot_detail.csv')):
        with path.open(encoding='utf-8-sig',newline='') as f:
            raw=list(csv.DictReader(f))
        source=dict(run=path.parent.name,sha256=hashlib.sha256(path.read_bytes()).hexdigest())
        sources.append(source)
        config_rows=[r for r in raw if r['event']=='CONFIG']
        config=next((dict(line.split('=',1) for line in r['note'].splitlines() if '=' in line)
                     for r in config_rows),{})
        configs[path.parent.name]=config
        rows=[r for r in raw if r['event']=='DETAIL']
        groups={}
        for r in rows:
            if r.get('sequence_active')=='true':groups.setdefault(r['sequence_id'],[]).append(r)
        for seq,active in groups.items():
            timing=shot_timing(active)
            if timing['feed_ms'] is None:continue
            feed=timing['feed_ms']/1000;request=timing['request_ms']/1000
            pre=[r for r in rows if request-.35<=float(r['match_t_ms'])/1000<request]
            window=[r for r in rows if feed<=float(r['match_t_ms'])/1000<=feed+.7 and r['sequence_id']==seq]
            feeding=[r for r in window if r['feeding']=='true']
            if not pre or len(feeding)<8:continue
            vals=lambda a,k:[finite(r,k) for r in a if finite(r,k) is not None]
            mid=lambda a,k:median(vals(a,k)) if vals(a,k) else math.nan
            power=round(mid(feeding,'feeder_power_command'),2)
            if power not in [.5,.6,.75,.8]:continue
            target=mid(window,'target_rpm');span=max(vals(window,'target_rpm'))-min(vals(window,'target_rpm'))
            error=median([float(r['measured_rpm'])-float(r['target_rpm']) for r in pre])
            stopped=all(abs(mid(pre,k))<1 for k in ['intake_velocity_command_rpm','transfer_velocity_command_rpm','feeder_velocity_command_rpm'])
            meta=dict(run=path.parent.name,sequence=int(seq),power=power,feed_s=feed,request_s=request,
                      feed_start_basis=timing['basis'],request_to_feed_s=feed-request,target_rpm=target,
                      pre_error_rpm=error,target_span_rpm=span,stopped=stopped,
                      count=int(active[0]['sequence_start_ball_count']),mask=int(active[0]['sequence_start_beam_mask']))
            if meta['mask']!=15:continue
            all_shots.append(meta)
            if meta['count']!=4 or not stopped or span>=50 or abs(error)>=75:continue
            segment=[r for r in rows if feed-.25<=float(r['match_t_ms'])/1000<=feed+.8
                     and finite(r,'shooter_sample_age_ms') is not None and finite(r,'battery_raw_v') is not None
                     and float(r['measured_rpm'])>500]
            unique=[];last=-math.inf
            for r in segment:
                t=(float(r['match_t_ms'])-float(r['shooter_sample_age_ms']))/1000
                if t>last:unique.append(r);last=t
            if len(unique)<14:continue
            s=pack(unique,meta,'feeder_'+seq,feed)
            if np.max(np.diff(s['t']))>.2:continue
            current=[r for r in config_rows if finite(r,'match_t_ms') is not None
                     and float(r['match_t_ms'])/1000<=request]
            shot_config=dict(config)
            for r in current:
                shot_config.update(dict(line.split('=',1) for line in r['note'].splitlines() if '=' in line))
            s['raw_rows']=unique;s['config']=shot_config
            cohorts.setdefault(power,[]).append(s)
    return cohorts,sources,all_shots,configs


def fit_cohort(plant,segments):
    runs=sorted({s['run'] for s in segments})
    by_session=len(runs)>1
    for i,s in enumerate(segments):s['training']=(runs.index(s['run'])%2==0) if by_session else i%2==0
    train=[s for s in segments if s['training']]
    selected=[train[i] for i in sorted(set(np.linspace(0,len(train)-1,min(10,len(train))).astype(int)))]
    def decode(p):
        return dict(reference_rpm=3000,centers_s=(np.array([.10,.23,.36,.49])*p[1]+p[0]).tolist(),
                    widths_s=(np.array([.025,.028,.028,.035])*p[1]).tolist(),amplitudes_nm=list(p[2:]))
    def residual(p):
        load=decode(p)
        return np.r_[np.concatenate([(replay(plant,s,load,h=.004)-s['rpm'])/40 for s in selected]),
                     p[0]/.05,(p[1]-1)/.3,(p[2:]-.08)/.15]
    fit=least_squares(residual,[0,1,.08,.08,.08,.08],bounds=([-.035,.65,0,0,0,0],[.08,1.4,.3,.3,.3,.3]),
                      loss='soft_l1',max_nfev=40)
    common=decode(fit.x);profiles=[];validation=[]
    for s in segments:
        def individual(p):
            candidate={**common,'amplitudes_nm':p[:4].tolist(),'centers_s':[x+p[4] for x in common['centers_s']]}
            return np.r_[(replay(plant,s,candidate,h=.004)-s['rpm'])/40,
                         (p[:4]-common['amplitudes_nm'])/.10,p[4]/.04]
        f=least_squares(individual,common['amplitudes_nm']+[0],bounds=([0,0,0,0,-.06],[.35,.35,.35,.35,.06]),
                        loss='soft_l1',max_nfev=18)
        profile={**common,'amplitudes_nm':f.x[:4].tolist(),'centers_s':[x+f.x[4] for x in common['centers_s']]}
        common_error=float(np.sqrt(np.mean((replay(plant,s,common,h=.004)-s['rpm'])**2)))
        profiles.append(dict(run=s['run'],sequence=s['sequence'],training=s['training'],profile=profile))
        validation.append(dict(run=s['run'],sequence=s['sequence'],training=s['training'],common_profile_rmse_rpm=common_error))
    return dict(profile=common,observed_profiles=profiles,sample_count=len(segments),
                training_segments_used=len(selected),training_runs=sorted({s['run'] for s in selected}),
                validation_split='session' if by_session else 'within_session_only',
                held_out_rmse_rpm=quantiles([v['common_profile_rmse_rpm'] for v in validation if not v['training']]),
                fit_success=bool(fit.success),fit_evaluations=int(fit.nfev),validation=validation)


def recorded_trace(s):
    raw=s['raw_rows'];origin=min(float(raw[0]['match_t_ms'])/1000,s['request_s'])
    # Use the OpMode clock for requested targets/voltage; preserve the lagged RPM readout as observed context.
    points=[]
    for r in raw:
        t=float(r['match_t_ms'])/1000-origin
        if points and t<=points[-1][0]:continue
        points.append([round(t,6),float(r['target_rpm']),float(r['battery_raw_v']),float(r['measured_rpm']),float(r['applied_power'])])
    c=s['config'];gate_delay=float(c.get('ShotSequenceController2026.GATE_OPEN_DELAY_SECONDS',0))
    gate_observed=next((float(r['match_t_ms'])/1000 for r in raw
               if float(r['match_t_ms'])/1000>=s['request_s'] and finite(r,'gate_servo_command') is not None
               and finite(r,'gate_servo_command')==finite(r,'gate_open_setting')),None)
    gate=s['request_s'] if gate_observed is None else gate_observed
    return dict(id=s['run']+'-s'+str(s['sequence']),label=s['run'][9:15]+' volley '+str(s['sequence']),
                run=s['run'],sequence=s['sequence'],initial_rpm=float(raw[0]['measured_rpm']),
                initial_power=float(raw[0]['applied_power']),request_s=s['request_s']-origin,
                actual_feed_s=s['feed_s']-origin,gate_delay_s=gate_delay,
                gate_command_delay_s=max(0,gate-s['request_s']),
                gate_command_basis='LOGGED_SERVO_COMMAND' if gate_observed is not None else 'UNAVAILABLE_ASSUMED_REQUEST',
                gate_wait_extra_s=max(0,s['feed_s']-gate-gate_delay),
                power=s['power'],loading_context='COLLECTION_COMMANDS_STOPPED',
                columns=['t_s','target_rpm','battery_v','observed_rpm','observed_power'],points=points)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--logs',type=Path,default=Path(r'C:/Users/nicko/Downloads/logs2026'))
    p.add_argument('--date',default='20261202')
    p.add_argument('--output',type=Path,default=Path(__file__).with_name('flywheel_feeder_profiles_20261202.json'))
    a=p.parse_args();cohorts,sources,observations,configs=prepare(a.logs,a.date)
    model=json.loads(Path(__file__).with_name('flywheel_dynamics_2026.json').read_text())
    plant=Plant(**model['startup_plant'])
    result=dict(date='2026-12-02',evidence='RPM/power/beam logs only; no verified per-ball launches or trajectories',
                plant_key='startup_plant',plant_parameters_unchanged=asdict(plant),sources=sources,
                selection='count=4, mask=15, collection commands stopped, target span <50 RPM, |pre-request RPM error|<75 RPM',
                interpretation='Four-pulse load surrogates; not identified individual balls. Bands describe fitted observed variation, not prediction intervals.',
                feeder_profiles={},recorded_traces=[],loading_conditions={})
    for power,segments in sorted(cohorts.items()):
        print('Fitting feeder',power,'samples',len(segments),flush=True)
        fit=fit_cohort(plant,segments)
        fit['label']=f'Dec 2 feeder {power:.2f}, collection stopped (n={len(segments)})'
        fit['feeder_power']=power;fit['confidence']='small exploratory cohort; poor held-out fit' if len(segments)<10 else 'empirical; video validation pending'
        fit['recommended_for_comparison']=len(segments)>=10 and fit['held_out_rmse_rpm']['p50']<100
        fit['target_rpm_range']=[min(s['target_rpm'] for s in segments),max(s['target_rpm'] for s in segments)]
        fit['recorded_voltage_range_v']=[float(min(min(s['v']) for s in segments)),float(max(max(s['v']) for s in segments))]
        result['feeder_profiles'][f'{power:.2f}']=fit
        # Deterministic middle example; never select for best fit or apparent scoring.
        result['recorded_traces'].append(recorded_trace(segments[len(segments)//2]))
        print('Held-out RPM RMSE',fit['held_out_rmse_rpm'],flush=True)
    pushing=[s for s in observations if not s['stopped']]
    result['loading_conditions']=dict(stopped=dict(samples=sum(map(len,cohorts.values())),model='feeder-specific fits'),
        pushing=dict(samples=len(pushing),model=None,
                     reason='Count/occupancy ambiguity and limited comparable cases; retained as observations, no separate causal load law',
                     observations=pushing))
    result['timing_observations']=dict(request_to_feed_s=quantiles([s['request_to_feed_s'] for s in observations if s['request_to_feed_s']>.02]),
        note='Separate request, gate command, feed request and feeder output; inferred old-log timestamps are labeled.')
    a.output.write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    print('Wrote',a.output,flush=True)


if __name__=='__main__':main()
