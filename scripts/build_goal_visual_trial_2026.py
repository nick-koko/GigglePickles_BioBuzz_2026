#!/usr/bin/env python3
"""Create a reversible, explicitly unmeasured aim trial from a picture-based corridor."""
import argparse
import importlib.util
import json
import math
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
LEDGER = ROOT/'scripts/position_aim_observations_2026.json'
RULES = ROOT/'scripts/goal_visual_trial_2026.json'
spec=importlib.util.spec_from_file_location('position_builder',ROOT/'scripts/build_position_aim_2026.py')
builder=importlib.util.module_from_spec(spec)
spec.loader.exec_module(builder)


def constraints(x, folded_y, rules):
    lower,upper=-math.inf,math.inf
    for robot_y,reference_y,slice_y in ((folded_y,60.,rules['lower_slice_y']),
                                        (144.-folded_y,84.,rules['upper_slice_y'])):
        denominator=reference_y-robot_y
        if denominator==0:
            raise ValueError('Robot is at the aim reference plane')
        t=(slice_y-robot_y)/denominator
        if not 0<t<1:
            raise ValueError('Visual slice must lie between robot and reference; this pose needs manual review')
        lower=max(lower,x+(rules['interior_x_min']-x)/t)
        upper=min(upper,x+(rules['interior_x_max']-x)/t)
    if lower>upper:
        raise ValueError('No shared target X fits both field halves')
    return lower,upper


def baseline_lookup(points,aim_rows,x,y,radius=4.):
    def base(px):
        if px<=aim_rows[0][0]:return aim_rows[0][1]
        for a,b in zip(aim_rows,aim_rows[1:]):
            if px<=b[0]:return a[1]+(b[1]-a[1])*(px-a[0])/(b[0]-a[0])
        return aim_rows[-1][1]
    ds=[(math.hypot(x-p['x'],y-p['y']),p) for p in points]
    near=min(z[0] for z in ds)
    if near==0:return next(p['target'] for z,p in ds if z==0)
    if near>=radius:return base(x)
    weighted=[((near/z)**2*(1-(z/radius)**2)**2,p) for z,p in ds if z<radius]
    return base(x)+(1-(near/radius)**2)**2*sum(w*(p['target']-base(p['x'])) for w,p in weighted)/sum(w for w,p in weighted)


def build_trial(data,rules):
    # Always start from the original evidence, never accumulate repeated trial offsets.
    clean=dict(data,observations=[r for r in data['observations'] if r.get('evidenceType')!='visual_trial'],enable_visual_trials=False)
    points,_=builder.prepare(clean)
    import re
    source=(ROOT/'TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/shot/ShotTable.java').read_text()
    aim_rows=[tuple(map(float,m)) for m in re.findall(r'^\s*new AimPoint\(([^,]+), ([^)]+)\)',source,re.M)]
    poses=[dict(x=p['x'],y=p['y'],target=p['target'],extra=False) for p in points]
    for x,y in rules['extra_positions']:
        fy=min(y,144-y)
        poses.append(dict(x=x,y=fy,target=baseline_lookup(points,aim_rows,x,fy),extra=True))
    blend=rules.get('target_x_blend',1.0)
    if not isinstance(blend,(int,float)) or not math.isfinite(blend) or not 0<=blend<=1:
        raise ValueError('target_x_blend must be finite and between zero and one')
    changes=[];rows=[]
    for i,p in enumerate(poses,1):
        lo,hi=constraints(p['x'],p['y'],rules);picture_target=min(hi,max(lo,p['target']))
        target=p['target']+blend*(picture_target-p['target'])
        if abs(target-p['target'])<1e-8:continue
        note=(f'User-authorized picture-only trial; reference X {p["target"]:.6f} -> {target:.6f}. '
              f'Blend {blend:g} of full picture target X {picture_target:.6f}; picture guide at Y={rules["lower_slice_y"]:g}/{rules["upper_slice_y"]:g} '
              f'into X={rules["interior_x_min"]:g}..{rules["interior_x_max"]:g}. '
              'No shooting observation, no measured pose drift, no scoring claim; retest. RPM unchanged.')
        rows.append(dict(session=rules['session'],seq=i,n=i,x=p['x'],y=p['y'],cy=p['y'],
                         aim=p['target'],desiredAim=target,status='approved_adjustment',evidenceType='visual_trial',
                         maxFeedPoseDriftInches=None,priority=rules['priority'],note=note,reverted=False))
        changes.append(dict(x=p['x'],foldedY=p['y'],upperY=144-p['y'],before=p['target'],after=target,
                            delta=target-p['target'],pictureTarget=picture_target,blend=blend,extra=p['extra']))
    clean['observations']+=rows;clean['enable_visual_trials']=True
    return clean,points,changes


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--disable',action='store_true',help='Restore original anchors and rebuild the visualizer')
    parser.add_argument('--continuous-override',action='store_true',help='Explicitly enable the separate global picture override (normally off)')
    args=parser.parse_args();data=json.loads(LEDGER.read_text());rules=json.loads(RULES.read_text())
    if args.disable:
        data['enable_visual_trials']=False
    else:
        data,baseline,changes=build_trial(data,rules)
        lines=['# Picture-based goal-interior aim trial','',rules['description'],'',
               'The corridor is an approximate visual guide derived from the Pedro field artwork. It is not a measured goal opening, ball trajectory, or collision model. User explicitly approved picture-based changes. Original evidence stays in the ledger; new rows are labelled visual trials with unknown pose drift. RPM/feed settings are unchanged.','',
               f'Projected aim bearings must cross X={rules["interior_x_min"]:g}..{rules["interior_x_max"]:g} at Y={rules["lower_slice_y"]:g} (lower) and Y={rules["upper_slice_y"]:g} (upper). The same target X must satisfy both mirrored poses; reference Y remains60/84. Only outlying anchors are moved.','',
               f'{len(baseline)} original anchors reviewed plus {len(rules["extra_positions"])} extra selected position(s); {len(changes)} changes. Large shifts are clearly experimental and need field retesting.','',
               'Rollback: `python3 scripts/build_goal_visual_trial_2026.py --disable` rebuilds the original map and visualizer. To re-enable/recompute: run the script without arguments.','',
               '| Robot X | Lower Y | Upper Y | Old target X | Trial target X | Delta X |','|---:|---:|---:|---:|---:|---:|']
        lines += [f'| {p["x"]:.4f} | {p["foldedY"]:.4f} | {p["upperY"]:.4f} | {p["before"]:.4f} | {p["after"]:.4f} | {p["delta"]:+.4f} |' for p in changes]
        (ROOT/'scripts/GoalVisualTrial_2026_review.md').write_text('\n'.join(lines)+'\n')
    source_path=ROOT/'TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/shot/PositionAimTable2026.java'
    source=source_path.read_text()
    import re
    source,count=re.subn(r'ENFORCE_VISUAL_INTERIOR = (?:true|false);',
                         'ENFORCE_VISUAL_INTERIOR = '+('true' if args.continuous_override and not args.disable else 'false')+';',source)
    if count!=1:raise ValueError('Cannot resolve continuous visual constraint switch')
    source_path.write_text(source)
    LEDGER.write_text(json.dumps(data,indent=2,sort_keys=True)+'\n')
    subprocess.run([sys.executable,str(ROOT/'scripts/build_position_aim_2026.py')],check=True)
    subprocess.run([sys.executable,str(ROOT/'scripts/build_shot_map_visualizer_2026.py')],check=True)
    print('Visual trial disabled; original aim map restored.' if args.disable else 'Picture-based trial generated; inspect the review before deploying.')


if __name__=='__main__':main()
