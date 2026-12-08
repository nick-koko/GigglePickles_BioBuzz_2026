#!/usr/bin/env python3
"""Reversible distance-weighted monotone, slope-limited RPM trial. Not a ballistic fit."""
import argparse
import json
import math
from pathlib import Path
import re
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
SOURCE=ROOT/'TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/shot/ShotTable.java'
BACKUP=ROOT/'scripts/shot_rpm_before_visual_trial_20261206.json'
CONFIG=ROOT/'scripts/shot_rpm_visual_trial_2026.json'
PATTERN=re.compile(r'^(\s*new Shot\(([^,]+),\s*)([^,]+)(,.*)$',re.M)
TRIAL_NOTE=' // Smooth RPM trial; previous RPM '


def smooth_rpm(points,max_slope=30.):
    if len(points)<2 or not math.isfinite(max_slope) or max_slope<=0:
        raise ValueError('At least two points and a finite positive maximum slope are required')
    if any(not math.isfinite(x) or not math.isfinite(y) or y<=0 for x,y in points):
        raise ValueError('Distance/RPM rows must be finite with positive RPM')
    if any(b[0]<=a[0] for a,b in zip(points,points[1:])):
        raise ValueError('Distances must strictly increase')
    n=len(points)
    # Voronoi-distance weights keep dense near-duplicate samples from dominating the fit.
    weights=[]
    for i,(x,_) in enumerate(points):
        left=x-points[i-1][0] if i else points[1][0]-x
        right=points[i+1][0]-x if i+1<n else left
        weights.append((left+right)/2)
    roots=[math.sqrt(w) for w in weights]
    z=[rpm*r for (_,rpm),r in zip(points,roots)]
    constraints=[]
    for i in range(n-1):
        constraints.extend([[i,1/roots[i],-1/roots[i+1],0.,0.,0.],
                            [i,-1/roots[i],1/roots[i+1],max_slope*(points[i+1][0]-points[i][0]),0.,0.]])
    # Dykstra projection onto adjacent half-spaces solves the weighted least-change problem.
    for _ in range(20000):
        largest=0.
        for item in constraints:
            i,ai,aj,b,pi,pj=item
            vi,vj=z[i]+pi,z[i+1]+pj
            amount=max(0.,(ai*vi+aj*vj-b)/(ai*ai+aj*aj))
            ni,nj=vi-amount*ai,vj-amount*aj
            item[4],item[5]=vi-ni,vj-nj
            largest=max(largest,abs(z[i]-ni),abs(z[i+1]-nj))
            z[i],z[i+1]=ni,nj
        if largest<1e-9:break
    else:raise ValueError('RPM fit did not converge')
    result=[float(f'{v/r:.9f}') for v,r in zip(z,roots)]
    for i in range(n-1):
        slope=(result[i+1]-result[i])/(points[i+1][0]-points[i][0])
        if not -1e-6<=slope<=max_slope+1e-6:raise ValueError('RPM fit violates slope constraints')
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--restore',action='store_true');args=parser.parse_args()
    source=SOURCE.read_text();matches=list(PATTERN.finditer(source))
    if not BACKUP.exists():
        if args.restore:raise SystemExit('No RPM trial archive exists')
        BACKUP.write_text(json.dumps(dict(rows=[dict(distance=float(m[2]),rpm=float(m[3]),sourceLine=m[0]) for m in matches]),indent=2)+'\n')
    baseline=json.loads(BACKUP.read_text())['rows']
    if len(matches)!=len(baseline) or any(abs(float(m[2])-p['distance'])>1e-9 for m,p in zip(matches,baseline)):
        raise SystemExit('Distance rows changed since the archive; review the trial baseline before rebuilding')
    config=json.loads(CONFIG.read_text()) if CONFIG.exists() else dict(maximum_slope_rpm_per_inch=30.,weighting='distance Voronoi widths',description='User-authorized smoothing trial, not confirmed shot calibration')
    original=[(p['distance'],p['rpm']) for p in baseline]
    values=[p['rpm'] for p in baseline] if args.restore else smooth_rpm(original,config['maximum_slope_rpm_per_inch'])
    index=iter(zip(baseline,values))
    def replace(match):
        old,rpm=next(index);tail=match[4].split(TRIAL_NOTE)[0]
        suffix='' if args.restore else TRIAL_NOTE+repr(old['rpm'])+'.'
        return match[1]+repr(rpm)+tail+suffix
    SOURCE.write_text(PATTERN.sub(replace,source))
    config['enabled']=not args.restore;CONFIG.write_text(json.dumps(config,indent=2)+'\n')
    if not args.restore:
        lines=['# Smooth RPM trial','',config['description'],'',
               'Distance-weighted least-change projection: RPM never decreases with distance, and no segment rises faster than30RPM/in. This30RPM/in limit is an experimental heuristic, not measured ballistics. Distances/feed powers stay unchanged. Exact prior RPMs remain archived and beside each active source row. Some earlier explicit per-shot RPM offsets are intentionally changed by this new trial.','',
               'Restore: `python3 scripts/build_shot_rpm_trial_2026.py --restore`. This restores RPMs only; disable the separate aim trial independently.','',
               '| Distance(in) | Previous RPM | Trial RPM | Delta |','|---:|---:|---:|---:|']
        lines += [f'| {p["distance"]:.4f} | {p["rpm"]:.3f} | {v:.3f} | {v-p["rpm"]:+.3f} |' for p,v in zip(baseline,values)]
        (ROOT/'scripts/ShotRpmVisualTrial_2026_review.md').write_text('\n'.join(lines)+'\n')
    subprocess.run([sys.executable,str(ROOT/'scripts/build_shot_map_visualizer_2026.py')],check=True)
    print('Previous RPMs restored.' if args.restore else 'Smooth RPM trial applied to all active distance rows.')


if __name__=='__main__':main()
