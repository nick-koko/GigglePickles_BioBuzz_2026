#!/usr/bin/env python3
"""Build positioning-only .pp files from production Java route/control-point export.

First run ShotSpotMove2026Test with an output JSON path using the desktop test
classpath. No geometry is copied into this script. Visualizer timing does not
simulate localization readiness, timeout, settling, or holding until Stop.
"""
import argparse
import datetime
import json
from pathlib import Path
from export_pp_2026 import REPO_ROOT,robot_settings


def build(source,outdir):
    data=json.loads(source.read_text(encoding='utf-8'));outdir.mkdir(parents=True,exist_ok=True)
    for route in data['routes']:
        lines=[]
        for i,path in enumerate(route['paths']):
            segments=[]
            for s in path['headings']:
                segments.append(dict(startProgress=s['startProgress'],endProgress=s['endProgress'],
                    interpolationType='linear',reversed=False,continueFromPrevious=False,
                    parameters=dict(startDeg=s['startDeg'],endDeg=s['endDeg'])))
            heading=dict(type='piecewise',reverse=False,degrees=0,startDeg=segments[0]['parameters']['startDeg'],
                         endDeg=segments[-1]['parameters']['endDeg'],piecewiseHeading=dict(segments=segments))
            lines.append(dict(kind='atomic',id=f"move-{route['spot']}-{i}",endPoint=path['points'][-1],
                              controlPoints=path['points'][1:-1],heading=heading,color='#4e79a7',locked=False,
                              waitBeforeMs=0,waitAfterMs=0,waitBeforeName='',waitAfterName='',
                              name=f"start_to_{route['spot'].lower()}_{i+1}"))
        pp=dict(version='2.0.0',timestamp=datetime.datetime.now(datetime.timezone.utc).isoformat(timespec='milliseconds').replace('+00:00','Z'),
                startPoint={**data['start'],'headingDeg':data['startHeading'],'locked':False},
                lines=lines,shapes=[],sequence=[dict(kind='path',lineId=line['id']) for line in lines],
                fieldPoints=[],robot=robot_settings(),activePaths=[])
        output=outdir/f"MoveToShootingTestSpotAuto__{route['spot']}.pp"
        output.write_text(json.dumps(pp,indent=2)+'\n',encoding='utf-8')
        print(f'Wrote {output.name}: {len(lines)} paths')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--source',type=Path,default=REPO_ROOT/'build/shooter-config-checks/move-spots.json')
    p.add_argument('--outdir',type=Path,default=REPO_ROOT/'pedro_paths')
    a=p.parse_args();build(a.source,a.outdir)
