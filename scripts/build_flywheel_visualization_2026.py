#!/usr/bin/env python3
"""Refresh the paired interactive model without regenerating historical reports."""
import argparse
import json
from pathlib import Path
import subprocess

from flywheel_dynamics_2026 import load_model


def build(output, states, model_file=None):
    here=Path(__file__).resolve().parent
    _,_,model=load_model(model_file or here/'flywheel_dynamics_2026.json')
    states.mkdir(parents=True,exist_ok=True)
    model_path=states/'merged-model.json'
    model_path.write_text(json.dumps(model),encoding='utf-8')
    code="""const fs=require('fs'),api=require(process.argv[1]),model=require(process.argv[2]),out=process.argv[3];
const traces=model.feeder_evidence.recorded_traces;
const states=[{}, {showVariation:true,view:'volley'},
 {reference:'historical',candidateLoad:'0.75',referenceLoad:'historical',aVoltage:10.5,bVoltage:14,weights:3,boost:0,boostEnd:0,down:8,ffMax:1.25,view:'volley'},
 {aInitial:3600,aTarget:3150,bInitial:0,bTarget:4000,bVoltage:11.4,aRamp:0,weights:6,boost:1,boostEnd:1,startUp:15,startDown:15},
 {aScenario:'recorded:'+traces[0].id,bScenario:'recorded:'+traces[1].id,showVariation:true},
 {aScenario:'recorded:'+traces[2].id,bScenario:'recorded:'+traces[3].id,candidateLoad:'0.80',referenceLoad:'0.50',view:'volley'}];
states.forEach((s,i)=>{const result=api.compare(model,s);
 for(const q of ['rpm','power'])fs.writeFileSync(out+'/state-'+i+'-'+q+'.json',JSON.stringify(api.chartConfig(result,q)));});
"""
    subprocess.run(['node','-e',code,str(here/'flywheel_dynamics_2026.js'),str(model_path.resolve()),str(states.resolve())],check=True)
    template=(here/'flywheel_response_model_2026.html').read_text(encoding='utf-8')
    values={'__MODEL_JSON__':json.dumps(model,separators=(',',':')),
            '__SCENARIOS_JSON__':(here/'flywheel_scenarios_2026.json').read_text(encoding='utf-8'),
            '__INITIAL_CHART__':(states/'state-0-rpm.json').read_text(encoding='utf-8'),
            '__SIMULATION_LIBRARY__':(here/'flywheel_dynamics_2026.js').read_text(encoding='utf-8')}
    for key,value in values.items():
        template=template.replace(key,value.replace('<','\\u003c') if key!='__SIMULATION_LIBRARY__' else value)
    if len(template.encode('utf-8'))>=1_000_000:raise ValueError('Inline model exceeds 1 MB')
    output.parent.mkdir(parents=True,exist_ok=True)
    output.write_text(template,encoding='utf-8')
    print(f'Wrote {output} ({len(template.encode("utf-8")):,} bytes); 12 representative chart states in {states}')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--states',type=Path,default=Path('build/flywheel-model-20261203'))
    a=p.parse_args();build(a.output,a.states)
