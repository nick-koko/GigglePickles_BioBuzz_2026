/* Offline control-wiring checks. This is not a browser/layout test. */
const fs=require('fs'),vm=require('vm'),assert=require('assert');
const data=JSON.parse(fs.readFileSync(process.argv[2],'utf8'));
const source=fs.readFileSync(require('path').join(__dirname,'../shot_map_visualizer_2026.js'),'utf8');
const {createShotMapModel}=require('../shot_map_visualizer_2026.js');
const model=createShotMapModel(data);
assert.equal(model.pivot(10,20,0).x,data.robotGeometry.pivotCompensationEnabled?11.5:10);
assert.equal(model.pivot(10,20,90).y,data.robotGeometry.pivotCompensationEnabled?21.5:20);
assert.equal(model.pivot(10,20,-180).x,data.robotGeometry.pivotCompensationEnabled?8.5:10);
if(process.argv[3]){
  const cases=JSON.parse(fs.readFileSync(process.argv[3],'utf8'));
  console.log(JSON.stringify(cases.map(([x,y,d])=>{const s=model.solution(x,y),a=model.lookupDistance(d);return [model.aim(x,y).target,...a.values,s.aimX,s.aimY,s.positionRpm,model.lookupDistance(d,y).values[0]];})));
}else{
  const elements=new Map(),context=new Proxy({}, {get:(o,k)=>o[k]||(o[k]=()=>{}),set:(o,k,v)=>(o[k]=v,true)});
  function element(id){if(!elements.has(id))elements.set(id,{id,value:'',valueAsNumber:NaN,checked:['showPoints','showRanges','showField','showCorridor'].includes(id),width:id==='curve'?1220:860,height:id==='curve'?270:860,dataset:{},listeners:{},attrs:{},classList:{toggle(){}},getContext:()=>context,getBoundingClientRect:()=>({left:0,top:0,width:860,height:860}),addEventListener(k,fn){this.listeners[k]=fn;},setAttribute(k,v){this.attrs[k]=v;}});return elements.get(id);}
  const imageDraws=[];context.drawImage=(...args)=>imageDraws.push(args);
  const root={querySelector:selector=>element(selector.slice(1))};
  element('heatOpacity').value='0.25';
  class FakeImage { constructor(){this.complete=true;this.naturalWidth=1080;} set src(value){this._src=value;if(this.onload)this.onload();} }
  vm.runInNewContext('const SHOT_MAP_DATA='+JSON.stringify(data)+';\n'+source,{module:{exports:{}},Image:FakeImage,document:{getElementById:()=>root,createElement:()=>element('scratch')},console});
  const imageDraw=imageDraws.find(args=>args[0] instanceof FakeImage);
  assert(imageDraw,'Embedded Pedro field is drawn');
  assert(Math.abs(imageDraw[1]-(54-1.25/144*752))<1e-9,'Image keeps Pedro wall overhang');
  assert(Math.abs(imageDraw[2]-(54+1.25/144*752))<1e-9,'Y increases upward without image flipping');
  assert.equal(imageDraw[3],752,'Full image retains its 144-inch tile scale');
  assert(element('fieldAttribution').textContent.includes('Pedro'));
  element('showField').checked=false;element('showField').listeners.change();
  element('heatOpacity').value='0.5';element('heatOpacity').listeners.input();
  assert(element('counts').innerHTML.includes(String(data.anchors.length)));
  assert(element('rpmReadout').textContent.endsWith('RPM'));
  element('robotX').valueAsNumber=105;element('robotY').valueAsNumber=12;element('robotX').listeners.change();
  assert.equal(element('rpmReadout').textContent,model.solution(105,12).rpm.toFixed(0)+' RPM');
  element('robotX').valueAsNumber=NaN;element('robotX').listeners.change();assert(element('positionError').textContent.includes('finite'));
  element('tabRpm').listeners.click();assert.equal(element('tabRpm').attrs['aria-selected'],'true');assert(element('tableBody').innerHTML.includes('R43'));
  element('tableBody').listeners.click({target:{closest:()=>({dataset:{kind:'rpm',index:'0'}})}});assert(element('distanceSelection').textContent.includes('Distance row R1'));
  element('colorMode').value='correction';element('colorMode').listeners.change();assert(element('colorScale').textContent.includes('in'));
  element('half').value='upper';element('half').listeners.change();assert(Number(element('robotY').value)>=72);
  element('autonStart').listeners.click();
  assert.equal(Number(element('robotX').value),Number(data.robotGeometry.autonStart[0].toFixed(4)));
  assert.equal(Number(element('robotY').value),Number(data.robotGeometry.autonStart[1].toFixed(4)));
  assert.equal(Number(element('robotHeading').value),data.robotGeometry.autonStart[2]);
  element('robotHeading').valueAsNumber=0;element('robotHeading').listeners.change();
  element('half').value='upper';element('half').listeners.change();
  element('tabPositions').listeners.click();element('search').value='A001';element('search').listeners.input();assert(element('tableBody').innerHTML.includes('A001U'));assert(!element('tableBody').innerHTML.includes('A002U'));
  element('search').value='F1';element('search').listeners.input();assert(element('tableBody').innerHTML.includes('F1'));
  console.log('Passed offline initialization, field inputs, validation, tabs, distance selection, color, half and search checks.');
}
