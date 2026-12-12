'use strict';
const assert=require('node:assert/strict');
const fs=require('node:fs');
const vm=require('node:vm');
const api=require('../strategy_planner_2026.js');
const data=JSON.parse(fs.readFileSync(process.argv[2],'utf8'));
let checks=0;
function check(v,msg){checks++;assert.ok(v,msg);}
function eq(a,b,msg){checks++;assert.deepEqual(a,b,msg);}
const plan=answers=>api.buildPlan(answers);

// All autonomous recommendations and explicit agreements.
for(const partnerAuto of ['unknown','park','preloads','eight'])for(const autoReliable of ['unconfirmed','confirmed']){
  const expected=autoReliable==='confirmed'&&['preloads','eight'].includes(partnerAuto)?partnerAuto:'solo';
  eq(plan({partnerAuto,autoReliable}).auto,expected,'autonomous recommendation honors evidence');
  for(const autoChoice of ['solo','preloads','eight']){
    const p=plan({partnerAuto,autoReliable,autoChoice});eq(p.auto,autoChoice,'explicit coach choice retained');
    if(autoChoice!==expected&&autoChoice!=='solo')check(p.warnings.length>0,'conflicting autonomous commitment visible');
  }
}
for(const partnerTeleop of ['unknown','weak','stationary','mobile','turret'])for(const opponent of ['mixed','stationary','mobile'])for(const priority of ['rp','win'])for(const matchType of ['qualification','playoff']){
  const p=plan({partnerTeleop,opponent,priority,matchType});
  const expected=['weak','unknown'].includes(partnerTeleop)?'defense':opponent==='stationary'&&(priority==='win'||matchType==='playoff')?'pressure':partnerTeleop==='turret'?'vertical':'horizontal';
  eq(p.tele,expected,'recommended role keeps useful scoring active');
  eq(p.cadence,p.bothShoot,'fast-burst call applies only to two shooters');
}
for(let balls=0;balls<=4;balls++)for(let partnerBalls=0;partnerBalls<=4;partnerBalls++)for(const matchType of ['qualification','playoff']){
  const p=plan({balls,partnerBalls,matchType});eq(p.endgame.park,matchType!=='playoff'||balls<3,'our playoff load boundary');eq(p.partnerParks,matchType!=='playoff'||partnerBalls<3,'partner playoff load boundary');
}
for(let autoTips=0;autoTips<=3;autoTips++)eq(plan({autoTips}).remainingTips,7-autoTips,'tips count across both periods');
eq(plan({}).parkingPoints,21,'team conservative parking target');
eq(plan({autoPark:false}).parkingPoints,16,'both leave and both TeleOp parks reach standard threshold');
check(!plan({bothPark:false}).parkingPotential,'missing end parks can lose parking target');
eq(plan({expected:'win'}).rpPotential,6,'win with all achievements');eq(plan({expected:'lose'}).rpPotential,3,'loss with all achievements');eq(plan({matchType:'playoff'}).rpPotential,null,'no playoff RP promise');
check(plan({partnerTeleop:'stationary',partnerCadence:'slow'}).calls.some(x=>x[0]==='CLEAR'),'slow shooter still communicates');
check(plan({teleopChoice:'pressure'}).steps.some(s=>s.includes('our own hive')),'spot occupation remains productive scoring');

// Schematic driving centerlines must use perimeter corridors unless explicitly opted into underpass.
function entersFrame(svg){
  const lines=[...svg.matchAll(/<polyline data-route="(travel|exit)" points="([^"]+)"/g)];
  for(const [,kind,points]of lines){const ps=points.split(' ').map(p=>p.split(',').map(Number));
    for(let i=1;i<ps.length;i++){const [a,b]=[ps[i-1],ps[i]];for(let k=0;k<=80;k++){const x=a[0]+(b[0]-a[0])*k/80,y=a[1]+(b[1]-a[1])*k/80;if(x>48&&x<96&&y>48&&y<96)return {kind,x,y};}}
  }return false;
}
for(const teleopChoice of ['horizontal','vertical','defense','pressure'])for(const ourSide of ['left','right'])for(const hiveFace of ['near','far'])for(const opponentHiveFace of ['near','far'])for(const partnerSpot of ['middle','fourth'])for(const alliance of ['red','blue'])for(const pressureRole of ['ours','partner'])for(const closeSpot of ['flower','second']){
  const p=plan({teleopChoice,ourSide,hiveFace,opponentHiveFace,partnerSpot,alliance,pressureRole,closeSpot,partnerTeleop:'turret',underHiveCleared:false});
  for(const phase of ['auton','teleop','endgame']){
    const svg=api.renderField(p,phase,data);check(!entersFrame(svg),`no unapproved center-frame transit: ${JSON.stringify({teleopChoice,ourSide,hiveFace,opponentHiveFace,partnerSpot,alliance,phase})}`);
    check(svg.includes('DRIVERS’ WALL'),'driver-relative orientation is explicit');check(svg.includes('data:image/webp;base64,'),'field embedded offline');
    const ids=[...svg.matchAll(/\bid="([^"]+)"/g)].map(x=>x[1]);eq(new Set(ids).size,ids.length,'diagram identifiers unique');
    check(!/NaN|undefined/.test(svg),'no invalid diagram coordinates');
  }
}
const defNear=api.renderField(plan({teleopChoice:'defense',opponentHiveFace:'near'}),'teleop',data);
const defFar=api.renderField(plan({teleopChoice:'defense',opponentHiveFace:'far'}),'teleop',data);
check(defNear!==defFar,'defense follows opponent hive independently');
eq(api.layout(plan({teleopChoice:'pressure',pressureRole:'ours',opponentHiveFace:'near'})).ours,[84,36],'pressure takes opponent near pocket');
eq(api.layout(plan({teleopChoice:'pressure',pressureRole:'ours',opponentHiveFace:'far'})).ours,[84,112],'pressure takes opponent far pocket');
for(const autoChoice of ['solo','eight','preloads'])check(!entersFrame(api.renderField(plan({autoChoice}),'auton',data)),'all autonomous role sketches avoid center frame');
const under=api.renderField(plan({teleopChoice:'vertical',underHiveCleared:true}),'teleop',data);check(under.includes('UNDERPASS'),'clearance opt-in reveals underpass');

// Persistence, adversarial input, and portable report.
const payload=api.exportPayload({team:'A',partner:'B',notes:'test',teleopChoice:'vertical'});
eq(api.importPayload(JSON.parse(JSON.stringify(payload))).team,'A','answers round-trip');
for(const bad of [null,{},[],{format:'other',version:1,answers:{}},{format:payload.format,version:2,answers:{}},{...payload,answers:[]}])assert.throws(()=>api.importPayload(bad));
const safe=api.clean({step:999,autoTips:-2,parkCall:Infinity,teleopChoice:'bad',bothPark:'false',notes:'x'.repeat(3000)});
eq(safe.step,3,'step bounded');eq(safe.autoTips,0,'tip count bounded');eq(safe.parkCall,15,'invalid number discarded');eq(safe.teleopChoice,'auto','unknown strategy discarded');eq(safe.bothPark,true,'boolean type enforced');eq(safe.notes.length,2000,'note length bounded');
const evil='<img src=x onerror="alert(1)"><script>alert(2)</script>';
const report=api.reportHTML({team:evil,partner:evil,notes:evil},data,'body{color:black}');
check(!report.includes(evil),'report escapes user input');eq((report.match(/<svg /g)||[]).length,3,'report includes all phase diagrams');check(report.includes('Apache License'),'license travels with report');check(!/<script\b|<link\b|<iframe\b|<img\b/.test(report),'exported report has no runtime or remote dependencies');
for(let step=0;step<4;step++){const html=api.renderQuestions({...api.DEFAULTS,step});check(html.includes('data-field'),'each questionnaire step offers controls');check(!html.includes('undefined'),'step renders cleanly');}

// Exercise actual mount/event handlers with a small, non-rendering DOM fixture.
function fixture(blockStorage=false){
  const listeners={},nodes={};
  const node=id=>nodes[id]||(nodes[id]={innerHTML:'',textContent:'',disabled:false,value:'',dataset:{},setAttribute(){},focus(){},scrollIntoView(){},addEventListener(k,fn){listeners[id+':'+k]=fn;}});
  const doc={getElementById:node,querySelector(q){if(q==='style')return {textContent:'body{color:black}'};return node(q);},querySelectorAll(){return [];},addEventListener(k,fn){listeners[k]=fn;},createElement(){return {click(){},remove(){}};},body:{appendChild(){},classList:{add(){},remove(){}}}};
  const storage=new Map();global.localStorage={getItem:k=>{if(blockStorage)throw Error('blocked');return storage.get(k)||null;},setItem:(k,v)=>{if(blockStorage)throw Error('blocked');storage.set(k,v);}};
  global.print=()=>{};global.confirm=()=>true;global.addEventListener=(k,fn)=>{listeners['window:'+k]=fn;};
  const app=api.mount(doc,data);
  return {doc,nodes,listeners,app,change(key,value,type='select-one'){listeners.change({target:{dataset:{field:key},value,type,checked:value,matches(){return false;},closest(){return null;}}});},click(action,value){listeners.click({target:{closest(){return {dataset:{action,value}};}}});}};
}
let fx=fixture();check(fx.nodes.result.innerHTML.includes('One scores.'),'initial recommendation visible');
fx.change('partnerTeleop','stationary');eq(fx.app.getState().partnerSpot,'middle','stationary partner defaults middle');check(fx.nodes.result.innerHTML.includes('Close lane'),'answer changes visible plan');
fx.change('expectDefense',true,'checkbox');eq(fx.app.getState().partnerSpot,'fourth','defense selects separated pocket');
fx.click('next');eq(fx.app.getState().step,1,'next navigates wizard');eq(fx.app.getState().phase,'auton','wizard shows matching phase diagram');fx.click('step','3');eq(fx.app.getState().step,3,'direct step navigation');
fx.click('phase','endgame');check(fx.nodes.result.innerHTML.includes('Endgame approach'),'phase tab rerenders diagram');
fx.click('print');eq((fx.nodes['print-report'].innerHTML.match(/<svg /g)||[]).length,3,'print includes all three diagrams');fx.listeners['window:afterprint']();eq(fx.nodes['print-report'].innerHTML,'','print cleanup');fx.click('new');eq(fx.app.getState().step,0,'new match resets wizard');eq(fx.app.getState().partnerTeleop,'unknown','new match clears old partner assumptions');
fx=fixture(true);check(fx.nodes['save-status'].textContent.includes('unavailable'),'file storage failure explained');fx.change('partnerTeleop','turret');eq(fx.app.getState().partnerTeleop,'turret','blocked storage does not break questionnaire');

// Run the actual generated inline script with no network APIs at all.
const html=fs.readFileSync(process.argv[3],'utf8'),script=html.match(/<script>([\s\S]*?)<\/script>/)[1];
const fresh=fixture();const context={document:fresh.doc,localStorage:{getItem(){return null;},setItem(){}},setTimeout(){return 1;},clearTimeout(){},Blob,URL,print(){},addEventListener(){}};
vm.createContext(context);vm.runInContext(script,context,{timeout:5000});check(fresh.nodes.result.innerHTML.includes('match'),'generated offline page mounts with no fetch, server or external libraries');
console.log(JSON.stringify({checks,diagrams:'all strategy/side/face/pocket combinations',offlineMount:true}));
