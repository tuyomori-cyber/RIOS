import assert from 'node:assert/strict';
import {diagnoseEquipment} from './equipment-diagnostics.mjs';
import {validateCollisionGeometry} from './collision.mjs';
import {validatePortDefinitions} from './connections.mjs';

const identity = [[1,0,0],[0,1,0],[0,0,1]];
const box = (id,center=[0,0,0]) => ({id,body_id:'body',purpose:['collision'],shape:{type:'box',center_mm:center,size_mm:[10,10,10]}});
const def = (id,quality='exact',geometry=[box('volume')]) => ({id,bodies:[{id:'body',...(geometry.length ? {collision_quality:quality} : {})}],geometry,ports:[{id:'mount',body_id:'body',kind:'fixed',interface:'mount',position_mm:[0,0,0],max_connections:1}]});
const comp = (id,definition_id,x) => ({id,definition_id,position_mm:[x,0,0],orientation:identity});
const pose = c => ({position:c.position_mm,orientation:c.orientation});
function run(a,b,x=20,connections=[]) {
  for (const d of [a,b]) { validateCollisionGeometry(d); validatePortDefinitions(d); }
  return diagnoseEquipment(connections,new Map([['a',comp('a',a.id,0)],['b',comp('b',b.id,x)]]),new Map([[a.id,a],[b.id,b]]),pose);
}
const pair = result => result.geometry.pairs[0];
// 全精度の組合せと幾何境界を、部品順序に依存せず確認する。
const qualityExpectations = [
  ['exact','exact',['overlap','contact','separated']],
  ['exact','outer_bound',['unknown','nonoverlap','separated']],
  ['outer_bound','outer_bound',['unknown','nonoverlap','separated']],
  ['exact','approximate',['unknown','unknown','unknown']],
  ['outer_bound','approximate',['unknown','unknown','unknown']],
  ['approximate','approximate',['unknown','unknown','unknown']]
];
for (const [qa,qb,expected] of qualityExpectations) for (const [index,x] of [9,10,20].entries()) {
  for (const [left,right] of [[qa,qb],[qb,qa]]) {
    const diagnostic = run(def('A',left),def('B',right),x);
    assert.equal(pair(diagnostic).status,expected[index],`${left}/${right} x=${x}`);
    assert.equal(pair(diagnostic).shapePairs[0].result,['overlap','contact','separated'][index]);
  }
}
assert.equal(run(def('A'),def('B')).status,'clear');
assert.equal(pair(run(def('A'),def('B'),10)).status,'contact');
assert.equal(run(def('A'),def('B'),9).status,'overlap');
assert.equal(run(def('A','outer_bound'),def('B'),20).status,'clear');
assert.equal(run(def('A','outer_bound'),def('B'),9).status,'unknown');
assert.equal(run(def('A','outer_bound'),def('B'),10).status,'clear');
assert.equal(pair(run(def('A','outer_bound'),def('B'),10)).status,'nonoverlap');
assert.deepEqual(pair(run(def('A','outer_bound'),def('B'),9)).reasons,['outer_bound_not_separated']);
for (const x of [9,10,20]) assert.ok(pair(run(def('A','approximate'),def('B'),x)).reasons.includes('approximate_geometry'));
const missing = run(def('A','exact',[]),def('B'));
assert.equal(missing.status,'unknown');
assert.ok(missing.geometry.issues.some(i => i.reason === 'missing_geometry' && i.componentId === 'a'));
assert.deepEqual(pair(missing).reasons,['missing_geometry']);
const unsupported = {id:'unknown',body_id:'body',purpose:['collision'],shape:{type:'mesh',center_mm:[0,0,0]}};
const multi = run(def('A','exact',[box('first'),unsupported]),def('B'),20);
assert.equal(multi.status,'unknown');
assert.ok(pair(multi).reasons.includes('unsupported_shape_pair'));
assert.ok(multi.geometry.issues.some(i => i.reason === 'unsupported_geometry' && i.geometryId === 'unknown'));
assert.equal(run(def('A','exact',[box('first'),unsupported]),def('B'),9).status,'overlap');
const multiSeparated = run(def('A','exact',[box('first'),box('second',[20,0,0])]),def('B'),20);
assert.equal(multiSeparated.status,'overlap');
assert.equal(pair(multiSeparated).shapePairs.length,2);
const severalClear = run(def('A','exact',[box('first'),box('second',[-20,0,0])]),def('B'),20);
assert.equal(pair(severalClear).status,'separated');
const severalContact = run(def('A','exact',[box('first'),box('second',[-20,0,0])]),def('B'),10);
assert.equal(pair(severalContact).status,'contact');
assert.deepEqual(pair(severalContact).shapePairs.map(p => p.result),['contact','separated']);
assert.equal(pair(run(def('A'),def('B'),10-0.5e-8)).status,'contact');
assert.equal(pair(run(def('A'),def('B'),10-2e-8)).status,'overlap');
assert.equal(pair(run(def('A'),def('B'),10+2e-8)).status,'separated');
const connection = [{id:'join',a:{component_id:'a',port_id:'mount'},b:{component_id:'b',port_id:'mount'}}];
const connected = run(def('A'),def('B'),0,connection);
assert.equal(connected.connection.status,'valid');
assert.equal(connected.connection.fixedPairs.length,1);
assert.equal(connected.status,'overlap');
const invalid = run(def('A'),def('B'),20,connection);
assert.equal(invalid.status,'invalid_connection');
assert.match(invalid.connection.reason,/接続位置不一致/);
assert.equal(invalid.geometry.status,'clear');
const badWithOverlap = run(def('A'),def('B'),9,connection);
assert.equal(badWithOverlap.status,'invalid_connection');
assert.equal(badWithOverlap.geometry.status,'overlap');
const defs = new Map([['A',def('A')],['B',def('B')]]);
const comps = new Map([['a',comp('a','A',0)],['b',comp('b','B',0)]]);
let firstPose = true;
assert.throws(() => diagnoseEquipment(connection,comps,defs,c => {
  if (firstPose) { firstPose = false; throw new Error('姿勢計算の故障'); }
  return pose(c);
}),/姿勢計算の故障/);
const belt = {id:'BELT',bodies:[],geometry:[],ports:[]};
const withBelt = diagnoseEquipment([],new Map([['a',comp('a','A',0)],['b',comp('b','B',20)],['belt',comp('belt','BELT',0)]]),new Map([['A',def('A')],['B',def('B')],['BELT',belt]]),pose);
assert.equal(withBelt.status,'unknown');
assert.ok(withBelt.geometry.issues.some(i => i.reason === 'non_rigid_geometry_unavailable' && i.componentId === 'belt'));
const empty = diagnoseEquipment([],new Map(),new Map(),pose);
assert.equal(empty.status,'unknown');
assert.ok(empty.geometry.issues.some(i => i.reason === 'insufficient_rigid_bodies'));
// 診断を得るには、設備の全体変換後も所属IDと形状関係が一致する必要がある。
const turned = [[0,-1,0],[1,0,0],[0,0,1]];
const moved = new Map([['a',{...comp('a','A',0),position_mm:[100,50,-2],orientation:turned}],['b',{...comp('b','B',9),position_mm:[100,59,-2],orientation:turned}]]);
const transformed = diagnoseEquipment([],moved,defs,pose);
assert.deepEqual(transformed.geometry,run(def('A'),def('B'),9).geometry);
const cylinder = (id,inner,outer) => ({id,body_id:'body',purpose:['collision'],shape:{type:'cylinder',center_mm:[0,0,0],axis:[0,0,1],length_mm:20,inner_radius_mm:inner,outer_radius_mm:outer}});
assert.equal(pair(run(def('A','exact',[cylinder('shaft',0,10)]),def('B','exact',[cylinder('ring',10,15)]),0)).status,'contact');
assert.equal(pair(run(def('A','exact',[cylinder('shaft',0,10)]),def('B','exact',[cylinder('ring',9,15)]),0)).status,'overlap');
assert.equal(pair(run(def('A','exact',[cylinder('shaft',0,10)]),def('B','exact',[cylinder('ring',10,15)]),1)).status,'overlap');
console.log('PASS 設備診断: 接続、精度、剛体の形状和集合、未対応・非剛体');
