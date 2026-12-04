import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {validateConnections, validatePortDefinitions} from './connections.mjs';

const read = name => JSON.parse(readFileSync(new URL(name,import.meta.url),'utf8'));
const catalog = read('./component_catalog.json');
const fixture = read('./fixtures/parallel_bearings.json');
const clone = value => structuredClone(value);
const pose = c => ({position:c.position_mm,orientation:c.orientation});
function check(catalogue, assembly) {
  const defs = new Map(catalogue.definitions.map(def => [def.id,def]));
  for (const def of defs.values()) validatePortDefinitions(def);
  const components = new Map(assembly.components.map(c => [c.id,c]));
  return validateConnections(assembly.connections,components,defs,pose);
}

const result = check(catalog,fixture);
assert.equal(result.fixedPairs.length,6);
assert.equal(result.links.size,0);
assert.equal(result.fixedConnections.find(c=>c.id==='motor_mount').relativeOrientation,'unknown');
const framed=clone(catalog), groundMount=framed.definitions.find(d=>d.id==='GND-01').ports.find(p=>p.id==='p0'), motorMount=framed.definitions.find(d=>d.id==='MOT-01').ports.find(p=>p.id==='mount');
groundMount.orientation_on_body=[[1,0,0],[0,1,0],[0,0,1]]; motorMount.orientation_on_body=[[1,0,0],[0,1,0],[0,0,1]];
assert.equal(check(framed,fixture).fixedConnections.find(c=>c.id==='motor_mount').relativeOrientation,'verified');
const turnedMotor=clone(fixture); turnedMotor.components.find(c=>c.id==='motor').orientation=[[0,-1,0],[1,0,0],[0,0,1]];
assert.throws(()=>check(framed,turnedMotor),/固定ポート姿勢不一致/);
const missingFrame=clone(framed); delete missingFrame.definitions.find(d=>d.id==='MOT-01').ports.find(p=>p.id==='mount').orientation_on_body;
assert.equal(check(missingFrame,fixture).fixedConnections.find(c=>c.id==='motor_mount').relativeOrientation,'unknown');
const reversed = clone(fixture);
for (const conn of reversed.connections) [conn.a,conn.b] = [conn.b,conn.a];
assert.equal(check(catalog,reversed).fixedPairs.length,6);

const eccentric = clone(fixture); eccentric.components.find(c => c.id === 'bearing1').position_mm[0] = 1;
assert.throws(() => check(catalog,eccentric),/接続位置不一致/);
const tilted = clone(fixture); tilted.components.find(c => c.id === 'bearing1').orientation = [[1,0,0],[0,0,-1],[0,1,0]];
assert.throws(() => check(catalog,tilted),/軸不一致/);
const wrongBore = clone(catalog); wrongBore.definitions.find(d => d.id === 'BRG-01').ports.find(p => p.id === 'bore').interface = 'shaft_bore_25';
assert.throws(() => check(wrongBore,fixture),/ポート不適合/);
const overhang = clone(fixture); overhang.connections = overhang.connections.filter(c => c.id !== 'bearing2_mount');
overhang.components.find(c => c.id === 'bearing2').position_mm[2] = 191;
overhang.connections.find(c => c.id === 'bearing2_shaft').b.attachment.offset_mm = 191;
assert.throws(() => check(catalog,overhang),/軸端からはみ出し/);
const overlapping = clone(fixture); overlapping.connections = overlapping.connections.filter(c => !['bearing1_mount','bearing2_mount'].includes(c.id));
overlapping.components.find(c => c.id === 'bearing2').position_mm[2] = 59;
overlapping.connections.find(c => c.id === 'bearing2_shaft').b.attachment.offset_mm = 59;
assert.throws(() => check(catalog,overlapping),/軸上占有重複/);
const badDiameter = clone(catalog); badDiameter.definitions.find(d => d.id === 'DRL-010').ports[0].diameter_mm = Infinity;
assert.throws(() => validatePortDefinitions(badDiameter.definitions.find(d => d.id === 'DRL-010')),/把持径または把持長不正/);
console.log('PASS 独立した接続検証: 軸受の接続順、偏心、傾き、径、軸端、占有区間とポート寸法');
