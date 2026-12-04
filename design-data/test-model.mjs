import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {prepareEquipment} from './equipment-model.mjs';
import {resolveCuttingContact} from './cutting-contact.mjs';
import {bodyKey,portKey,unorderedPairKey} from './identifiers.mjs';

const read = name => JSON.parse(readFileSync(new URL(name,import.meta.url),'utf8'));
const catalog = read('./component_catalog.json'), materials = read('./material_catalog.json');
const materialIds = new Set(materials.materials.map(m => m.id));
const fixture = read('./fixtures/holding_rotating_tool.json');
const clone = value => structuredClone(value);
const prep = (c=catalog,f=fixture) => prepareEquipment(c,f,materialIds);
const contact = model => resolveCuttingContact({...model,tool:{componentId:'drill',featureId:'cutting'},workpiece:{componentId:'workpiece',featureId:'workpiece'}});
const model = prep();
assert.deepEqual(contact(model).point,[0,0,0]);
assert.deepEqual(model.bodyPose(model.components.get('motor'),'rotor').position,[0,0,90]);
assert.throws(() => model.bodyPose({...model.components.get('motor')},'rotor'),/検証済み設備の剛体参照不正/);
assert.throws(() => prepareEquipment(catalog,fixture),/素材IDの検証が必要/);
const invalid = clone(fixture); invalid.components.find(c => c.id === 'drill').orientation[0][0] = 2;
assert.throws(() => prep(catalog,invalid),/姿勢不正/);
const invalidConnection = clone(fixture); invalidConnection.components.find(c => c.id === 'holder').position_mm[0] = 1;
assert.throws(() => prep(catalog,invalidConnection),/接続位置不一致/);
const edge = clone(catalog); edge.definitions.find(d => d.id === 'DRL-010').geometry.find(g => g.id === 'tip').shape.position_mm[0] = 25;
assert.deepEqual(contact(prep(edge)).point,[25,0,0]);
edge.definitions.find(d => d.id === 'DRL-010').geometry.find(g => g.id === 'tip').shape.position_mm[0] += 0.5e-8;
assert.ok(contact(prep(edge)).point[0] > 25);
edge.definitions.find(d => d.id === 'DRL-010').geometry.find(g => g.id === 'tip').shape.position_mm[0] = 25;
edge.definitions.find(d => d.id === 'DRL-010').geometry.find(g => g.id === 'tip').shape.position_mm[0] += 2e-8;
assert.throws(() => contact(prep(edge)),/加工面の範囲外/);
const reversed = clone(catalog); reversed.definitions.find(d => d.id === 'DRL-010').features.find(f => f.type === 'drill').cutting_direction = [0,0,1];
assert.throws(() => contact(prep(reversed)),/切削方向が不適合/);
assert.throws(() => resolveCuttingContact({...model,tool:{componentId:'drill',featureId:'cutting'},workpiece:{componentId:'workpiece',featureId:'workpiece'},point:[1,0,0]}),/接触条件/);

assert.notEqual(bodyKey('a/b','c'),bodyKey('a','b/c'));
assert.notEqual(portKey('a/b','c'),portKey('a','b/c'));
assert.notEqual(unorderedPairKey('a|b','c'),unorderedPairKey('a','b|c'));
assert.equal(unorderedPairKey('a','b'),unorderedPairKey('b','a'));
const ground = (id,port) => ({id,root_body_id:'base',bodies:[{id:'base'}],joints:[],ports:[{id:port,body_id:'base',kind:'fixed',interface:'mount',position_mm:[0,0,0],max_connections:1}],features:[],geometry:[]});
const identity = [[1,0,0],[0,1,0],[0,0,1]];
const component = (id,definition_id) => ({id,definition_id,position_mm:[0,0,0],orientation:identity});
const pairCatalog = {catalog_version:'0.1.0-draft',definitions:[ground('A','c'),ground('B','b/c'),ground('C','p'),ground('D','p')]};
const pairFixture = {schema_version:'0.1.0-draft',catalog_version:'0.1.0-draft',components:[component('a/b','A'),component('a','B'),component('x','C'),component('y','D')],connections:[
  {id:'one',a:{component_id:'a/b',port_id:'c'},b:{component_id:'x',port_id:'p'}},
  {id:'two',a:{component_id:'a',port_id:'b/c'},b:{component_id:'y',port_id:'p'}}
]};
assert.equal(prepareEquipment(pairCatalog,pairFixture,new Set()).connection.fixedPairs.length,2);
console.log('PASS 検証済み設備・初期姿勢、接触境界、複合IDの衝突');
