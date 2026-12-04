import assert from 'node:assert/strict';
import {classifyGeometryPair, extractGeometryPairs} from './collision.mjs';
const axes=[[1,0,0],[0,1,0],[0,0,1]];
const box = x => ({type:'box',center:[x,0,0],axes,half:[5,5,5]});
assert.equal(classifyGeometryPair(box(0),box(12)),'separated');
assert.equal(classifyGeometryPair(box(0),box(10)),'contact');
assert.equal(classifyGeometryPair(box(0),box(9)),'overlap');
assert.equal(classifyGeometryPair(box(0),box(10+0.5e-8)),'contact');
assert.equal(classifyGeometryPair(box(0),box(10+2e-8)),'separated');
const cylinder = (inner,outer,z=0) => ({type:'cylinder',center:[0,0,z],axis:[0,0,1],halfLength:5,inner,outer});
assert.equal(classifyGeometryPair(cylinder(0,10),cylinder(10,15)),'contact');
assert.equal(classifyGeometryPair(cylinder(0,10),cylinder(9,15)),'overlap');
assert.equal(classifyGeometryPair(cylinder(0,10),cylinder(11,15)),'separated');
assert.equal(classifyGeometryPair(cylinder(0,10),cylinder(0,10,10)),'contact');
assert.equal(classifyGeometryPair(cylinder(0,10),cylinder(0,10,11)),'separated');
assert.equal(classifyGeometryPair(box(0),cylinder(0,10)),'overlap');
assert.equal(classifyGeometryPair(box(100),cylinder(0,10)),'separated');
assert.equal(classifyGeometryPair(cylinder(0,10),box(100)),'separated');
assert.equal(classifyGeometryPair(box(15),cylinder(0,10)),'contact');
const offset = {...cylinder(0,10),center:[1,0,0]};
assert.equal(classifyGeometryPair(cylinder(0,10),offset),'overlap');
const tilted = {...cylinder(0,10),axis:[0,1,0]};
assert.equal(classifyGeometryPair(cylinder(0,10),tilted),'unknown');
assert.equal(classifyGeometryPair(cylinder(0,10),{...tilted,center:[100,0,0]}),'separated');
assert.equal(classifyGeometryPair({...box(0),half:[1,1,1]},cylinder(5,10)),'separated');
assert.equal(classifyGeometryPair({...box(0),center:[6,0,0],half:[1,1,1]},cylinder(5,10)),'overlap');
assert.equal(classifyGeometryPair(cylinder(0,10),{...cylinder(0,10),center:[20,0,0]}),'contact');
assert.equal(classifyGeometryPair(cylinder(0,10),{...cylinder(0,10),center:[21,0,0]}),'separated');
assert.equal(classifyGeometryPair(cylinder(10,15),{...cylinder(0,2),center:[1,0,0]}),'separated');
assert.equal(classifyGeometryPair(cylinder(10,15),{...cylinder(0,2),center:[8,0,0]}),'contact');
console.log('PASS 独立した幾何判定: 離隔・接触・重複・未対応');
const shapes = [
  {label:'a1',componentId:'a',bodyId:'body'},
  {label:'a2',componentId:'a',bodyId:'body'},
  {label:'a3',componentId:'a',bodyId:'other'},
  {label:'b1',componentId:'b',bodyId:'body'},
  {label:'slash1',componentId:'a/body',bodyId:'x'},
  {label:'slash2',componentId:'a',bodyId:'body/x'}
];
const pairs = extractGeometryPairs(shapes).map(pair => pair.map(shape => shape.label));
assert.equal(pairs.length, 14);
assert.ok(!pairs.some(pair => pair[0] === 'a1' && pair[1] === 'a2'));
assert.ok(pairs.some(pair => pair[0] === 'a1' && pair[1] === 'a3'));
assert.ok(pairs.some(pair => pair[0] === 'a1' && pair[1] === 'b1'));
assert.ok(pairs.some(pair => pair[0] === 'slash1' && pair[1] === 'slash2'));
console.log('PASS 判定対象抽出: 同一剛体の除外と異なる剛体の組');
