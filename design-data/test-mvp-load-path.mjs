import assert from 'node:assert/strict';
import {assessMvpLoadPath} from './network.mjs';

const edge=(id,a,b,capacity,support='supported')=>({id,a,b,capacity,support});
const evaluate=(edges,demand=100,other={})=>assessMvpLoadPath({edges,source:'load',grounds:['ground'],demand,...other});
const two=[edge('a','load','x',60),edge('b','x','ground',60),edge('c','load','y',60),edge('d','y','ground',60)];
assert.equal(evaluate(two).status,'unavailable');
assert.equal(evaluate([...two,edge('e','load','ground',100)]).status,'ok');
assert.equal(evaluate([...two,edge('e','load','ground',null)]).status,'unknown');
assert.equal(evaluate([...two,edge('e','load','ground',null,'unknown'),edge('f','load','ground',100)]).status,'ok');
assert.equal(evaluate([...two,edge('e','load','ground',null,'blocked')]).status,'unavailable');
assert.equal(evaluate([edge('a','load','x',100),edge('b','x','ground',100)],100,{bodyCapacities:[{node:'x',capacity:99}]}).status,'unavailable');
assert.equal(evaluate([edge('a','load','x',100),edge('b','x','ground',100)],100,{bodyCapacities:[{node:'x',capacity:100}]}).status,'ok');
assert.equal(evaluate([],100,{grounds:[]}).reason,'ground_not_defined');
assert.equal(evaluate([],100,{source:'ground'}).status,'ok');
assert.throws(()=>evaluate([edge('a','load','ground',-1)]));
console.log('PASS MVP支持経路: 並列定格・未知・切断・部材定格・境界');
