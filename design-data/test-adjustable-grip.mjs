import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {prepareEquipment} from './equipment-model.mjs';
import {makeExampleSolidCatalog} from './equipment-solid-profile.mjs';
import {diagnoseEquipment} from './equipment-diagnostics.mjs';
import {createFeedMotion} from './equipment-motion.mjs';
import {diagnoseMachiningSweep,findCuttingVolumes} from './machining-sweep.mjs';
import {resolveCuttingContact} from './cutting-contact.mjs';

const read=p=>JSON.parse(readFileSync(new URL(p,import.meta.url),'utf8'));
const base=read('./component_catalog.json');base.definitions.push(...read('./equipment-example-catalog.json').definitions);
const profile=read('./equipment-solid-profile.json');profile.exact_definition_ids.push('DRL-030');
const catalog=makeExampleSolidCatalog(base,profile), ids=new Set(read('./material_catalog.json').materials.map(x=>x.id));
const original=read('./fixtures/equipment_b_draft.json');
const pair=(model,fixture)=>diagnoseEquipment(fixture.connections,model.components,model.defs,model.bodyPose).geometry.pairs.find(p=>[p.a.componentId,p.b.componentId].includes('holder')&&[p.a.componentId,p.b.componentId].includes('drill'));
for(const [definition,opening] of [['DRL-010',10],['DRL-030',20]]) {
  const f=structuredClone(original);f.components.find(c=>c.id==='drill').definition_id=definition;f.components.find(c=>c.id==='holder').grip_openings_mm.grip=opening;
  const model=prepareEquipment(catalog,f,ids), p=pair(model,f);
  assert.equal(p.status,'contact');assert.ok(p.shapePairs.some(x=>x.a==='clamp_collision'&&x.b==='shank_collision'&&x.result==='contact'));
  const contact=resolveCuttingContact({...model,tool:{componentId:'drill',featureId:'cutting'},workpiece:{componentId:'workpiece',featureId:'workpiece'}}), motion=createFeedMotion(model,{componentId:'actuator',jointId:'slide'});
  assert.equal(diagnoseMachiningSweep({model,fixture:f,motion,startPosition:0,endPosition:20,startDepth:0,endDepth:20,cuttingVolumes:findCuttingVolumes(contact)}).status,'clear');
  const detached=structuredClone(f);detached.connections=detached.connections.filter(c=>c.id!=='tool_grip');assert.equal(pair(prepareEquipment(catalog,detached,ids),detached).status,'contact');
  const wrong=structuredClone(f);wrong.components.find(c=>c.id==='holder').grip_openings_mm.grip=opening===10?20:10;assert.throws(()=>prepareEquipment(catalog,wrong,ids),/開口径と対象径/);
  const invalid=structuredClone(f);invalid.components.find(c=>c.id==='holder').grip_openings_mm.grip=31;assert.throws(()=>prepareEquipment(catalog,invalid,ids),/開口径不正/);
  const interference=structuredClone(catalog);interference.definitions.find(d=>d.id===definition).geometry.find(g=>g.id==='shank_collision').shape.outer_radius_mm+=1;
  assert.equal(pair(prepareEquipment(interference,f,ids),f).status,'overlap');
  const r=[[0,0,1],[0,1,0],[-1,0,0]],mat=(m,v)=>m.map(row=>row.reduce((s,x,i)=>s+x*v[i],0)),mul=(a,b)=>a.map(row=>b[0].map((_,i)=>row.reduce((s,x,j)=>s+x*b[j][i],0)));
  const moved=structuredClone(f);for(const c of moved.components){c.position_mm=mat(r,c.position_mm).map((x,i)=>x+[30,40,50][i]);c.orientation=mul(r,c.orientation);}
  assert.deepEqual(pair(prepareEquipment(catalog,moved,ids),moved),p);
}
const missing=structuredClone(original);delete missing.components.find(c=>c.id==='holder').grip_openings_mm;assert.throws(()=>prepareEquipment(catalog,missing,ids),/開口径不正/);
const bad=structuredClone(catalog);bad.definitions.find(d=>d.id==='EX-CLP-01').geometry.find(g=>g.id==='clamp_collision').shape.center_mm[0]=1;assert.throws(()=>prepareEquipment(bad,original,ids),/軸または範囲不正/);
console.log('PASS 設備B: 開口径、10/30 mm工具の接触・干渉・送り区間、解除、異常と全体変換');
