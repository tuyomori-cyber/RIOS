import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {prepareEquipment} from './equipment-model.mjs';
import {makeExampleSolidCatalog} from './equipment-solid-profile.mjs';
import {createFeedMotion,diagnoseFeedSamples} from './equipment-motion.mjs';
import {portKey} from './identifiers.mjs';

const read=p=>JSON.parse(readFileSync(new URL(p,import.meta.url),'utf8'));
const base=read('./component_catalog.json'); base.definitions.push(...read('./equipment-example-catalog.json').definitions);
const catalog=makeExampleSolidCatalog(base,read('./equipment-solid-profile.json'));
const ids=new Set(read('./material_catalog.json').materials.map(m=>m.id));
const close=(a,b)=>assert.ok(a.every((v,i)=>Math.abs(v-b[i])<1e-7),`${a} != ${b}`);
for (const name of ['equipment_a_draft','equipment_b_draft']) {
  const fixture=read(`./fixtures/${name}.json`), model=prepareEquipment(catalog,fixture,ids);
  const motion=createFeedMotion(model,{componentId:'actuator',jointId:'slide'});
  assert.deepEqual(motion.range,[0,100]);
  const initial=motion.poseAt(0), advanced=motion.poseAt(10), direction=fixture.draft_notes.feed_direction_world;
  for (const [id,body,moves] of [['frame','body',false],['carriage','body',true],['motor','housing',true],['motor','rotor',true],['bearing','housing',true],['bearing','inner',true],['drill','body',name==='equipment_a_draft'],['workpiece','body',name==='equipment_b_draft']]) {
    const c=model.components.get(id), before=initial(c,body), after=advanced(c,body);
    close(after.position,before.position.map((x,i)=>x+(moves?10*direction[i]:0)));
    assert.deepEqual(after.orientation,before.orientation);
  }
  for (const [id,type,moves] of [['drill','drill',name==='equipment_a_draft'],['workpiece','workpiece',name==='equipment_b_draft']]) {
    const c=model.components.get(id), def=model.defs.get(c.definition_id), feature=def.features.find(f=>f.type===type);
    const shape=def.geometry.find(g=>g.id===feature.contact_geometry_id).shape;
    const local=type==='drill'?shape.position_mm:shape.center_mm;
    const point=pose=>pose.orientation.map((row,i)=>pose.position[i]+row.reduce((s,x,j)=>s+x*local[j],0));
    close(point(advanced(c,feature.body_id)),point(initial(c,feature.body_id)).map((x,i)=>x+(moves?10*direction[i]:0)));
  }
  assert.throws(()=>motion.poseAt(-1),/範囲外/); assert.throws(()=>motion.poseAt(101),/範囲外/);
  const result=diagnoseFeedSamples(model,fixture,motion,[0,10,20]);
  assert.equal(result.status,'overlap');
  assert.equal(diagnoseFeedSamples(model,fixture,motion,[0]).status,'unknown');
  for (const sample of result.samples) assert.equal(sample.diagnostic.connection.status,'valid');
  assert.equal(result.samples[0].diagnostic.status,'clear');
  for (const sample of result.samples.slice(1)) {
    const overlaps=sample.diagnostic.geometry.pairs.filter(p=>p.status==='overlap');
    assert.equal(overlaps.length,1);
    assert.deepEqual([overlaps[0].a.componentId,overlaps[0].b.componentId].sort(),['drill','workpiece']);
  }
  const belt=model.components.get('belt'), ends=model.defs.get(belt.definition_id).features.find(f=>f.type==='open_belt').end_port_ids;
  for (const end of ends) {
    const first=result.samples[0].diagnostic.connection.links.get(portKey('belt',end)).position;
    const last=result.samples[2].diagnostic.connection.links.get(portKey('belt',end)).position;
    close(last,first.map((x,i)=>x+20*direction[i]));
  }
  // 標本間の障害物は標本判定だけでは見つからない可能性がある。
  assert.deepEqual(result.reasons,['between_samples_unverified']);
  const rotate=[[0,0,1],[0,1,0],[-1,0,0]], mat=(m,v)=>m.map(row=>row.reduce((s,x,i)=>s+x*v[i],0));
  const multiply=(a,b)=>a.map(row=>b[0].map((_,i)=>row.reduce((s,x,j)=>s+x*b[j][i],0)));
  const transformed=structuredClone(fixture);
  for (const c of transformed.components) { c.position_mm=mat(rotate,c.position_mm).map((x,i)=>x+[30,40,50][i]); c.orientation=multiply(rotate,c.orientation); }
  const moved=prepareEquipment(catalog,transformed,ids), movedMotion=createFeedMotion(moved,{componentId:'actuator',jointId:'slide'});
  for (const [id,body] of [['motor','rotor'],['drill','body'],['workpiece','body']]) {
    const pose=advanced(model.components.get(id),body), actual=movedMotion.poseAt(10)(moved.components.get(id),body);
    close(actual.position,mat(rotate,pose.position).map((x,i)=>x+[30,40,50][i]));
  }
  const missing=structuredClone(base); delete missing.definitions.find(d=>d.id==='EX-ACT-01').ports.find(p=>p.id==='base_mount').orientation_on_body;
  assert.throws(()=>createFeedMotion(prepareEquipment(missing,fixture,ids),{componentId:'actuator',jointId:'slide'}),/送り拘束/);
  console.log(`PASS ${name}: 並列送りの追従、ベルト端点、姿勢標本（${result.samples.map(s=>s.diagnostic.status).join(', ')}）`);
}
