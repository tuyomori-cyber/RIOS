import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {prepareEquipment} from './equipment-model.mjs';
import {makeExampleSolidCatalog} from './equipment-solid-profile.mjs';
import {createFeedMotion} from './equipment-motion.mjs';
import {resolveCuttingContact} from './cutting-contact.mjs';
import {findCuttingVolumes,diagnoseMachiningSweep} from './machining-sweep.mjs';
import {createEquipmentLiveTrial} from './equipment-live-trial.mjs';
const read=p=>JSON.parse(readFileSync(new URL(p,import.meta.url),'utf8'));
const base=read('./component_catalog.json');base.definitions.push(...read('./equipment-example-catalog.json').definitions);
const catalog=makeExampleSolidCatalog(base,read('./equipment-solid-profile.json')),materialCatalog=read('./material_catalog.json'),toolMaterialCatalog=read('./tool-materials.json'),ids=new Set(materialCatalog.materials.map(m=>m.id));
for(const id of ['a','b']){
  const fixture=read(`./fixtures/equipment_${id}_draft.json`),model=prepareEquipment(catalog,fixture,ids),motion=createFeedMotion(model,{componentId:'actuator',jointId:'slide'});
  const contact=resolveCuttingContact({...model,tool:{componentId:'drill',featureId:'cutting'},workpiece:{componentId:'workpiece',featureId:'workpiece'}}),cuttingVolumes=findCuttingVolumes(contact);
  assert.ok(cuttingVolumes);const inspect=(startPosition,endPosition,startDepth,endDepth,volumes=cuttingVolumes)=>diagnoseMachiningSweep({model,fixture,motion,startPosition,endPosition,cuttingVolumes:volumes,startDepth,endDepth});
  const regular=inspect(0,.1,0,.1);assert.notEqual(regular.status,'overlap');assert.ok(regular.cutting.length>0);
  const full=inspect(0,20,0,20);assert.equal(full.status,'clear');assert.ok(full.cutting.length>0);
  for(const [shift,expected] of [[-.01,true],[.01,false]]){
    const changed=structuredClone(catalog);changed.definitions.find(d=>d.id==='EX-GUIDE-01').geometry.find(g=>g.id==='slider_collision').shape.center_mm[1]+=shift;
    const modified=prepareEquipment(changed,fixture,ids),changedMotion=createFeedMotion(modified,{componentId:'actuator',jointId:'slide'});
    const result=diagnoseMachiningSweep({model:modified,fixture,motion:changedMotion,startPosition:0,endPosition:20,cuttingVolumes,startDepth:0,endDepth:20});
    assert.equal(result.collisions.some(p=>p.a.includes('base_collision')&&p.b.includes('slider_collision')&&p.a.includes('guide')&&p.b.includes('guide')),expected);
  }
  const unverified=inspect(0,.1,0,.1,null);assert.equal(unverified.status,'unknown');assert.ok(unverified.unknown.some(x=>x.reason==='cutting_volume_unverified'));
  const wide=structuredClone(catalog);wide.definitions.find(d=>d.id==='DRL-010').geometry.find(g=>g.id==='shank_collision').shape.outer_radius_mm=6;
  const wideModel=prepareEquipment(wide,fixture,ids),wideMotion=createFeedMotion(wideModel,{componentId:'actuator',jointId:'slide'}),wideContact=resolveCuttingContact({...wideModel,tool:{componentId:'drill',featureId:'cutting'},workpiece:{componentId:'workpiece',featureId:'workpiece'}});
  const wideResult=diagnoseMachiningSweep({model:wideModel,fixture,motion:wideMotion,startPosition:39.9,endPosition:40.1,cuttingVolumes:findCuttingVolumes(wideContact),startDepth:39.9,endDepth:40.1});
  assert.equal(wideResult.status,'overlap');assert.ok(wideResult.collisions.some(p=>p.a.includes('shank_collision')||p.b.includes('shank_collision')));
  const protruding=structuredClone(catalog),piece=protruding.definitions.find(d=>d.id==='WRK-01');
  piece.geometry.push({id:'front_extension',body_id:'body',purpose:['collision'],shape:{type:'cylinder',center_mm:[0,0,55],axis:[0,0,1],length_mm:10,inner_radius_mm:0,outer_radius_mm:5}});
  const frontModel=prepareEquipment(protruding,fixture,ids),front=createEquipmentLiveTrial({model:frontModel,fixture,materialCatalog,toolMaterialCatalog});front.start();assert.equal(front.tick().reason,'COLLISION_DETECTED');
  // Only samples at the endpoints would miss this small stationary obstacle.
  const obstacle=structuredClone(catalog),frame=obstacle.definitions.find(d=>d.id==='EX-FRAME-01'),carriage=obstacle.definitions.find(d=>d.id==='EX-CARRIAGE-01');
  const worldDirection=fixture.draft_notes.feed_direction_world,orientation=fixture.components.find(c=>c.id==='frame').orientation;
  const direction=orientation[0].map((_,i)=>orientation.reduce((sum,row,j)=>sum+row[i]*worldDirection[j],0));
  const box=(name,center)=>({id:name,body_id:'body',purpose:['collision'],shape:{type:'box',center_mm:center,size_mm:[.02,.02,.02]}});
  carriage.geometry.push(box('test_probe',[300,0,0]));frame.geometry.push(box('test_obstacle',[300+direction[0]*.05,direction[1]*.05,direction[2]*.05]));
  const obstructed=prepareEquipment(obstacle,fixture,ids),blocked=createEquipmentLiveTrial({model:obstructed,fixture,materialCatalog,toolMaterialCatalog});blocked.start();const result=blocked.tick();
  assert.equal(result.state,'FAULT');assert.equal(result.reason,'COLLISION_DETECTED');assert.equal(result.depthMm,0);assert.ok(result.collision.collisions.some(p=>p.a.includes('test_probe')||p.b.includes('test_probe')));
  blocked.resetFault();blocked.start();assert.equal(blocked.tick().reason,'COLLISION_DETECTED');
  // An overlapping swept bound away from start/mid/end is not a proof of clearance.
  frame.geometry.find(g=>g.id==='test_obstacle').shape.center_mm=[300+direction[0]*.025,direction[1]*.025,direction[2]*.025];
  const missModel=prepareEquipment(obstacle,fixture,ids),missMotion=createFeedMotion(missModel,{componentId:'actuator',jointId:'slide'});
  const uncertain=diagnoseMachiningSweep({model:missModel,fixture,motion:missMotion,startPosition:0,endPosition:.1,cuttingVolumes,startDepth:0,endDepth:.1});
  assert.equal(uncertain.status,'unknown');assert.ok(uncertain.unknown.some(p=>p.reason==='swept_bounds_overlap'&&(p.a.includes('test_probe')||p.b.includes('test_probe'))));
  console.log(`PASS ${id.toUpperCase()}: 限定切削領域、中点障害物、標本間の未確定`);
}
