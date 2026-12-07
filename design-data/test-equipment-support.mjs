import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {prepareEquipment} from './equipment-model.mjs';
import {assessEquipmentCuttingSupport,assessEquipmentSupportSamples,assessFixedSupportInterval,assessFixedSupportForceMoments,supportCapacityInterlock} from './equipment-support.mjs';
import {createFeedMotion} from './equipment-motion.mjs';
import {createEquipmentLiveTrial} from './equipment-live-trial.mjs';
import {assessIdealBeltCapacity} from './belt-capacity.mjs';
const read=p=>JSON.parse(readFileSync(new URL(p,import.meta.url),'utf8'));
const catalog=read('./component_catalog.json');catalog.definitions.push(...read('./equipment-example-catalog.json').definitions);
const materialCatalog=read('./material_catalog.json'),toolMaterialCatalog=read('./tool-materials.json'),ids=new Set(materialCatalog.materials.map(x=>x.id));
const assess=(fixture,c=catalog,force=500,torque=4)=>assessEquipmentCuttingSupport({model:prepareEquipment(c,fixture,ids),fixture,requiredForceN:force,requiredTorqueNm:torque});
for(const id of ['a','b']){
 const fixture=read(`./fixtures/equipment_${id}_draft.json`),result=assess(fixture),fixed=id==='a'?'workpiece':'tool',moving=id==='a'?'tool':'workpiece';
 assert.equal(result.status,'unknown');assert.equal(result.loads.force[fixed].status,'unknown');assert.equal(result.loads.force[moving].status,'ambiguous');assert.equal(result.loads.torque[fixed].status,'unknown');assert.equal(result.loads.torque[moving].status,'ambiguous');
 assert.deepEqual(result.loads.force.tool.vector.map(x=>x===0?0:x),result.loads.force.workpiece.vector.map(x=>x===0?0:-x));
 assert.deepEqual(result.loads.torque.tool.vector.map(x=>x===0?0:x),result.loads.torque.workpiece.vector.map(x=>x===0?0:-x));
 assert.equal(assess(fixture,catalog,2000,30).loads.force[fixed].status,'unknown');
 assert.equal(assess(fixture,catalog,2001,30).loads.force[fixed].status,'over_capacity');
 assert.equal(assess(fixture,catalog,500,30).loads.torque[fixed].status,'unknown');
 assert.equal(assess(fixture,catalog,500,31).loads.torque[fixed].status,'over_capacity');
 const weak=structuredClone(catalog);weak.definitions.find(d=>d.id==='EX-CLP-01').features.find(x=>x.type==='grip_capacity').max_axial_force_n=100;
 const unrated=structuredClone(fixture);delete unrated.connections.find(x=>x.id==='holder_mount').load_capacity;
 const candidate=assess(unrated,weak).loads.force[fixed];assert.equal(candidate.status,'unknown');assert.ok(candidate.capacityExceededCandidates.some(x=>x.capacity===100));
 assert.equal(assess(fixture,weak).loads.force[fixed].status,'over_capacity');
 const rated=structuredClone(fixture);rated.connections.find(x=>x.id==='holder_mount').load_capacity={axis_on_a:[0,0,1],axial_force_n:1000};const exceeded=assess(rated,weak).loads.force[fixed];assert.equal(exceeded.status,'over_capacity');assert.ok(exceeded.exceeded.some(x=>x.includes('grip')));
 const broken=structuredClone(fixture);broken.connections=broken.connections.filter(x=>x.id!==(id==='a'?'workpiece_grip':'tool_grip'));
 assert.equal(assess(broken).loads.force[fixed].status,'no_path');
 const noGround=structuredClone(catalog);noGround.definitions.find(d=>d.id==='EX-FRAME-01').features=[];assert.equal(assess(fixture,noGround).loads.force[fixed].reason,'ground_not_defined');
 const none=assess(fixture,catalog,0,0);assert.equal(none.loads.force.tool.status,'no_load');assert.equal(none.loads.torque.workpiece.status,'no_load');
 assert.throws(()=>assess(fixture,catalog,-1,0),/要求切削荷重/);assert.throws(()=>assess(fixture,catalog,0,Infinity),/要求切削荷重/);
 const rotate=[[0,0,1],[0,1,0],[-1,0,0]],mat=(m,v)=>m.map(row=>row.reduce((sum,x,i)=>sum+x*v[i],0)),mul=(a,b)=>a.map(row=>b[0].map((_,i)=>row.reduce((sum,x,j)=>sum+x*b[j][i],0)));
 const moved=structuredClone(fixture);for(const c of moved.components){c.position_mm=mat(rotate,c.position_mm).map((v,i)=>v+[30,40,50][i]);c.orientation=mul(rotate,c.orientation);}
 const transformed=assess(moved);for(const kind of ['force','torque'])for(const side of ['tool','workpiece']){assert.equal(transformed.loads[kind][side].status,result.loads[kind][side].status);assert.deepEqual(transformed.loads[kind][side].vector.map(x=>x===0?0:x),mat(rotate,result.loads[kind][side].vector).map(x=>x===0?0:x));}
 const model=prepareEquipment(catalog,fixture,ids),trial=createEquipmentLiveTrial({model,fixture,materialCatalog,toolMaterialCatalog});trial.step();const snap=trial.snapshot();assert.equal(snap.support.status,'unknown');assert.equal(snap.support.loads.force[fixed].demand,snap.requiredForceN);assert.equal(snap.support.loads.torque[moving].demand,snap.requiredTorqueNm);trial.reset();assert.equal(trial.snapshot().support,null);
 const beltAt=torque=>assessIdealBeltCapacity({model,fixture,requiredTorqueNm:torque});assert.equal(beltAt(50).status,'within_limit');assert.equal(beltAt(50).requiredN,1000);assert.equal(beltAt(51).status,'over_limit');assert.equal(snap.beltCapacity.status,'within_limit');assert.equal(trial.snapshot().beltCapacity,null);
 const beltBroken=structuredClone(fixture);beltBroken.connections=beltBroken.connections.filter(x=>x.id!=='belt_b');assert.equal(assessIdealBeltCapacity({model:prepareEquipment(catalog,beltBroken,ids),fixture:beltBroken,requiredTorqueNm:1}).status,'unknown');
 const motion=createFeedMotion(model,{componentId:'actuator',jointId:'slide'});
 const samples=assessEquipmentSupportSamples({model,fixture,motion,samples:[0,10,20].map(position=>({position,depthMm:position})),requiredForceN:500,requiredTorqueNm:4});
 assert.equal(samples.status,'unknown');assert.ok(samples.reasons.includes('between_samples_unverified'));
 for(const sample of samples.samples){assert.equal(sample.support.loads.force[fixed].status,'unknown');assert.equal(sample.support.loads.force[moving].status,'ambiguous');assert.equal(sample.support.depthMm,sample.position);}
 assert.throws(()=>assessEquipmentSupportSamples({model,fixture,motion,samples:[{position:10,depthMm:5}],requiredForceN:500,requiredTorqueNm:4}),/加工面の範囲外/);
 assert.throws(()=>assessEquipmentSupportSamples({model,fixture,motion,samples:[],requiredForceN:500,requiredTorqueNm:4}),/標本/);
 const interval=(m,f,kind,side,demand=kind==='force'?500:4)=>assessFixedSupportInterval({model:m,fixture:f,startPosition:0,endPosition:20,startDepth:0,endDepth:20,kind,side,demand});
 for(const kind of ['force','torque']){
   const proof=interval(model,fixture,kind,fixed);assert.equal(proof.status,'path_invariant');assert.equal(proof.pathStatus,'unknown');assert.ok(proof.reasons.includes('other_contact_paths_unverified'));
   assert.equal(interval(model,fixture,kind,moving).status,'unknown');
   assert.equal(interval(prepareEquipment(catalog,moved,ids),moved,kind,fixed).status,'path_invariant');
   assert.equal(interval(prepareEquipment(catalog,broken,ids),broken,kind,fixed).reason,'single_path_not_available');
 }
 const moment=(m=model,f=fixture,side=fixed,demand=500)=>assessFixedSupportForceMoments({model:m,fixture:f,startPosition:0,endPosition:20,startDepth:0,endDepth:20,side,demand});
 const offset=moment();assert.equal(offset.status,'unknown');
 const mount=offset.connections.find(x=>x.id==='holder_mount');assert.equal(mount.status,'candidate');
 for(const sample of mount.moments){assert.ok(Math.abs(sample.perpendicularOffsetMm-35)<1e-8);assert.ok(Math.abs(sample.magnitudeNm-17.5)<1e-8);}
 const grip=offset.connections.find(x=>x.id===(id==='a'?'workpiece_grip':'tool_grip'));assert.ok(grip.moments.every(s=>s.magnitudeNm<1e-8));
 assert.ok(Math.abs(moment(model,fixture,fixed,1000).connections.find(x=>x.id==='holder_mount').moments[0].magnitudeNm-35)<1e-8);
 assert.ok(Math.abs(moment(prepareEquipment(catalog,moved,ids),moved).connections.find(x=>x.id==='holder_mount').moments[0].magnitudeNm-17.5)<1e-8);
 assert.equal(moment(model,fixture,moving).status,'unknown');assert.equal(moment(prepareEquipment(catalog,broken,ids),broken).reason,'single_path_not_available');
 assert.equal(interval(model,fixture,'force',fixed,2001).pathStatus,'over_capacity');
 assert.throws(()=>assessFixedSupportInterval({model,fixture,startPosition:0,endPosition:20,startDepth:0,endDepth:10,kind:'force',side:fixed,demand:500}),/加工面の範囲外/);
 const progressing=createEquipmentLiveTrial({model,fixture,materialCatalog,toolMaterialCatalog});progressing.step();const before=progressing.snapshot().depthMm;assert.ok(before>0);progressing.step();assert.ok(Math.abs(progressing.snapshot().support.depthMm-before)<1e-8);assert.equal(progressing.snapshot().support.basis,'sampled_pose_requested_load');
 const weakTrial=createEquipmentLiveTrial({model:prepareEquipment(weak,unrated,ids),fixture:unrated,materialCatalog,toolMaterialCatalog});weakTrial.step();assert.equal(weakTrial.snapshot().state,'PAUSED');assert.ok(weakTrial.snapshot().support.loads.force[fixed].capacityExceededCandidates.length);
 const makeTrial=(f,c=catalog)=>createEquipmentLiveTrial({model:prepareEquipment(c,f,ids),fixture:f,materialCatalog,toolMaterialCatalog});
 const unasserted=makeTrial(rated,weak);unasserted.step();assert.equal(unasserted.snapshot().state,'PAUSED');assert.equal(unasserted.snapshot().support.loads.force[fixed].status,'over_capacity');assert.equal(unasserted.snapshot().supportInterlock.status,'no_confirmed_fault');
 const asserted=structuredClone(rated);asserted.machining.support_path_assertions=[{kind:'force',side:fixed,scope:'complete_for_trial'}];
 const fault=makeTrial(asserted,weak);fault.start();fault.tick();assert.equal(fault.snapshot().state,'FAULT');assert.equal(fault.snapshot().reason,'SUPPORT_CAPACITY_EXCEEDED');assert.equal(fault.snapshot().depthMm,0);assert.equal(fault.snapshot().timeS,0);assert.equal(fault.snapshot().energyJ,0);assert.equal(fault.snapshot().supportInterlock.exceeded[0].side,fixed);assert.throws(()=>fault.start());fault.resetFault();fault.start();fault.tick();assert.equal(fault.snapshot().reason,'SUPPORT_CAPACITY_EXCEEDED');fault.reset();assert.equal(fault.snapshot().supportInterlock,null);
 const capacityRepaired=makeTrial(asserted);capacityRepaired.step();assert.equal(capacityRepaired.snapshot().state,'PAUSED');assert.ok(capacityRepaired.snapshot().depthMm>0);
 const ambiguous=structuredClone(fixture);ambiguous.machining.support_path_assertions=[{kind:'force',side:moving,scope:'complete_for_trial'}];const ambiguousTrial=makeTrial(ambiguous);ambiguousTrial.step();assert.equal(ambiguousTrial.snapshot().state,'PAUSED');assert.equal(ambiguousTrial.snapshot().supportInterlock.status,'no_confirmed_fault');
 const unassertedPath=makeTrial(broken);unassertedPath.step();assert.equal(unassertedPath.snapshot().state,'PAUSED');assert.equal(unassertedPath.snapshot().support.loads.force[fixed].status,'no_path');
 const missingPath=structuredClone(broken);missingPath.machining.support_path_assertions=[{kind:'force',side:fixed,scope:'complete_for_trial'}];const unsupported=makeTrial(missingPath);unsupported.start();unsupported.tick();assert.equal(unsupported.snapshot().state,'FAULT');assert.equal(unsupported.snapshot().reason,'SUPPORT_PATH_UNAVAILABLE');assert.equal(unsupported.snapshot().depthMm,0);assert.equal(unsupported.snapshot().supportInterlock.unavailable[0].side,fixed);unsupported.resetFault();unsupported.start();unsupported.tick();assert.equal(unsupported.snapshot().reason,'SUPPORT_PATH_UNAVAILABLE');
 const pathRepaired=structuredClone(fixture);pathRepaired.machining.support_path_assertions=[{kind:'force',side:fixed,scope:'complete_for_trial'}];const restored=makeTrial(pathRepaired);restored.step();assert.equal(restored.snapshot().state,'PAUSED');assert.ok(restored.snapshot().depthMm>0);
 const missingGround=assess(fixture,noGround);assert.equal(supportCapacityInterlock({fixture:missingPath,support:missingGround}).status,'no_confirmed_fault');
 const boundary=structuredClone(fixture);boundary.connections.find(x=>x.id==='holder_mount').load_capacity={axis_on_a:[0,0,1],axial_force_n:500};boundary.machining.support_path_assertions=[{kind:'force',side:fixed,scope:'complete_for_trial'}];const allowed=makeTrial(boundary);allowed.step();assert.equal(allowed.snapshot().state,'PAUSED');
 boundary.connections.find(x=>x.id==='holder_mount').load_capacity.axial_force_n=499;const blocked=makeTrial(boundary);blocked.start();blocked.tick();assert.equal(blocked.snapshot().reason,'SUPPORT_CAPACITY_EXCEEDED');
 const torqueFixture=structuredClone(fixture);torqueFixture.connections.find(x=>x.id==='holder_mount').load_capacity={axis_on_a:[0,0,1],axial_torque_nm:2};torqueFixture.machining.support_path_assertions=[{kind:'torque',side:fixed,scope:'complete_for_trial'}];const torqueStop=makeTrial(torqueFixture);torqueStop.start();torqueStop.tick();assert.equal(torqueStop.snapshot().reason,'SUPPORT_CAPACITY_EXCEEDED');assert.equal(torqueStop.snapshot().supportInterlock.exceeded[0].kind,'torque');
 const lowPower=structuredClone(asserted);lowPower.electrical.sources[0].max_current_a=1;const powerFirst=makeTrial(lowPower,weak);powerFirst.start();powerFirst.tick();assert.equal(powerFirst.snapshot().reason,'POWER_CAPACITY_EXCEEDED');
 const weakDrive=structuredClone(weak);weakDrive.definitions.find(d=>d.id==='EX-ACT-01').features.find(x=>x.id==='drive').max_force_n=100;const feedFirst=makeTrial(asserted,weakDrive);feedFirst.start();feedFirst.tick();assert.equal(feedFirst.snapshot().reason,'FEED_FORCE_INSUFFICIENT');
 const invalid=structuredClone(asserted);invalid.machining.support_path_assertions.push({...invalid.machining.support_path_assertions[0]});assert.throws(()=>makeTrial(invalid,weak),/重複/);
 assert.throws(()=>supportCapacityInterlock({fixture:{machining:{support_path_assertions:[{kind:'force',side:'tool',scope:'guessed'}]}},support:result}),/完備宣言不正/);
 console.log(`PASS ${id.toUpperCase()}: 両側の支持経路、容量超過候補、切断、試運転入力`);
}
