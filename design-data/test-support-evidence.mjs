import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {prepareEquipment} from './equipment-model.mjs';
import {makeExampleSolidCatalog} from './equipment-solid-profile.mjs';
import {assessHolderFaceEvidence,assessIdealFeedAxialSharing} from './support-evidence.mjs';
const read=p=>JSON.parse(readFileSync(new URL(p,import.meta.url),'utf8'));
const base=read('./component_catalog.json');base.definitions.push(...read('./equipment-example-catalog.json').definitions);
const exact=makeExampleSolidCatalog(base,read('./equipment-solid-profile.json'));
const ids=new Set(read('./material_catalog.json').materials.map(m=>m.id));
for(const id of ['a','b']){
 const f=read(`./fixtures/equipment_${id}_draft.json`),model=prepareEquipment(exact,f,ids);
 const face=(m=model,fixture=f,force=500,torque=4)=>assessHolderFaceEvidence({model:m,fixture,requiredForceN:force,requiredTorqueNm:torque});
 const result=face();assert.equal(result.status,'candidate');assert.deepEqual(result.faceMm,[20,10]);
 assert.ok(Math.abs(result.bendingMomentNm-17.5)<1e-8);assert.ok(Math.abs(result.bendingLimitNm-100/3)<1e-8);
 assert.ok(Math.abs(result.utilization-(0.25+0.525+4/30))<1e-8);assert.equal(result.withinIdealLimit,true);
 assert.equal(face(model,f,1000,0).withinIdealLimit,false);
 const boundary=1/(1/2000+0.035/(100/3));assert.equal(face(model,f,boundary,0).withinIdealLimit,true);assert.equal(face(model,f,boundary+0.01,0).withinIdealLimit,false);
 assert.equal(face(prepareEquipment(base,f,ids),f).reason,'face_geometry_unverified');
 const noRef=structuredClone(f);noRef.draft_notes.holder_mount_design.holder_geometry_id='missing';assert.equal(face(prepareEquipment(exact,noRef,ids),noRef).reason,'face_geometry_unverified');
 const wrong=structuredClone(f);wrong.draft_notes.holder_mount_design.face_mm=[19,10];assert.equal(face(prepareEquipment(exact,wrong,ids),wrong).reason,'face_dimensions_or_alignment_unverified');
 const axis=structuredClone(f);axis.connections.find(c=>c.id==='holder_mount').load_capacity.axis_on_a=[1,0,0];assert.equal(face(prepareEquipment(exact,axis,ids),axis).reason,'face_rating_unverified');
 const misplaced=structuredClone(exact);misplaced.definitions.find(d=>d.id==='EX-CLP-01').geometry.find(g=>g.id==='mount_pad').shape.center_mm[1]-=1;
 assert.equal(face(prepareEquipment(misplaced,f,ids),f).reason,'face_geometry_unverified');
 const turn=[[0,0,1],[0,1,0],[-1,0,0]],mat=(m,v)=>m.map(row=>dot(row,v)),dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0),mul=(a,b)=>a.map(row=>b[0].map((_,i)=>row.reduce((s,x,j)=>s+x*b[j][i],0)));
 const moved=structuredClone(f);for(const c of moved.components){c.position_mm=mat(turn,c.position_mm).map((x,i)=>x+[31,42,53][i]);c.orientation=mul(turn,c.orientation);}
 assert.ok(Math.abs(face(prepareEquipment(exact,moved,ids),moved).utilization-result.utilization)<1e-8);
 const sharing=assessIdealFeedAxialSharing({model,fixture:f,forceN:500});assert.equal(sharing.status,'candidate');assert.equal(sharing.guideAxialForceN,0);assert.equal(sharing.actuatorForceN,500);assert.equal(sharing.withinActuatorLimit,true);
 assert.equal(assessIdealFeedAxialSharing({model,fixture:f,forceN:2001}).withinActuatorLimit,false);
 const noGuide=structuredClone(exact);noGuide.definitions.find(d=>d.id==='EX-GUIDE-01').features=[];
 assert.equal(assessIdealFeedAxialSharing({model:prepareEquipment(noGuide,f,ids),fixture:f,forceN:500}).status,'unknown');
 console.log(`PASS ${id.toUpperCase()}: 理想面の接触・複合荷重、送り軸方向の仮分担と異常系`);
}
