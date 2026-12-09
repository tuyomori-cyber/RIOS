import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {prepareEquipment} from './equipment-model.mjs';
import {assessMvpEquipmentSupport} from './equipment-support.mjs';
import {createEquipmentLiveTrial} from './equipment-live-trial.mjs';
import {makeExampleSolidCatalog} from './equipment-solid-profile.mjs';
const read=p=>JSON.parse(readFileSync(new URL(p,import.meta.url),'utf8'));
const base=read('./component_catalog.json');base.definitions.push(...read('./equipment-example-catalog.json').definitions);
const catalog=makeExampleSolidCatalog(base,read('./equipment-solid-profile.json'));
const materialCatalog=read('./material_catalog.json'),toolMaterialCatalog=read('./tool-materials.json'),ids=new Set(materialCatalog.materials.map(m=>m.id));
for(const id of ['a','b']){
  const fixture=read(`./fixtures/equipment_${id}_draft.json`),fixed=id==='a'?'workpiece':'tool',moving=id==='a'?'tool':'workpiece';
  const evaluate=(f=fixture,c=catalog,force=500,torque=4)=>assessMvpEquipmentSupport({model:prepareEquipment(c,f,ids),fixture:f,requiredForceN:force,requiredTorqueNm:torque});
  const create=(f=fixture,c=catalog)=>createEquipmentLiveTrial({model:prepareEquipment(c,f,ids),fixture:f,materialCatalog,toolMaterialCatalog,supportPolicy:'mvp'});
  const result=evaluate();assert.equal(result.status,'ok');
  for(const kind of ['force','torque'])for(const side of ['tool','workpiece'])assert.equal(result.loads[kind][side].status,'ok');
  const rotate=[[0,0,1],[0,1,0],[-1,0,0]],mat=(m,v)=>m.map(row=>row.reduce((sum,x,i)=>sum+x*v[i],0)),mul=(a,b)=>a.map(row=>b[0].map((_,i)=>row.reduce((sum,x,j)=>sum+x*b[j][i],0)));
  const moved=structuredClone(fixture);for(const c of moved.components){c.position_mm=mat(rotate,c.position_mm).map((x,i)=>x+[30,40,50][i]);c.orientation=mul(rotate,c.orientation);}assert.equal(evaluate(moved).status,'ok');
  const broken=structuredClone(fixture);broken.connections=broken.connections.filter(c=>c.id!==(id==='a'?'workpiece_grip':'tool_grip'));
  assert.equal(evaluate(broken).loads.force[fixed].status,'unavailable');
  const weak=structuredClone(fixture);weak.connections.find(c=>c.id==='holder_mount').load_capacity.axial_force_n=100;
  assert.equal(evaluate(weak).loads.force[fixed].status,'unavailable');
  const incomplete=structuredClone(catalog);delete incomplete.definitions.find(d=>d.id==='EX-BELT-01').features[0].mvp_axial_torque_nm;
  assert.equal(evaluate(fixture,incomplete).loads.torque[moving].status,'unknown');
  const torqueWeak=structuredClone(catalog);torqueWeak.definitions.find(d=>d.id==='EX-BELT-01').features[0].mvp_axial_torque_nm=3;
  assert.equal(evaluate(fixture,torqueWeak).loads.torque[moving].status,'unavailable');
  const trial=create();trial.start();for(let n=0;n<1000&&trial.snapshot().state==='RUNNING';n++)trial.tick();
  assert.equal(trial.snapshot().state,'COMPLETED');assert.equal(trial.snapshot().depthMm,20);assert.equal(trial.snapshot().mvpSupport.status,'ok');
  const missing=create(fixture,incomplete);missing.start();missing.tick();assert.equal(missing.snapshot().reason,'MVP_SUPPORT_UNVERIFIED');assert.equal(missing.snapshot().depthMm,0);
  assert.ok(missing.snapshot().unverified.includes('mvp_support_unverified'));assert.ok(!missing.snapshot().unverified.includes('physical_power_wiring'));
  missing.reset();assert.equal(missing.snapshot().mvpSupport,null);
  for(const [f,c] of [[broken,catalog],[weak,catalog]]){const bad=create(f,c);bad.start();bad.tick();assert.equal(bad.snapshot().reason,'MVP_SUPPORT_UNAVAILABLE');assert.equal(bad.snapshot().depthMm,0);}
  console.log(`PASS MVP設備${id.toUpperCase()}: 加工完了・欠落・接続解除・定格不足・停止`);
}
