import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {prepareEquipment} from './equipment-model.mjs';
import {assessMvpEquipmentSupport} from './equipment-support.mjs';
import {createEquipmentLiveTrial} from './equipment-live-trial.mjs';
const read=p=>JSON.parse(readFileSync(new URL(p,import.meta.url),'utf8'));
const catalog=read('./component_catalog.json');catalog.definitions.push(...read('./equipment-example-catalog.json').definitions);
const materialCatalog=read('./material_catalog.json'),toolMaterialCatalog=read('./tool-materials.json'),ids=new Set(materialCatalog.materials.map(m=>m.id));
for(const id of ['a','b']){
  const fixture=read(`./fixtures/equipment_${id}_draft.json`),model=prepareEquipment(catalog,fixture,ids),fixed=id==='a'?'workpiece':'tool';
  const evaluate=(f=fixture,c=catalog,force=500)=>assessMvpEquipmentSupport({model:prepareEquipment(c,f,ids),fixture:f,requiredForceN:force,requiredTorqueNm:4});
  const result=evaluate();assert.equal(result.status,'unknown');assert.equal(result.loads.force[fixed].status,'ok');assert.equal(result.loads.torque[fixed].status,'ok');
  const broken=structuredClone(fixture);broken.connections=broken.connections.filter(c=>c.id!==(id==='a'?'workpiece_grip':'tool_grip'));
  assert.equal(evaluate(broken).loads.force[fixed].status,'unavailable');
  const weak=structuredClone(fixture);weak.connections.find(c=>c.id==='holder_mount').load_capacity.axial_force_n=100;
  assert.equal(evaluate(weak).loads.force[fixed].status,'unavailable');
  const trial=createEquipmentLiveTrial({model,fixture,materialCatalog,toolMaterialCatalog,supportPolicy:'mvp'});
  trial.start();trial.tick();assert.equal(trial.snapshot().reason,'MVP_SUPPORT_UNVERIFIED');assert.equal(trial.snapshot().depthMm,0);assert.equal(trial.snapshot().mvpSupport.status,'unknown');
  assert.ok(trial.snapshot().unverified.includes('mvp_support_unverified'));assert.ok(!trial.snapshot().unverified.includes('physical_power_wiring'));
  trial.reset();assert.equal(trial.snapshot().mvpSupport,null);
  const bad=createEquipmentLiveTrial({model:prepareEquipment(catalog,broken,ids),fixture:broken,materialCatalog,toolMaterialCatalog,supportPolicy:'mvp'});
  bad.start();bad.tick();assert.equal(bad.snapshot().reason,'MVP_SUPPORT_UNAVAILABLE');assert.equal(bad.snapshot().depthMm,0);
  console.log(`PASS MVP設備${id.toUpperCase()}: 固定側・不明・接続解除・定格不足・停止`);
}
