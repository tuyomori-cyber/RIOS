import {analyzeElectrical} from './electrical-network.mjs';
import {evaluateEquipmentCapacity} from './equipment-capacity.mjs';
import {createDrillingBenchmark} from './drilling-benchmark.mjs';

// 単一電源・理想ベルトの条件付き数値試行。未検証の支持・運動・干渉は成功としない。
export function runEquipmentTrial({model,fixture,materialCatalog,toolMaterialCatalog,feedMmRev,targetDepthMm,dt=0.1,maxTicks=100000}) {
  if(!Number.isFinite(dt)||dt<=0||!Number.isInteger(maxTicks)||maxTicks<=0||maxTicks>1000000) throw Error('試行時間条件不正');
  const p={targetRpm:1,feedMmRev,minDiameterMm:1,maxDiameterMm:1,diameterStepMm:1};
  const capacity=evaluateEquipmentCapacity({model,fixture,materialCatalog,toolMaterialCatalog,parameters:p});
  if(!capacity.prediction) return {status:'unknown',reasons:capacity.reasons,trial:null};
  const r=fixture.machining, find=(cid,fid)=>model.defs.get(model.components.get(cid).definition_id).features.find(x=>x.id===fid);
  const motor=find(r.motor_component,r.motor_feature), actuator=find(r.actuator_component,r.actuator_feature), drill=find(r.tool_component,r.tool_feature), work=find(r.workpiece_component,r.workpiece_feature);
  const links=fixture.electrical.links, motorLink=links.find(l=>l.component_id===r.motor_component&&l.feature_id===r.motor_feature), actuatorLink=links.find(l=>l.component_id===r.actuator_component&&l.feature_id===r.actuator_feature);
  if(!motorLink||!actuatorLink||motorLink.source_id!==actuatorLink.source_id) return {status:'unknown',reasons:['trial_requires_one_shared_power_source'],trial:null};
  const source=fixture.electrical.sources.find(s=>s.id===motorLink.source_id);
  const devices=[{component_id:r.motor_component,feature_id:r.motor_feature,voltage_v:motor.electrical_voltage_v},{component_id:r.actuator_component,feature_id:r.actuator_feature,voltage_v:actuator.electrical_voltage_v}];
  const demands=devices.map(d=>({component_id:d.component_id,feature_id:d.feature_id,power_w:0}));
  if(!source||analyzeElectrical({sources:fixture.electrical.sources,devices,links,demands}).status!=='ok') return {status:'unknown',reasons:['electrical_supply_unverified'],trial:null};
  const material=materialCatalog.materials.find(m=>m.id===work.material_id), tool=toolMaterialCatalog.materials.find(t=>t.id===r.tool_material_id), factor=tool.workpiece_factors.find(x=>x.material_id===material.id).factor;
  const benchmark=createDrillingBenchmark({diameterMm:drill.diameter_mm,feedMmRev,targetDepthMm,torqueCoefficient:material.cutting_coefficients.k_t*factor,forceCoefficient:material.cutting_coefficients.k_f*factor,driveDiameterMm:capacity.derived.speedRatio,drivenDiameterMm:1,stallTorqueNm:motor.stall_torque_nm,noLoadRpm:motor.no_load_speed_rpm,maxFeedForceN:actuator.max_force_n,maxFeedSpeedMmS:actuator.max_speed_mm_s,motorEfficiency:motor.efficiency,actuatorEfficiency:actuator.efficiency,powerCapacityW:source.voltage_v*source.max_current_a});
  benchmark.start(); let trial;
  for(let i=0;i<maxTicks;i++) { trial=benchmark.tick(dt); if(trial.state!=='RUNNING') break; }
  if(trial.state==='RUNNING') return {status:'unknown',reasons:[...capacity.reasons,'trial_tick_limit'],trial};
  return {status:'unknown',reasons:capacity.reasons,trial};
}
