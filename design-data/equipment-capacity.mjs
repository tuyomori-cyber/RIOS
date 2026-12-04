import {analyzeElectrical} from './electrical-network.mjs';
import {evaluateMachiningCapacity} from './machining-capacity.mjs';
import {analyzeBeltDrive} from './drive-network.mjs';
import {resolveCuttingContact} from './cutting-contact.mjs';
import {rigidGroups} from './rigid-groups.mjs';
import {bodyKey} from './identifiers.mjs';

// 設備の関連参照を確認し、数値モデルへ導出する。実行前診断・試運転ではない。
export function evaluateEquipmentCapacity({model,fixture,materialCatalog,toolMaterialCatalog,parameters}) {
  const refs=fixture.machining, electrical=fixture.electrical;
  const unknown=reason=>({status:'unknown',reasons:[reason],prediction:null});
  if(!refs || !electrical || !Array.isArray(electrical.sources) || !Array.isArray(electrical.links)) return unknown('equipment_inputs_missing');
  const feature=(componentId,featureId,type)=>{
    const c=model.components.get(componentId), def=c&&model.defs.get(c.definition_id), f=def?.features.find(f=>f.id===featureId&&f.type===type);
    return f?{c,def,f}:null;
  };
  const motor=feature(refs.motor_component,refs.motor_feature,'rotary_drive'), actuator=feature(refs.actuator_component,refs.actuator_feature,'linear_drive');
  const drill=feature(refs.tool_component,refs.tool_feature,'drill'), work=feature(refs.workpiece_component,refs.workpiece_feature,'workpiece');
  if(!motor||!actuator||!drill||!work) return unknown('feature_reference_invalid');
  const material=materialCatalog.materials.find(m=>m.id===work.f.material_id), tool=toolMaterialCatalog.materials.find(m=>m.id===refs.tool_material_id);
  const factor=tool?.workpiece_factors.find(x=>x.material_id===work.f.material_id)?.factor;
  if(!material || !tool || !Number.isFinite(factor)||factor<=0 || !drill.f.compatible_material_ids.includes(work.f.material_id)) return unknown('material_pair_unverified');
  try { resolveCuttingContact({...model,tool:{componentId:drill.c.id,featureId:drill.f.id},workpiece:{componentId:work.c.id,featureId:work.f.id}}); }
  catch { return unknown('initial_contact_invalid'); }
  const drive=analyzeBeltDrive(model,[{componentId:motor.c.id,featureId:motor.f.id,speed:1}]);
  if(drive.status!=='kinematic_only'||drive.networks.some(n=>n.status!=='ok')) return unknown('drive_unverified');
  const {find}=rigidGroups(model), toolNode=find(bodyKey(drill.c.id,drill.f.body_id)), workNode=find(bodyKey(work.c.id,work.f.body_id));
  const network=drive.networks.find(n=>Object.hasOwn(n.speeds??{},toolNode)||Object.hasOwn(n.speeds??{},workNode));
  if(!network || toolNode===workNode || (Object.hasOwn(network.speeds,toolNode)===Object.hasOwn(network.speeds,workNode))) return unknown('relative_rotation_unverified');
  const rotatingNode=Object.hasOwn(network.speeds,toolNode)?toolNode:workNode, ratio=Math.abs(network.speeds[rotatingNode]);
  if(!Number.isFinite(ratio)||ratio<=0) return unknown('drive_ratio_unverified');
  const devices=[motor,actuator].map(x=>({component_id:x.c.id,feature_id:x.f.id,voltage_v:x.f.electrical_voltage_v}));
  if(devices.some(d=>!Number.isFinite(d.voltage_v)||d.voltage_v<=0)) return unknown('electrical_device_unverified');
  const power=({motorPowerW,feedPowerW})=>{
    const demands=[{component_id:motor.c.id,feature_id:motor.f.id,power_w:motorPowerW},{component_id:actuator.c.id,feature_id:actuator.f.id,power_w:feedPowerW}];
    const result=analyzeElectrical({sources:electrical.sources,devices,links:electrical.links,demands});
    return {status:result.status};
  };
  const p={...parameters,torqueCoefficient:material.cutting_coefficients.k_t,forceCoefficient:material.cutting_coefficients.k_f,toolMaterialFactor:factor,motorNoLoadRpm:motor.f.no_load_speed_rpm,motorStallTorqueNm:motor.f.stall_torque_nm,speedRatio:ratio,maxFeedForceN:actuator.f.max_force_n,maxFeedSpeedMmS:actuator.f.max_speed_mm_s,motorEfficiency:motor.f.efficiency,actuatorEfficiency:actuator.f.efficiency};
  const prediction=evaluateMachiningCapacity(p,power);
  return {status:'unknown',reasons:['reaction_and_component_capacity_unverified','dynamic_motion_and_collision_unverified','tool_availability_unverified','electrical_source_geometry_unverified'],prediction,derived:{materialId:material.id,toolMaterialId:tool.id,rotatingComponent:rotatingNode===toolNode?drill.c.id:work.c.id,speedRatio:ratio,sourceIds:electrical.sources.map(x=>x.id)}};
}
