import {evaluateEquipmentCapacity} from './equipment-capacity.mjs';
import {createFeedMotion} from './equipment-motion.mjs';
import {resolveCuttingContact} from './cutting-contact.mjs';
import {createElectricalController} from './electrical-network.mjs';
import {createDrillingBenchmark} from './drilling-benchmark.mjs';
import {findCuttingVolumes,diagnoseMachiningSweep} from './machining-sweep.mjs';
import {assessEquipmentCuttingSupport,assessMvpEquipmentSupport,supportCapacityInterlock,validateSupportPathAssertions} from './equipment-support.mjs';
import {assessIdealBeltCapacity} from './belt-capacity.mjs';

const EPS=1e-8;
const dot=(a,b)=>a.reduce((sum,x,i)=>sum+x*b[i],0);
const sub=(a,b)=>a.map((x,i)=>x-b[i]);
const UNVERIFIED=['material_removal_model_simplified','dynamic_collision_not_fully_verified','support_and_reaction_capacity','belt_pretension_slip_efficiency','rotation_phase','physical_power_wiring'];

// 設計を参照する間は不変とする。状態だけをこのインスタンスに保持する。
export function createEquipmentLiveTrial({model,fixture,materialCatalog,toolMaterialCatalog,feedMmRev=0.1,targetDepthMm=20,tickSeconds=0.1,supportPolicy='legacy'}) {
  if(!Number.isFinite(feedMmRev)||feedMmRev<=0||!Number.isFinite(targetDepthMm)||targetDepthMm<=0||!Number.isFinite(tickSeconds)||tickSeconds<=0||tickSeconds>1) throw Error('送り・目標深さ・tick条件不正');
  if(!['legacy','mvp'].includes(supportPolicy))throw Error('支持判定方式不正');
  validateSupportPathAssertions(fixture);
  const cap=evaluateEquipmentCapacity({model,fixture,materialCatalog,toolMaterialCatalog,parameters:{targetRpm:1,feedMmRev,minDiameterMm:1,maxDiameterMm:1,diameterStepMm:1}});
  if(!cap.prediction) throw Error(`試運転の初期条件を確認できません: ${cap.reasons.join(', ')}`);
  const r=fixture.machining, feature=(cid,fid)=>model.defs.get(model.components.get(cid).definition_id).features.find(f=>f.id===fid);
  const motor=feature(r.motor_component,r.motor_feature), actuator=feature(r.actuator_component,r.actuator_feature), drill=feature(r.tool_component,r.tool_feature), work=feature(r.workpiece_component,r.workpiece_feature);
  const actuatorComponent=model.components.get(r.actuator_component), joint=model.defs.get(actuatorComponent.definition_id).joints.find(j=>j.id===actuator.joint_id);
  if(!joint) throw Error('送りジョイントがありません');
  const motion=createFeedMotion(model,{componentId:r.actuator_component,jointId:joint.id}), initial=joint.initial_displacement??0;
  const contact=resolveCuttingContact({...model,tool:{componentId:r.tool_component,featureId:r.tool_feature},workpiece:{componentId:r.workpiece_component,featureId:r.workpiece_feature}});
  const cuttingVolumes=findCuttingVolumes(contact);
  const available=motion.range[1]-initial>EPS?motion.range[1]-initial:initial-motion.range[0];
  if(available<=EPS) throw Error('送りの可動範囲がありません');
  const probe=(motion.range[1]-initial>EPS?1:-1)*Math.min(1,available), pose=motion.poseAt(initial+probe);
  const toolDelta=sub(pose(contact.drill.c,drill.body_id).position,model.bodyPose(contact.drill.c,drill.body_id).position);
  const workDelta=sub(pose(contact.work.c,work.body_id).position,model.bodyPose(contact.work.c,work.body_id).position);
  const signedRate=dot(sub(toolDelta,workDelta),contact.direction)/probe;
  if(Math.abs(Math.abs(signedRate)-1)>EPS) throw Error('送り方向と切削方向が一致しません');
  const direction=Math.sign(signedRate), stroke=direction>0?motion.range[1]-initial:initial-motion.range[0];
  const limit=Math.min(targetDepthMm,stroke,work.thickness_mm);
  if(limit<=EPS) throw Error('切削方向に送り範囲がありません');
  const limitReason=targetDepthMm>limit+EPS?(stroke<=work.thickness_mm?'STROKE_LIMIT':'WORKPIECE_THICKNESS_LIMIT'):null;
  const material=materialCatalog.materials.find(m=>m.id===work.material_id), tool=toolMaterialCatalog.materials.find(t=>t.id===r.tool_material_id), factor=tool.workpiece_factors.find(x=>x.material_id===material.id).factor;
  const benchmark=createDrillingBenchmark({diameterMm:drill.diameter_mm,feedMmRev,targetDepthMm:limit,torqueCoefficient:material.cutting_coefficients.k_t*factor,forceCoefficient:material.cutting_coefficients.k_f*factor,driveDiameterMm:cap.derived.speedRatio,drivenDiameterMm:1,stallTorqueNm:motor.stall_torque_nm,noLoadRpm:motor.no_load_speed_rpm,maxFeedForceN:actuator.max_force_n,maxFeedSpeedMmS:actuator.max_speed_mm_s,motorEfficiency:motor.efficiency,actuatorEfficiency:actuator.efficiency,powerCapacityW:Number.MAX_VALUE});
  const electrical=fixture.electrical, devices=[{component_id:r.motor_component,feature_id:r.motor_feature,voltage_v:motor.electrical_voltage_v},{component_id:r.actuator_component,feature_id:r.actuator_feature,voltage_v:actuator.electrical_voltage_v}], controller=createElectricalController();
  let state='IDLE', reason=null, last=null, electricalResult=null, collisionResult=null, collisionUnverified=false, supportResult=null, supportInterlock=null, mvpSupport=null, beltCapacity=null;
  const zeroDemands=()=>devices.map(d=>({component_id:d.component_id,feature_id:d.feature_id,power_w:0}));
  const evaluate=demands=>controller.evaluate({sources:electrical.sources,devices,links:electrical.links,demands});
  function snapshot(){const b=benchmark.snapshot(), running=state==='RUNNING',unverified=supportPolicy==='legacy'?[...UNVERIFIED]:[...(!mvpSupport||mvpSupport.status==='unknown'?['mvp_support_unverified']:[]),...(collisionUnverified?['dynamic_collision_not_fully_verified']:[])];return {state,reason,depthMm:b.depthMm,targetDepthMm,timeS:b.timeS,energyJ:b.energyJ,positionMm:initial+direction*b.depthMm,rotatingComponent:cap.derived.rotatingComponent,supportPolicy,mvpSupport,unverified,electrical:electricalResult,collision:collisionResult,collisionUnverified,support:supportResult,supportInterlock,beltCapacity,cutting:cuttingVolumes?{diameterMm:cuttingVolumes.diameterMm,depthMm:b.depthMm,phase:b.depthMm===0?'initial_contact':state==='COMPLETED'?'target_reached':'cutting'}:null,requiredTorqueNm:last?.torque??null,requiredForceN:last?.force??null,requestedPowerW:last?.requestedPower??null,motorRpm:running?(last?.motorRpm??0):0,relativeRpm:running?(last?.toolRpm??0):0,feedMmS:running?(last?.speed??0):0,actualPowerW:running?(last?.requestedPower??0):0};}
  function start(){if(!['IDLE','PAUSED','STALLED'].includes(state)||benchmark.snapshot().state==='COMPLETED')throw Error('開始できない状態');electricalResult=evaluate(zeroDemands());if(electricalResult.status!=='ok'||electricalResult.networks.some(n=>!n.powered)){state='FAULT';reason=electricalResult.issues[0]?.reason??'POWER_LATCHED';return snapshot();}benchmark.start();state='RUNNING';reason=null;return snapshot();}
  function pause(){if(state!=='RUNNING')throw Error('一時停止できない状態');benchmark.pause();state='PAUSED';return snapshot();}
  function stop(){if(!['RUNNING','PAUSED','STALLED'].includes(state)||benchmark.snapshot().state==='COMPLETED')throw Error('停止できない状態');if(state==='RUNNING')benchmark.pause();state='IDLE';reason=null;return snapshot();}
  function tick(){if(state!=='RUNNING')throw Error('稼働中のみ進められます');last=benchmark.inspect();const depthMm=benchmark.snapshot().depthMm;supportResult=assessEquipmentCuttingSupport({model,fixture,bodyPose:motion.poseAt(initial+direction*depthMm),depthMm,requiredForceN:last.force,requiredTorqueNm:last.torque});supportInterlock=supportCapacityInterlock({fixture,support:supportResult});if(!beltCapacity)beltCapacity=assessIdealBeltCapacity({model,fixture,requiredTorqueNm:last.torque});electricalResult=evaluate([{...devices[0],power_w:last.motorPowerW},{...devices[1],power_w:last.feedPowerW}]);
    if(electricalResult.status!=='ok'||electricalResult.networks.some(n=>!n.powered)){benchmark.pause();state='FAULT';reason=electricalResult.issues[0]?.reason??(electricalResult.networks.some(n=>n.status==='overload')?'POWER_CAPACITY_EXCEEDED':'POWER_LATCHED');return snapshot();}
    if(last.motorTorque<motor.stall_torque_nm && last.force<=actuator.max_force_n && last.speed<=actuator.max_speed_mm_s){
      if(supportPolicy==='mvp'){
        mvpSupport=assessMvpEquipmentSupport({model,fixture,bodyPose:motion.poseAt(initial+direction*depthMm),depthMm,requiredForceN:last.force,requiredTorqueNm:last.torque});
        if(mvpSupport.status!=='ok'){benchmark.pause();state='FAULT';reason=mvpSupport.status==='unknown'?'MVP_SUPPORT_UNVERIFIED':'MVP_SUPPORT_UNAVAILABLE';return snapshot();}
      }else if(['over_capacity','no_path'].includes(supportInterlock.status)){benchmark.pause();state='FAULT';reason=supportInterlock.status==='no_path'?'SUPPORT_PATH_UNAVAILABLE':'SUPPORT_CAPACITY_EXCEEDED';return snapshot();}
      const current=benchmark.snapshot().depthMm,next=Math.min(limit,current+last.speed*tickSeconds);
      collisionResult=diagnoseMachiningSweep({model,fixture,motion,startPosition:initial+direction*current,endPosition:initial+direction*next,cuttingVolumes,startDepth:current,endDepth:next});
      if(collisionResult.status==='unknown')collisionUnverified=true;
      if(collisionResult.status==='overlap'){benchmark.pause();state='FAULT';reason='COLLISION_DETECTED';return snapshot();}
    }
    const result=benchmark.tick(tickSeconds);if(result.state==='STALLED'||result.state==='FAULT'){state=result.state;reason=result.reason;}else if(result.state==='COMPLETED'){state=limitReason?'STALLED':'COMPLETED';reason=limitReason;}return snapshot();}
  function step(){if(!['IDLE','PAUSED'].includes(state))throw Error('停止中または一時停止中のみ1ステップ実行できます');start();if(state==='RUNNING'){tick();if(state==='RUNNING')pause();}return snapshot();}
  function resetFault(){if(state!=='FAULT')throw Error('故障状態ではありません');for(const source of electrical.sources)controller.reset(source.id);electricalResult=evaluate(zeroDemands());if(electricalResult.status==='ok'&&electricalResult.networks.every(n=>n.powered)){state='IDLE';reason=null;}else reason=electricalResult.issues[0]?.reason??'electrical_supply_unverified';return snapshot();}
  function reset(){benchmark.reset();for(const source of electrical.sources)controller.reset(source.id);state='IDLE';reason=null;last=null;electricalResult=null;collisionResult=null;collisionUnverified=false;supportResult=null;supportInterlock=null;mvpSupport=null;beltCapacity=null;return snapshot();}
  return {snapshot,start,pause,stop,tick,step,resetFault,reset,dt:tickSeconds};
}
