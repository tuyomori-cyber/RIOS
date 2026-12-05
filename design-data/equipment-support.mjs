import {resolveCuttingContact} from './cutting-contact.mjs';
import {assessCuttingLoads} from './cutting-loads.mjs';
import {createFeedMotion} from './equipment-motion.mjs';
import {buildLoadPathGraph,loadBodyId} from './load-path-graph.mjs';

// Single-pose, single-direction candidate diagnostics; not operating loads or
// a complete machine-capacity verdict. The torque sign is a provisional axis.
export function assessEquipmentCuttingSupport({model,fixture,requiredForceN,requiredTorqueNm,bodyPose=model.bodyPose,depthMm=0}) {
  if(!Number.isFinite(requiredForceN)||requiredForceN<0||!Number.isFinite(requiredTorqueNm)||requiredTorqueNm<0) throw Error('要求切削荷重不正');
  const r=fixture.machining;
  if(!r) throw Error('加工機能がありません');
  const tool={componentId:r.tool_component,featureId:r.tool_feature},workpiece={componentId:r.workpiece_component,featureId:r.workpiece_feature};
  const contact=resolveCuttingContact({...model,bodyPose,tool,workpiece,depthMm});
  const result=assessCuttingLoads({...model,bodyPose,fixture,tool,workpiece,point:contact.point,depthMm,
    forceOnTool:contact.direction.map(x=>-x*requiredForceN),
    torqueOnTool:contact.direction.map(x=>x*requiredTorqueNm),
    activeDrives:[{componentId:r.actuator_component,featureId:r.actuator_feature}]});
  return {status:'unknown',basis:depthMm===0?'initial_pose_requested_load':'sampled_pose_requested_load',depthMm,reasons:['load_distribution_unverified','body_capacity_and_moments_unverified','torque_sign_unverified','dynamic_support_unverified'],...result};
}

// Samples report candidates only; they do not establish interval completeness.
export function assessEquipmentSupportSamples({model,fixture,motion,samples,requiredForceN,requiredTorqueNm}) {
  if (!Array.isArray(samples)||!samples.length) throw Error('支持診断の標本が必要');
  return {status:'unknown',reasons:['between_samples_unverified'],samples:samples.map(({position,depthMm})=>({position,depthMm,support:assessEquipmentCuttingSupport({model,fixture,bodyPose:motion.poseAt(position),depthMm,requiredForceN,requiredTorqueNm})}))};
}

// Prove only that one already-found path consists entirely of bodies that the
// one-stage feed model leaves fixed. This does not establish path completeness.
export function assessFixedSupportInterval({model,fixture,startPosition,endPosition,startDepth,endDepth,kind,side,demand}) {
  if (!['force','torque'].includes(kind)||!['tool','workpiece'].includes(side)||!Number.isFinite(demand)||demand<=0) throw Error('支持区間の入力不正');
  if (![startDepth,endDepth].every(Number.isFinite)||startDepth<0||endDepth<startDepth) throw Error('支持区間の深さ不正');
  const r=fixture.machining, actuator=model.components.get(r.actuator_component);
  const feature=model.defs.get(actuator.definition_id).features.find(f=>f.id===r.actuator_feature&&f.type==='linear_drive');
  if (!feature) throw Error('送り駆動がありません');
  const motion=createFeedMotion(model,{componentId:actuator.id,jointId:feature.joint_id});
  const at=(position,depthMm)=>assessEquipmentCuttingSupport({model,fixture,bodyPose:motion.poseAt(position),depthMm,requiredForceN:kind==='force'?demand:0,requiredTorqueNm:kind==='torque'?demand:0});
  const start=at(startPosition,startDepth),end=at(endPosition,endDepth),result=start.loads[kind][side];
  const unknown=reason=>({status:'unknown',reason,kind,side,startPosition,endPosition,startDepth,endDepth});
  if (!result.edges || !result.edges.length) return unknown('single_path_not_available');
  const graph=buildLoadPathGraph({fixture,components:model.components,defs:model.defs,bodyPose:motion.poseAt(startPosition),kind,direction:result.direction,activeDrives:[{componentId:r.actuator_component,featureId:r.actuator_feature}]});
  const bodies=new Map();
  for (const c of model.components.values()) for (const b of model.defs.get(c.definition_id).bodies) bodies.set(loadBodyId(c.id,b.id),{c,id:b.id});
  const path=result.edges.map(id=>graph.edges.find(e=>e.id===id));
  if (path.some(e=>!e)) return unknown('path_edge_missing');
  const nodes=new Set(path.flatMap(e=>[e.a,e.b]));
  if ([...nodes].some(id=>!bodies.has(id)||motion.isMovingBody(bodies.get(id).c,bodies.get(id).id))) return unknown('path_contains_moving_body');
  const last=end.loads[kind][side];
  if (JSON.stringify(last.edges)!==JSON.stringify(result.edges)||last.status!==result.status) return unknown('endpoint_path_changed');
  return {status:'path_invariant',kind,side,startPosition,endPosition,startDepth,endDepth,edges:[...result.edges],pathStatus:result.status,reasons:['other_contact_paths_unverified','body_capacity_and_moments_unverified','rotation_phase_unverified']};
}

// Explicitly declared complete paths are a model input, not inferred from a
// graph that may omit contacts or alternate load routes.
export function validateSupportPathAssertions(fixture) {
  const assertions=fixture.machining?.support_path_assertions??[];
  if(!Array.isArray(assertions)) throw Error('支持経路の完備宣言不正');
  const seen=new Set();
  for(const assertion of assertions){
    if(!assertion || !['force','torque'].includes(assertion.kind)||!['tool','workpiece'].includes(assertion.side)||assertion.scope!=='complete_for_trial') throw Error('支持経路の完備宣言不正');
    const id=JSON.stringify([assertion.kind,assertion.side]);if(seen.has(id))throw Error('支持経路の完備宣言重複');seen.add(id);
  }
  return assertions;
}
export function supportCapacityInterlock({fixture,support}) {
  const assertions=validateSupportPathAssertions(fixture),exceeded=[],unavailable=[];
  for(const assertion of assertions){
    const result=support.loads?.[assertion.kind]?.[assertion.side];
    if(!result)throw Error('支持経路診断がありません');
    if(result.status==='over_capacity') exceeded.push({kind:assertion.kind,side:assertion.side,demand:result.demand,edges:[...result.exceeded]});
    if(result.status==='no_path') unavailable.push({kind:assertion.kind,side:assertion.side,demand:result.demand});
  }
  return {status:unavailable.length?'no_path':exceeded.length?'over_capacity':'no_confirmed_fault',asserted:assertions.map(({kind,side})=>({kind,side})),exceeded,unavailable};
}
