import {resolveCuttingContact} from './cutting-contact.mjs';
import {assessCuttingLoads} from './cutting-loads.mjs';
import {createFeedMotion} from './equipment-motion.mjs';
import {buildLoadPathGraph,loadBodyId} from './load-path-graph.mjs';
import {assessMvpLoadPath} from './network.mjs';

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

// Reuse only the explicit directional graph and cutting loads. Unlike the
// exploratory diagnostic, the MVP evaluates a single full-capacity path.
export function assessMvpEquipmentSupport({model,fixture,requiredForceN,requiredTorqueNm,bodyPose=model.bodyPose,depthMm=0}) {
  const support=assessEquipmentCuttingSupport({model,fixture,requiredForceN,requiredTorqueNm,bodyPose,depthMm}),r=fixture.machining,loads={};
  for(const kind of ['force','torque']){
    loads[kind]={};
    for(const side of ['tool','workpiece']){
      const item=support.loads[kind][side];
      if(item.demand===0){loads[kind][side]={status:'no_load',demand:0};continue;}
      const graph=buildLoadPathGraph({fixture,components:model.components,defs:model.defs,bodyPose,kind,direction:item.direction,activeDrives:[{componentId:r.actuator_component,featureId:r.actuator_feature}],mvpSupport:true,mvpRotaryDrive:{componentId:r.motor_component,featureId:r.motor_feature}});
      const source=loadBodyId(support[side].componentId,support[side].bodyId);
      loads[kind][side]={...assessMvpLoadPath({...graph,source,demand:item.demand}),demand:item.demand};
    }
  }
  const results=Object.values(loads).flatMap(x=>Object.values(x));
  return {status:results.some(x=>x.status==='unavailable')?'unavailable':results.some(x=>x.status==='unknown')?'unknown':'ok',loads,depthMm};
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

// Candidate moment of the entire axial force about each connection point on a
// single fixed path. This is not a structural or combined-load capacity test.
export function assessFixedSupportForceMoments({model,fixture,startPosition,endPosition,startDepth,endDepth,side,demand}) {
  const interval=assessFixedSupportInterval({model,fixture,startPosition,endPosition,startDepth,endDepth,kind:'force',side,demand});
  if(interval.status!=='path_invariant')return {status:'unknown',reason:interval.reason,interval,connections:[]};
  const r=fixture.machining,actuator=model.components.get(r.actuator_component);
  const drive=model.defs.get(actuator.definition_id).features.find(f=>f.id===r.actuator_feature&&f.type==='linear_drive');
  const motion=createFeedMotion(model,{componentId:actuator.id,jointId:drive.joint_id});
  const samples=[[startPosition,startDepth],[endPosition,endDepth]].map(([position,depthMm])=>{
    const bodyPose=motion.poseAt(position);
    const support=assessEquipmentCuttingSupport({model,fixture,bodyPose,depthMm,requiredForceN:demand,requiredTorqueNm:0});
    return {position,depthMm,bodyPose,point:support.point,force:support.loads.force[side].vector};
  });
  const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
  const connections=[];
  for(const connection of fixture.connections){
    if(!interval.edges.includes(JSON.stringify(['connection',connection.id])))continue;
    const component=model.components.get(connection.a.component_id),port=model.defs.get(component.definition_id).ports.find(p=>p.id===connection.a.port_id);
    if(port.body_id===null||port.attachment){connections.push({id:connection.id,status:'unknown',reason:'connection_application_point_unverified'});continue;}
    const moments=samples.map(sample=>{
      const pose=sample.bodyPose(component,port.body_id),local=port.position_mm??[0,0,0];
      const point=pose.position.map((v,i)=>v+pose.orientation[i].reduce((sum,x,j)=>sum+x*local[j],0));
      const arm=sample.point.map((v,i)=>v-point[i]),momentNm=cross(arm,sample.force).map(v=>v/1000);
      return {position:sample.position,depthMm:sample.depthMm,connectionPointMm:point,loadPointMm:sample.point,momentNm,magnitudeNm:Math.hypot(...momentNm),perpendicularOffsetMm:Math.hypot(...momentNm)*1000/demand};
    });
    connections.push({id:connection.id,status:'candidate',moments});
  }
  return {status:'unknown',reason:'bending_combined_capacity_and_distribution_unverified',interval,connections};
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
