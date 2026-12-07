import {collectWorldCollisionGeometry,classifyGeometryPair} from './collision.mjs';
import {assessEquipmentCuttingSupport} from './equipment-support.mjs';
import {analyzeParallelJoints} from './parallel-joints.mjs';

const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0);
const sub=(a,b)=>a.map((x,i)=>x-b[i]);
const add=(a,b)=>a.map((x,i)=>x+b[i]);
const scale=(a,n)=>a.map(x=>x*n);
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const norm=a=>Math.hypot(...a);
const near=(a,b)=>Math.abs(a-b)<1e-7;
const world=(pose,v)=>pose.orientation.map(row=>dot(row,v));

// A game-only, conservative linear interaction. Geometry and force components
// outside this specifically declared rectangular face leave the result unknown.
export function assessHolderFaceEvidence({model,fixture,requiredForceN,requiredTorqueNm}) {
  const d=fixture.draft_notes?.holder_mount_design,conn=fixture.connections.find(c=>c.id==='holder_mount');
  const unknown=reason=>({status:'unknown',reason});
  if(!d||d.method!=='ideal_bonded_face'||!conn||conn.a.component_id!=='frame'||conn.b.component_id!=='holder')return unknown('face_connection_unavailable');
  if(![requiredForceN,requiredTorqueNm].every(x=>Number.isFinite(x)&&x>=0))throw Error('要求切削荷重不正');
  const frame=model.components.get('frame'),holder=model.components.get('holder');
  const pose=model.bodyPose(frame,'body'), normal=world(pose,d.face_normal_on_frame??[]),width=world(pose,d.width_axis_on_frame??[]);
  if(!near(norm(normal),1)||!near(norm(width),1)||!near(dot(normal,width),0))return unknown('face_axes_unverified');
  const height=cross(normal,width),faces=collectWorldCollisionGeometry(model.components,model.defs,model.bodyPose).bodies;
  const a=faces.find(b=>b.componentId==='frame'&&b.bodyId==='body'),b=faces.find(b=>b.componentId==='holder'&&b.bodyId==='body');
  const x=a?.shapes.find(s=>s.geometryId===d.frame_geometry_id),y=b?.shapes.find(s=>s.geometryId===d.holder_geometry_id);
  if(a?.quality!=='exact'||b?.quality!=='exact'||x?.type!=='box'||y?.type!=='box'||classifyGeometryPair(x,y)!=='contact')return unknown('face_geometry_unverified');
  const face=(shape,outward)=>{
    const ni=shape.axes.findIndex(v=>near(Math.abs(dot(v,outward)),1)),wi=shape.axes.findIndex(v=>near(Math.abs(dot(v,width)),1)),hi=shape.axes.findIndex(v=>near(Math.abs(dot(v,height)),1));
    if(new Set([ni,wi,hi]).size!==3||Math.min(ni,wi,hi)<0)return null;
    return {center:add(shape.center,scale(outward,shape.half[ni])),width:shape.half[wi]*2,height:shape.half[hi]*2};
  };
  const fa=face(x,normal),fb=face(y,scale(normal,-1));
  if(!fa||!fb||norm(sub(fa.center,fb.center))>1e-7||!Array.isArray(d.face_mm)||!near(fa.width,d.face_mm[0])||!near(fa.height,d.face_mm[1])||!near(fa.width,fb.width)||!near(fa.height,fb.height))return unknown('face_dimensions_or_alignment_unverified');
  const framePort=model.defs.get(frame.definition_id).ports.find(p=>p.id===conn.a.port_id);
  const holderPort=model.defs.get(holder.definition_id).ports.find(p=>p.id===conn.b.port_id);
  if(!framePort||!holderPort||framePort.body_id!=='body'||holderPort.body_id!=='body')return unknown('face_port_unverified');
  const port=add(pose.position,world(pose,framePort.position_mm??[0,0,0]));
  const delta=sub(port,fa.center);
  if(!near(dot(delta,normal),0)||Math.abs(dot(delta,width))>fa.width/2+1e-7||Math.abs(dot(delta,height))>fa.height/2+1e-7)return unknown('port_outside_face');
  const cap=conn.load_capacity, shear=d.game_shear_limit_n_per_mm2, bending=d.game_normal_bending_limit_n_per_mm2, torque=d.game_axial_torque_limit_nm;
  if(![shear,bending,torque].every(x=>Number.isFinite(x)&&x>0)||!Array.isArray(cap?.axis_on_a)||cap.axis_on_a.length!==3||!near(Math.abs(dot(world(pose,cap.axis_on_a),height)),1)||!near(cap.axial_force_n,fa.width*fa.height*shear)||!near(cap.axial_torque_nm,torque))return unknown('face_rating_unverified');
  const rotating=fixture.draft_notes.rotating_component,r=fixture.machining;
  if(![r.tool_component,r.workpiece_component].includes(rotating))return unknown('fixed_side_unverified');
  const side=rotating===r.tool_component?'workpiece':'tool';
  const support=assessEquipmentCuttingSupport({model,fixture,requiredForceN,requiredTorqueNm});
  const force=support.loads.force[side].vector,twist=support.loads.torque[side].vector;
  const moment=add(cross(sub(support.point,fa.center),force).map(v=>v/1000),twist);
  if(!near(dot(force,normal),0)||!near(dot(force,width),0)||!near(dot(moment,normal),0))return unknown('unsupported_load_components');
  const bendLimit=bending*fa.width*fa.height**2/6/1000;
  const utilization=Math.abs(dot(force,height))/cap.axial_force_n+Math.abs(dot(moment,width))/bendLimit+Math.abs(dot(moment,height))/torque;
  return {status:'candidate',side,faceCenterMm:fa.center,faceMm:[fa.width,fa.height],forceN:Math.abs(dot(force,height)),bendingMomentNm:Math.abs(dot(moment,width)),axialTorqueNm:Math.abs(dot(moment,height)),bendingLimitNm:bendLimit,utilization,withinIdealLimit:utilization<=1+1e-10,reason:'ideal_face_only_full_support_path_unverified'};
}

// Axial equilibrium under explicitly stated ideal assumptions; does not solve
// bending reactions, alternate pathways, friction or component capacities.
export function assessIdealFeedAxialSharing({model,fixture,forceN}) {
  if(!Number.isFinite(forceN)||forceN<0)throw Error('送り方向荷重不正');
  const groups=analyzeParallelJoints(model),group=groups.find(g=>g.type==='prismatic'&&g.members.some(m=>m.componentId===fixture.machining.actuator_component));
  if(!group||group.status!=='ok'||group.members.length!==2)return {status:'unknown',reason:'parallel_feed_unverified'};
  const actuator=model.components.get(fixture.machining.actuator_component),feature=model.defs.get(actuator.definition_id).features.find(f=>f.id===fixture.machining.actuator_feature&&f.type==='linear_drive');
  const other=group.members.find(m=>m.componentId!==actuator.id),guide=other&&model.components.get(other.componentId),def=guide&&model.defs.get(guide.definition_id);
  if(!feature||!other||!group.members.some(m=>m.componentId===actuator.id&&m.jointId===feature.joint_id)||!def.features.some(f=>f.type==='guide'&&f.joint_id===other.jointId)||def.features.some(f=>['linear_drive','rotary_drive'].includes(f.type)&&f.joint_id===other.jointId))return {status:'unknown',reason:'feed_support_assumptions_unverified'};
  return {status:'candidate',actuatorForceN:forceN,guideAxialForceN:0,actuatorLimitN:feature.max_force_n,withinActuatorLimit:forceN<=feature.max_force_n,reason:'frictionless_guide_no_other_axial_path_assumed'};
}
