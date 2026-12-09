import {collectWorldCollisionGeometry,classifyGeometryPair} from './collision.mjs';
import {assessEquipmentCuttingSupport,assessFixedSupportInterval} from './equipment-support.mjs';
import {analyzeParallelJoints} from './parallel-joints.mjs';
import {createFeedMotion} from './equipment-motion.mjs';
import {auditFixedSupportContactBindings} from './support-contact-audit.mjs';

const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0);
const sub=(a,b)=>a.map((x,i)=>x-b[i]);
const add=(a,b)=>a.map((x,i)=>x+b[i]);
const scale=(a,n)=>a.map(x=>x*n);
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const norm=a=>Math.hypot(...a);
const near=(a,b)=>Math.abs(a-b)<1e-7;
const world=(pose,v)=>pose.orientation.map(row=>dot(row,v));

// Geometry evidence for the two contacts that a shape-ID mapping alone cannot
// interpret. The contact laws are ideal assumptions, not measured forces.
export function assessFixedContactTransfer({model,fixture,startPosition,endPosition,startDepth,endDepth,requiredForceN,requiredTorqueNm}) {
  if(![requiredForceN,requiredTorqueNm].every(x=>Number.isFinite(x)&&x>=0))throw Error('要求切削荷重不正');
  const rotating=fixture.draft_notes?.rotating_component,r=fixture.machining;
  if(![r.tool_component,r.workpiece_component].includes(rotating))return {status:'unknown',reason:'fixed_side_unverified'};
  const side=rotating===r.tool_component?'workpiece':'tool';
  const audit=auditFixedSupportContactBindings({model,fixture,startPosition,endPosition,startDepth,endDepth,kind:'force',side,demand:requiredForceN||1});
  if(audit.mapping!=='complete')return {status:'unknown',reason:'contact_mapping_unverified',audit};
  const bodies=collectWorldCollisionGeometry(model.components,model.defs,model.bodyPose).bodies;
  const shape=(id,geometry)=>bodies.find(b=>b.componentId===id&&b.bodyId==='body')?.shapes.find(s=>s.geometryId===geometry);
  const stand=shape('frame','holder_a_standoff'),clamp=shape('holder','clamp_collision'),pad=shape('holder','mount_pad');
  const d=fixture.draft_notes?.holder_mount_design,frame=model.components.get('frame');
  if(!stand||!clamp||!pad||stand.type!=='box'||clamp.type!=='cylinder'||pad.type!=='box'||!d)return {status:'unknown',reason:'contact_geometry_unavailable',audit};
  const normal=world(model.bodyPose(frame,'body'),d.face_normal_on_frame??[]),width=world(model.bodyPose(frame,'body'),d.width_axis_on_frame??[]);
  const h=cross(normal,width),ni=stand.axes.findIndex(x=>near(Math.abs(dot(x,normal)),1));
  const centerDelta=sub(clamp.center,stand.center),radial=sub(centerDelta,scale(clamp.axis,dot(centerDelta,clamp.axis)));
  const boundary=ni>=0&&near(norm(normal),1)&&near(norm(width),1)&&near(dot(normal,width),0)&&near(Math.abs(dot(clamp.axis,h)),1)&&near(dot(radial,width),0)&&near(dot(radial,normal),stand.half[ni]+clamp.outer)&&classifyGeometryPair(stand,clamp)==='contact';
  if(!boundary)return {status:'unknown',reason:'mount_boundary_geometry_unverified',audit};
  const face=assessHolderFaceEvidence({model,fixture,requiredForceN,requiredTorqueNm});
  if(face.status!=='candidate')return {status:'unknown',reason:'mount_face_unverified',audit,face};
  const mountBoundary={geometry:'line_tangency',loadTransfer:'zero_under_bounded_traction_assumption',reason:'ideal_continuum_no_concentrated_edge_force_assumed'};
  if(side==='tool')return {status:'candidate',side,mountBoundary,shoulder:null,audit,reason:'contact_laws_are_ideal_assumptions'};
  const stock=shape(r.workpiece_component,'workpiece_collision');
  if(!stock||stock.type!=='cylinder'||!near(Math.abs(dot(stock.axis,clamp.axis)),1)||classifyGeometryPair(clamp,stock)!=='contact')return {status:'unknown',reason:'shoulder_geometry_unverified',audit};
  const delta=sub(stock.center,clamp.center),axial=dot(delta,clamp.axis),offset=norm(sub(delta,scale(clamp.axis,axial)));
  const inner=Math.max(stock.inner,clamp.inner),outer=Math.min(stock.outer,clamp.outer);
  if(!near(offset,0)||!near(Math.abs(axial),stock.halfLength+clamp.halfLength)||outer<=inner||near(axial,0))return {status:'unknown',reason:'shoulder_annulus_unverified',audit};
  const direction=scale(clamp.axis,Math.sign(axial)),support=assessEquipmentCuttingSupport({model,fixture,requiredForceN,requiredTorqueNm});
  const f=support.loads.force[side].vector;
  if(norm(cross(f,direction))>1e-6)return {status:'unknown',reason:'shoulder_load_direction_unverified',audit};
  // The frictionless, unilateral shoulder can only push away from the clamp.
  // Assume the grip opposes the applied load and is at most its magnitude:
  // without that no-preload assumption the shoulder can exceed the load.
  const signed=dot(f,direction),shoulderLimit=Math.max(0,-signed);
  return {status:'candidate',side,mountBoundary,shoulder:{geometry:'annular_face',areaMm2:Math.PI*(outer**2-inner**2),normalOnWorkpiece:direction,forceRangeN:[0,shoulderLimit],gripReactionAlongNormalN:[-signed-shoulderLimit,-signed],shoulderTorqueNm:0},audit,reason:'frictionless_unilateral_shoulder_grip_opposes_load_without_preload_no_other_workpiece_loads_assumed'};
}

// A game-only, conservative linear interaction. Geometry and force components
// outside this specifically declared rectangular face leave the result unknown.
export function assessHolderFaceEvidence({model,fixture,requiredForceN,requiredTorqueNm,bodyPose=model.bodyPose,depthMm=0}) {
  const d=fixture.draft_notes?.holder_mount_design,conn=fixture.connections.find(c=>c.id==='holder_mount');
  const unknown=reason=>({status:'unknown',reason});
  if(!d||d.method!=='ideal_bonded_face'||!conn||conn.a.component_id!=='frame'||conn.b.component_id!=='holder')return unknown('face_connection_unavailable');
  if(![requiredForceN,requiredTorqueNm].every(x=>Number.isFinite(x)&&x>=0))throw Error('要求切削荷重不正');
  const frame=model.components.get('frame'),holder=model.components.get('holder');
  const pose=bodyPose(frame,'body'), normal=world(pose,d.face_normal_on_frame??[]),width=world(pose,d.width_axis_on_frame??[]);
  if(!near(norm(normal),1)||!near(norm(width),1)||!near(dot(normal,width),0))return unknown('face_axes_unverified');
  const height=cross(normal,width),faces=collectWorldCollisionGeometry(model.components,model.defs,bodyPose).bodies;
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
  const support=assessEquipmentCuttingSupport({model,fixture,requiredForceN,requiredTorqueNm,bodyPose,depthMm});
  const force=support.loads.force[side].vector,twist=support.loads.torque[side].vector;
  const moment=add(cross(sub(support.point,fa.center),force).map(v=>v/1000),twist);
  if(!near(dot(force,normal),0)||!near(dot(force,width),0)||!near(dot(moment,normal),0))return unknown('unsupported_load_components');
  const bendLimit=bending*fa.width*fa.height**2/6/1000;
  const utilization=Math.abs(dot(force,height))/cap.axial_force_n+Math.abs(dot(moment,width))/bendLimit+Math.abs(dot(moment,height))/torque;
  return {status:'candidate',side,faceCenterMm:fa.center,faceMm:[fa.width,fa.height],forceN:Math.abs(dot(force,height)),bendingMomentNm:Math.abs(dot(moment,width)),axialTorqueNm:Math.abs(dot(moment,height)),bendingLimitNm:bendLimit,utilization,withinIdealLimit:utilization<=1+1e-10,reason:'ideal_face_only_full_support_path_unverified'};
}

// For a fixed path, verify that the cutting force's line of action changes
// only along itself. The whole-holder resultant is then constant regardless
// of the unknown split between shank and shoulder, assuming no other loads.
export function assessHolderFaceIntervalEvidence({model,fixture,startPosition,endPosition,startDepth,endDepth,requiredForceN,requiredTorqueNm}) {
  if(![requiredForceN,requiredTorqueNm].every(x=>Number.isFinite(x)&&x>=0))throw Error('要求切削荷重不正');
  const side=fixture.draft_notes?.rotating_component===fixture.machining?.tool_component?'workpiece':'tool';
  const args={model,fixture,startPosition,endPosition,startDepth,endDepth,kind:'force',side,demand:requiredForceN||1};
  const interval=assessFixedSupportInterval(args),contacts=auditFixedSupportContactBindings(args);
  if(interval.status!=='path_invariant'||contacts.mapping!=='complete')return {status:'unknown',reason:'fixed_path_or_contact_mapping_unverified',interval,contacts};
  const r=fixture.machining,actuator=model.components.get(r.actuator_component);
  const drive=model.defs.get(actuator.definition_id).features.find(f=>f.id===r.actuator_feature&&f.type==='linear_drive');
  const motion=createFeedMotion(model,{componentId:actuator.id,jointId:drive.joint_id});
  const samples=[[startPosition,startDepth],[endPosition,endDepth]].map(([position,depthMm])=>{
    const bodyPose=motion.poseAt(position);
    return {position,depthMm,face:assessHolderFaceEvidence({model,fixture,requiredForceN,requiredTorqueNm,bodyPose,depthMm}),support:assessEquipmentCuttingSupport({model,fixture,bodyPose,depthMm,requiredForceN,requiredTorqueNm})};
  });
  if(samples.some(s=>s.face.status!=='candidate'))return {status:'unknown',reason:'endpoint_face_unverified',interval,contacts,samples};
  const [a,b]=samples,fa=a.support.loads.force[side].vector,fb=b.support.loads.force[side].vector,ta=a.support.loads.torque[side].vector,tb=b.support.loads.torque[side].vector;
  if(norm(sub(fa,fb))>1e-7||norm(sub(ta,tb))>1e-7||norm(cross(sub(b.support.point,a.support.point),fa))>1e-6||norm(sub(a.face.faceCenterMm,b.face.faceCenterMm))>1e-7)return {status:'unknown',reason:'interval_resultant_not_invariant',interval,contacts,samples};
  return {status:'candidate',side,face:a.face,interval,contacts,samples,reason:'constant_resultant_assuming_no_other_external_holder_loads'};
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

// Interval of possible actuator magnitudes with a bounded guide reaction.
// The guide may assist or oppose the cutting force. This is a conditional
// equilibrium bound, not proof of friction, stiffness, or absent pathways.
export function assessFeedAxialSharingBounds({model,fixture,forceN,guideReactionLimitN}) {
  if(!Number.isFinite(guideReactionLimitN)||guideReactionLimitN<0)throw Error('ガイド反力上限不正');
  const ideal=assessIdealFeedAxialSharing({model,fixture,forceN});
  if(ideal.status!=='candidate')return {status:'unknown',reason:ideal.reason};
  const min=Math.max(0,forceN-guideReactionLimitN),max=forceN+guideReactionLimitN;
  return {status:'candidate',guideReactionLimitN,actuatorMagnitudeRangeN:[min,max],actuatorLimitN:ideal.actuatorLimitN,
    capacityRelation:min>ideal.actuatorLimitN?'exceeded_for_assumed_bounds':max<=ideal.actuatorLimitN?'within_for_assumed_bounds':'indeterminate',
    reason:'bounded_guide_reaction_and_no_other_axial_paths_assumed'};
}

// A caller-supplied normal-load bound and Coulomb coefficient give only a
// conditional friction bound. Neither value is derived from guide max_load_n.
export function assessFeedAxialFrictionBounds({model,fixture,forceN,normalLoadUpperN,frictionCoefficient}) {
  if(normalLoadUpperN===undefined||frictionCoefficient===undefined)return {status:'unknown',reason:'guide_normal_load_or_friction_unavailable'};
  if(![normalLoadUpperN,frictionCoefficient].every(x=>Number.isFinite(x)&&x>=0))throw Error('ガイド法線荷重または摩擦係数不正');
  const guideReactionLimitN=normalLoadUpperN*frictionCoefficient;
  if(!Number.isFinite(guideReactionLimitN))throw Error('ガイド摩擦上限不正');
  const bounds=assessFeedAxialSharingBounds({model,fixture,forceN,guideReactionLimitN});
  if(bounds.status!=='candidate')return bounds;
  return {...bounds,normalLoadUpperN,frictionCoefficient,reason:'coulomb_bound_and_no_other_axial_paths_assumed'};
}

// Ideal solid circular section: explicit game strengths and explicitly supplied
// resultants only. No inference that a real body contains this section.
export function assessIdealSolidRoundSection({diameterMm,axialForceN,bendingMomentNm,torqueNm,normalLimitNPerMm2,shearLimitNPerMm2}) {
  if(![diameterMm,normalLimitNPerMm2,shearLimitNPerMm2].every(x=>Number.isFinite(x)&&x>0)||![axialForceN,bendingMomentNm,torqueNm].every(Number.isFinite))throw Error('円形断面の入力不正');
  const area=Math.PI*diameterMm**2/4,sectionModulus=Math.PI*diameterMm**3/32,polarModulus=Math.PI*diameterMm**3/16;
  const normalStress=Math.abs(axialForceN)/area+Math.abs(bendingMomentNm)*1000/sectionModulus;
  const torsionShear=Math.abs(torqueNm)*1000/polarModulus;
  const utilization=normalStress/normalLimitNPerMm2+torsionShear/shearLimitNPerMm2;
  return {status:'candidate',areaMm2:area,sectionModulusMm3:sectionModulus,polarSectionModulusMm3:polarModulus,normalStressNPerMm2:normalStress,torsionShearNPerMm2:torsionShear,utilization,withinIdealLimit:utilization<=1+1e-10,reason:'section_geometry_resultants_transverse_shear_and_material_unverified'};
}

// Geometry-linked section candidate. Section loads are deliberately assumed,
// not inferred from collision contact or from the whole-body load graph.
export function assessFixedHeldRoundSection({model,fixture,sectionOffsetMm,requiredForceN,requiredTorqueNm,normalLimitNPerMm2,shearLimitNPerMm2}) {
  if(!Number.isFinite(sectionOffsetMm)||![requiredForceN,requiredTorqueNm].every(x=>Number.isFinite(x)&&x>=0))throw Error('断面または要求切削荷重不正');
  const r=fixture.machining,rotating=fixture.draft_notes?.rotating_component;
  if(![r.tool_component,r.workpiece_component].includes(rotating))return {status:'unknown',reason:'fixed_side_unverified'};
  const side=rotating===r.tool_component?'workpiece':'tool',id=side==='workpiece'?r.workpiece_component:r.tool_component;
  const bodies=collectWorldCollisionGeometry(model.components,model.defs,model.bodyPose).bodies,body=bodies.find(b=>b.componentId===id&&b.bodyId==='body');
  const cylinder=body?.shapes.find(s=>s.geometryId==='shank_collision');
  if(body?.quality!=='exact'||cylinder?.type!=='cylinder'||!near(cylinder.inner,0)||Math.abs(sectionOffsetMm)>=cylinder.halfLength-1e-7)return {status:'unknown',reason:'solid_section_geometry_unverified'};
  const center=add(cylinder.center,scale(cylinder.axis,sectionOffsetMm));
  // A plane projection can prove that another solid does not reach the
  // section. Intersection of the projection is only a candidate: it may be
  // radially remote, so do not infer the actual section from it.
  const otherShapes=body.shapes.filter(s=>s.geometryId!==cylinder.geometryId).map(s=>{
    if(!['box','cylinder'].includes(s.type))return {geometryId:s.geometryId,status:'unknown'};
    const along=Math.abs(dot(sub(s.center,center),cylinder.axis));
    const radius=s.type==='box'?s.axes.reduce((sum,axis,i)=>sum+Math.abs(dot(axis,cylinder.axis))*s.half[i],0):(()=>{
      const alignment=Math.min(1,Math.abs(dot(s.axis,cylinder.axis)));
      return s.halfLength*alignment+s.outer*Math.sqrt(Math.max(0,1-alignment**2));
    })();
    return {geometryId:s.geometryId,status:along>radius+1e-7?'separated':'possible_intersection'};
  });
  const sectionGeometry={status:otherShapes.every(s=>s.status==='separated')?'isolated_cylinder':'unknown',otherShapes};
  const support=assessEquipmentCuttingSupport({model,fixture,requiredForceN,requiredTorqueNm}),force=support.loads.force[side].vector,torque=support.loads.torque[side].vector;
  const moment=add(scale(cross(sub(support.point,center),force),1/1000),torque);
  if(norm(cross(force,cylinder.axis))>1e-6||norm(cross(torque,cylinder.axis))>1e-6)return {status:'unknown',reason:'section_load_direction_unverified'};
  const axial=dot(force,cylinder.axis),twist=dot(moment,cylinder.axis),bend=norm(sub(moment,scale(cylinder.axis,twist)));
  const section=assessIdealSolidRoundSection({diameterMm:2*cylinder.outer,axialForceN:axial,bendingMomentNm:bend,torqueNm:twist,normalLimitNPerMm2,shearLimitNPerMm2});
  return {status:'candidate',side,componentId:id,geometryId:'shank_collision',sectionCenterMm:center,sectionOffsetMm,sectionGeometry,sectionLoads:{axialForceN:axial,bendingMomentNm:bend,torqueNm:twist},section,reason:'full_cutting_load_at_section_no_intervening_forces_and_section_material_assumed'};
}

// A combined conditional diagnostic. It deliberately does not establish that
// the contact assumptions or the section resultants hold in the equipment.
export function assessSupportLoadCandidates({model,fixture,materialCatalog,toolMaterialCatalog,startPosition,endPosition,startDepth,endDepth,requiredForceN,requiredTorqueNm,sectionOffsetMm,normalLoadUpperN,frictionCoefficient}) {
  const contact=assessFixedContactTransfer({model,fixture,startPosition,endPosition,startDepth,endDepth,requiredForceN,requiredTorqueNm});
  const face=assessHolderFaceIntervalEvidence({model,fixture,startPosition,endPosition,startDepth,endDepth,requiredForceN,requiredTorqueNm});
  const r=fixture.machining,rotating=fixture.draft_notes?.rotating_component;
  const side=rotating===r.tool_component?'workpiece':rotating===r.workpiece_component?'tool':null;
  const component=side==='workpiece'&&model.components.get(r.workpiece_component);
  const feature=component&&model.defs.get(component.definition_id).features.find(f=>f.id===r.workpiece_feature&&f.type==='workpiece');
  const materialId=side==='workpiece'?feature?.material_id:side==='tool'?r.tool_material_id:undefined;
  const catalog=side==='workpiece'?materialCatalog:toolMaterialCatalog;
  const matches=catalog?.materials?.filter(m=>m.id===materialId)??[];
  const limits=matches.length===1?matches[0].game_section_limits:undefined;
  let section={status:'unknown',reason:'section_material_rating_unavailable',side,materialId};
  if(limits&&typeof limits.basis==='string'&&limits.basis.trim()&&[limits.normal_n_per_mm2,limits.shear_n_per_mm2].every(x=>Number.isFinite(x)&&x>0)) {
    section={...assessFixedHeldRoundSection({model,fixture,sectionOffsetMm,requiredForceN,requiredTorqueNm,normalLimitNPerMm2:limits.normal_n_per_mm2,shearLimitNPerMm2:limits.shear_n_per_mm2}),materialId,materialLimits:structuredClone(limits)};
  }
  // Conditional envelope: every intermediate axial and torsional contact
  // traction must oppose the corresponding cutting load without preload or
  // self-equilibrating couples. Geometry alone cannot establish these laws.
  const sectionLoadBound=contact.status==='candidate'&&section.status==='candidate'&&section.sectionGeometry.status==='isolated_cylinder'&&section.sectionLoads.bendingMomentNm<1e-8
    ? {status:'candidate',axialMagnitudeRangeN:[0,requiredForceN],torqueMagnitudeRangeNm:[0,requiredTorqueNm],bendingMomentNm:0,maximumUtilization:section.section.utilization,withinAssumedLimit:section.section.withinIdealLimit,reason:'opposing_collinear_contact_tractions_no_preload_couples_or_other_loads_assumed'}
    : {status:'unknown',reason:'contact_or_section_geometry_unverified'};
  const feed=assessFeedAxialFrictionBounds({model,fixture,forceN:requiredForceN,normalLoadUpperN,frictionCoefficient});
  return {status:'unknown',contact,face,section,sectionLoadBound,feed,reasons:['contact_laws_and_section_resultants_assumed','other_loads_and_complete_load_paths_unverified','feed_normal_load_and_other_reactions_not_derived']};
}
