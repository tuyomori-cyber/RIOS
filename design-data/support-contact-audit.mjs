import {assessEquipmentCuttingSupport} from './equipment-support.mjs';
import {buildLoadPathGraph,loadBodyId} from './load-path-graph.mjs';
import {diagnoseEquipment} from './equipment-diagnostics.mjs';
import {collectCollisionSnapshot} from './collision-snapshot.mjs';
import {assessFixedSupportInterval} from './equipment-support.mjs';
import {createFeedMotion} from './equipment-motion.mjs';
import {validateConnections} from './connections.mjs';
import {portKey} from './identifiers.mjs';
import {resolveCuttingContact} from './cutting-contact.mjs';
import {findCuttingVolumes} from './cutting-volumes.mjs';
import {sweptShapeBounds,boundsSeparated} from './collision-interval.mjs';
import {excludesContact} from './collision-interpretation.mjs';

// Initial-pose inventory, not a proof of all contacts over a motion interval.
export function auditSupportContacts({model,fixture,kind,side,demand}) {
  if(!['force','torque'].includes(kind)||!['tool','workpiece'].includes(side)||!Number.isFinite(demand)||demand<=0)throw Error('支持接触診断の入力不正');
  const r=fixture.machining,support=assessEquipmentCuttingSupport({model,fixture,requiredForceN:kind==='force'?demand:0,requiredTorqueNm:kind==='torque'?demand:0});
  const load=support.loads[kind][side];
  if(!load.edges?.length)return {status:'unknown',reason:'single_path_not_available',kind,side,contacts:[],uncertain:[],unconfirmedConnections:[]};
  const graph=buildLoadPathGraph({fixture,components:model.components,defs:model.defs,bodyPose:model.bodyPose,kind,direction:load.direction,activeDrives:[{componentId:r.actuator_component,featureId:r.actuator_feature}]});
  const path=load.edges.map(id=>graph.edges.find(e=>e.id===id));
  if(path.some(e=>!e))throw Error('支持経路の辺がありません');
  const nodes=new Set(path.flatMap(e=>[e.a,e.b]));
  const diagnostic=diagnoseEquipment(fixture.connections,model.components,model.defs,model.bodyPose),contacts=[],uncertain=[],unconfirmedConnections=[];
  for(const pair of diagnostic.geometry.pairs){
    const a=loadBodyId(pair.a.componentId,pair.a.bodyId),b=loadBodyId(pair.b.componentId,pair.b.bodyId);
    if(!nodes.has(a)&&!nodes.has(b))continue;
    const links=graph.edges.filter(e=>(e.a===a&&e.b===b)||(e.a===b&&e.b===a));
    const cutting=[pair.a.componentId,pair.b.componentId].includes(r.tool_component)&&[pair.a.componentId,pair.b.componentId].includes(r.workpiece_component);
    const entry={a:pair.a,b:pair.b,status:pair.status,category:cutting?'cutting_contact':links.length?'modeled_connection':'unmodeled_contact',edgeIds:links.map(e=>e.id),reasons:pair.reasons};
    if(pair.status==='contact'||pair.status==='overlap')contacts.push(entry);
    else if(pair.status==='unknown'||pair.status==='nonoverlap')uncertain.push(entry);
    else if(pair.status==='separated'&&links.length)unconfirmedConnections.push(entry);
  }
  return {status:'unknown',reason:'contact_support_and_motion_unverified',kind,side,pathEdges:[...load.edges],contacts,uncertain,unconfirmedConnections,issues:diagnostic.geometry.issues};
}

// Conservative inventory: swept world-axis bounds can rule out contact, but
// intersecting bounds are only candidates. No completeness is inferred.
export function auditFixedSupportIntervalContacts({model,fixture,startPosition,endPosition,startDepth,endDepth,kind,side,demand}) {
  const interval=assessFixedSupportInterval({model,fixture,startPosition,endPosition,startDepth,endDepth,kind,side,demand});
  if(interval.status!=='path_invariant') return {status:'unknown',reason:interval.reason,interval,candidates:[],connectedPairs:[],issues:[]};
  const r=fixture.machining,c=model.components.get(r.actuator_component);
  const drive=model.defs.get(c.definition_id).features.find(f=>f.id===r.actuator_feature&&f.type==='linear_drive');
  const motion=createFeedMotion(model,{componentId:c.id,jointId:drive.joint_id}),pose0=motion.poseAt(startPosition),pose1=motion.poseAt(endPosition);
  const start=assessEquipmentCuttingSupport({model,fixture,bodyPose:pose0,depthMm:startDepth,requiredForceN:kind==='force'?demand:0,requiredTorqueNm:kind==='torque'?demand:0});
  const graph=buildLoadPathGraph({fixture,components:model.components,defs:model.defs,bodyPose:pose0,kind,direction:start.loads[kind][side].direction,activeDrives:[{componentId:r.actuator_component,featureId:r.actuator_feature}]});
  const nodes=new Set(interval.edges.flatMap(id=>{const e=graph.edges.find(x=>x.id===id);return [e.a,e.b];}));
  const initial=diagnoseEquipment(fixture.connections,model.components,model.defs,pose0);
  const connections=[pose0,pose1].map(p=>validateConnections(fixture.connections,model.components,model.defs,p));
  const collections=[pose0,pose1].map((p,i)=>collectCollisionSnapshot({components:model.components,defs:model.defs,bodyPose:p,connection:connections[i]}));
  const key=b=>loadBodyId(b.componentId,b.bodyId);
  const maps=collections.map(x=>new Map(x.bodies.map(b=>[key(b),b])));
  const beltIssues=[];
  for(const component of model.components.values()){
    const def=model.defs.get(component.definition_id);if(def.bodies.length)continue;
    const features=def.features.filter(f=>f.type==='open_belt');
    const ends=features.length===1&&Array.isArray(features[0].end_port_ids)?features[0].end_port_ids.map(id=>connections[0].links.get(portKey(component.id,id))):[];
    if(ends.length!==2||ends.some(e=>!e)||motion.isMovingBody(ends[0].c,ends[0].p.body_id)!==motion.isMovingBody(ends[1].c,ends[1].p.body_id)){
      beltIssues.push({componentId:component.id,reason:'belt_common_translation_unverified'});for(const map of maps)map.delete(loadBodyId(component.id,'$belt'));continue;
    }
  }
  const envelope=(a,b)=>{
    if(!a||!b||!a.shapes.length||a.shapes.length!==b.shapes.length||!['exact','outer_bound'].includes(a.quality)||a.quality!==b.quality)return null;
    const end=new Map(b.shapes.map(s=>[s.geometryId,s]));
    if(end.size!==b.shapes.length)return null;
    const out=[];
    for(const shape of a.shapes){
      const other=end.get(shape.geometryId),bound=other&&sweptShapeBounds(shape,other);
      if(!bound)return null;
      out.push(bound);
    }
    return out;
  };
  const candidates=[],connectedPairs=[],issues=[...collections.flatMap(x=>x.issues),...beltIssues];
  const toolComponent=model.components.get(r.tool_component),workComponent=model.components.get(r.workpiece_component);
  const toolBody=model.defs.get(toolComponent.definition_id).features.find(f=>f.id===r.tool_feature).body_id;
  const workBody=model.defs.get(workComponent.definition_id).features.find(f=>f.id===r.workpiece_feature).body_id;
  const cuttingBodies=new Set([loadBodyId(r.tool_component,toolBody),loadBodyId(r.workpiece_component,workBody)]);
  for(const pair of initial.geometry.pairs){
    const a=key(pair.a),b=key(pair.b);if(!nodes.has(a)&&!nodes.has(b))continue;
    const links=graph.edges.filter(e=>(e.a===a&&e.b===b)||(e.a===b&&e.b===a));
    if(links.length){
      const ca=model.components.get(pair.a.componentId),cb=model.components.get(pair.b.componentId);
      const fixed=ca&&cb&&pair.a.bodyId!=='$belt'&&pair.b.bodyId!=='$belt'&&!motion.isMovingBody(ca,pair.a.bodyId)&&!motion.isMovingBody(cb,pair.b.bodyId);
      connectedPairs.push({a:pair.a,b:pair.b,edgeIds:links.map(e=>e.id),initialStatus:pair.status,shapePairs:pair.shapePairs.filter(p=>p.result!=='separated'),intervalStatus:fixed?'fixed_relative_pose':'unknown'});
      continue;
    }
    if(cuttingBodies.has(a)&&cuttingBodies.has(b)){
      const contact=resolveCuttingContact({...model,bodyPose:pose0,tool:{componentId:r.tool_component,featureId:r.tool_feature},workpiece:{componentId:r.workpiece_component,featureId:r.workpiece_feature},depthMm:startDepth});
      const volumes=findCuttingVolumes(contact),tool=maps[0].get(loadBodyId(r.tool_component,contact.drill.feature.body_id)),work=maps[0].get(loadBodyId(r.workpiece_component,contact.work.feature.body_id));
      let otherContacts='unknown';
      if(volumes&&tool?.quality==='exact'&&work?.quality==='exact'){
        const toolEnd=maps[1].get(key(tool)),workEnd=maps[1].get(key(work));
        const toolIds=new Set(volumes.toolVolumes.map(v=>v.geometryId)),workIds=new Set(volumes.workVolumes.map(v=>v.geometryId));
        const tests=[];
        for(const ts of tool.shapes)for(const ws of work.shapes){
          if(toolIds.has(ts.geometryId)&&workIds.has(ws.geometryId))continue;
          const x=envelope({...tool,shapes:[ts]},{...toolEnd,shapes:(toolEnd?.shapes??[]).filter(s=>s.geometryId===ts.geometryId)});
          const y=envelope({...work,shapes:[ws]},{...workEnd,shapes:(workEnd?.shapes??[]).filter(s=>s.geometryId===ws.geometryId)});
          tests.push(Boolean(x&&y&&x.every(u=>y.every(v=>boundsSeparated(u,v)))));
        }
        if(tests.every(Boolean))otherContacts='separated_by_bounds';
      }
      candidates.push({a:pair.a,b:pair.b,initialStatus:pair.status,reason:'cutting_interface',otherContacts});continue;
    }
    const x=envelope(maps[0].get(a),maps[1].get(a)),y=envelope(maps[0].get(b),maps[1].get(b));
    // Bounds are valid throughout the one-stage fixed-orientation linear motion.
    if(x&&y&&x.every(u=>y.every(v=>boundsSeparated(u,v))))continue;
    // Fixed relative poses preserve a reliable initial separation.
    const ca=model.components.get(pair.a.componentId),cb=model.components.get(pair.b.componentId);
    if(x&&y&&ca&&cb&&pair.a.bodyId!=='$belt'&&pair.b.bodyId!=='$belt'&&motion.isMovingBody(ca,pair.a.bodyId)===motion.isMovingBody(cb,pair.b.bodyId)&&excludesContact(pair.status))continue;
    candidates.push({a:pair.a,b:pair.b,initialStatus:pair.status,reason:!x||!y?'bounds_unavailable':'swept_bounds_intersect'});
  }
  return {status:'unknown',reason:'contact_loads_and_body_capacity_unverified',interval,candidates,connectedPairs,issues};
}

// Compare explicitly identified contact-shape pairs with the complete list
// of non-separated pairs on each fixed candidate-path connection. This is a
// geometry inventory; mapping does not imply force transfer or capacity.
export function auditFixedSupportContactBindings(args) {
  const {fixture}=args,intervalAudit=auditFixedSupportIntervalContacts(args);
  const issues=[],mapped=[];
  if(intervalAudit.interval.status!=='path_invariant')return {status:'unknown',mapping:'unknown',reason:intervalAudit.reason,issues,mapped,intervalAudit};
  const bindings=fixture.draft_notes?.support_contact_bindings;
  if(!Array.isArray(bindings))return {status:'unknown',mapping:'unknown',reason:'contact_bindings_missing',issues,mapped,intervalAudit};
  const seen=new Set();
  for(const b of bindings){
    if(!b||typeof b.connection_id!=='string'||typeof b.a_geometry_id!=='string'||typeof b.b_geometry_id!=='string'||typeof b.role!=='string'||!b.role){issues.push({reason:'contact_binding_invalid'});continue;}
    const id=JSON.stringify([b.connection_id,b.a_geometry_id,b.b_geometry_id]);if(seen.has(id))issues.push({reason:'contact_binding_duplicate',connectionId:b.connection_id});seen.add(id);
  }
  for(const edgeId of intervalAudit.interval.edges){
    const parts=JSON.parse(edgeId);if(parts[0]!=='connection') {issues.push({reason:'non_connection_path_edge_unmapped',edgeId});continue;}
    const id=parts[1],conn=fixture.connections.find(c=>c.id===id),pairs=intervalAudit.connectedPairs.filter(p=>p.edgeIds.includes(edgeId));
    if(!conn||pairs.length!==1){issues.push({reason:'connection_geometry_unavailable',connectionId:id});continue;}
    const pair=pairs[0],reverse=pair.a.componentId===conn.b.component_id&&pair.b.componentId===conn.a.component_id;
    if(!(pair.a.componentId===conn.a.component_id&&pair.b.componentId===conn.b.component_id)&&!reverse){issues.push({reason:'connection_endpoints_mismatch',connectionId:id});continue;}
    if(pair.intervalStatus!=='fixed_relative_pose'||pair.a.quality!=='exact'||pair.b.quality!=='exact'){issues.push({reason:'connection_contact_unverified',connectionId:id});continue;}
    if(pair.initialStatus!=='contact')issues.push({reason:'connection_contact_unverified',connectionId:id});
    const actual=pair.shapePairs.map(p=>({a:reverse?p.b:p.a,b:reverse?p.a:p.b,result:p.result})),expected=bindings.filter(b=>b?.connection_id===id);
    for(const p of actual){
      const matches=expected.filter(b=>b.a_geometry_id===p.a&&b.b_geometry_id===p.b);
      if(matches.length!==1||p.result!=='contact')issues.push({reason:matches.length===0?'unmapped_contact':'contact_not_verified',connectionId:id,a:p.a,b:p.b,result:p.result});
      else mapped.push({connectionId:id,a:p.a,b:p.b,role:matches[0].role});
    }
    for(const b of expected)if(!actual.some(p=>p.a===b.a_geometry_id&&p.b===b.b_geometry_id&&p.result==='contact'))issues.push({reason:'declared_contact_missing',connectionId:id,a:b.a_geometry_id,b:b.b_geometry_id});
  }
  return {status:'unknown',mapping:issues.length?'unknown':'complete',reason:'contact_forces_capacity_and_other_paths_unverified',issues,mapped,intervalAudit};
}
