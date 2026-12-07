import {classifyGeometryPair} from './collision.mjs';
import {validateConnections} from './connections.mjs';
import {collectCollisionSnapshot} from './collision-snapshot.mjs';
import {isVerifiedFeedMotion} from './equipment-motion.mjs';
import {resolveCuttingContact} from './cutting-contact.mjs';
import {classifyLinearTranslationPair} from './collision-interval.mjs';
import {portKey} from './identifiers.mjs';
import {excludesCollision} from './collision-interpretation.mjs';
import {findCuttingVolumes} from './cutting-volumes.mjs';
export {findCuttingVolumes} from './cutting-volumes.mjs';

const EPS=1e-7;
const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0);
const sub=(a,b)=>a.map((x,i)=>x-b[i]);
const norm=a=>Math.hypot(...a);
const key=s=>JSON.stringify([s.componentId,s.bodyId,s.geometryId]);
const matches=(s,r)=>s.componentId===r.componentId&&s.bodyId===r.bodyId&&s.geometryId===r.geometryId;
function gather(model,fixture,pose){
  const connection=validateConnections(fixture.connections,model.components,model.defs,pose);
  const snapshot=collectCollisionSnapshot({components:model.components,defs:model.defs,bodyPose:pose,connection});
  return {shapes:snapshot.bodies.flatMap(body=>body.shapes.map(shape=>({...shape,quality:body.quality}))),issues:snapshot.issues};
}

// The sampled solid overlap is conclusive only for exact/guaranteed solids.
// Swept outer AABBs can prove separation, never continuous collision freedom
// when they overlap. Changing shape orientation/deformation is unverified.
export function diagnoseMachiningSweep({model,fixture,motion,startPosition,endPosition,cuttingVolumes,startDepth,endDepth,includeProofs=false}) {
  const unresolved=reason=>({status:'unknown',collisions:[],unknown:[{reason}],cutting:[],...(includeProofs?{proofs:[]}:{})});
  if(!isVerifiedFeedMotion(motion,model))return unresolved('continuous_motion_unverified');
  if(![startPosition,endPosition,startDepth,endDepth].every(Number.isFinite)||startDepth<0||endDepth<startDepth)throw Error('加工掃引の区間不正');
  // Validate endpoints and any supplied cutting-volume contract against this
  // model. A forged/stale cutting region must not suppress an overlap.
  const poses=[motion.poseAt(startPosition),motion.poseAt(endPosition)];
  const topology=c=>JSON.stringify({fixed:c.fixedConnections.map(x=>({id:x.id,bodies:x.bodies})).sort((a,b)=>a.id.localeCompare(b.id)),belts:[...c.links].map(([k,e])=>[k,e.c.id,e.p.id]).sort((a,b)=>a[0].localeCompare(b[0]))});
  let connections;
  try { connections=poses.map(p=>validateConnections(fixture.connections,model.components,model.defs,p)); }
  catch { return unresolved('motion_connections_unverified'); }
  if(connections.some(c=>topology(c)!==topology(model.connection)))return unresolved('motion_connections_changed');
  for(const component of model.components.values()){
    const def=model.defs.get(component.definition_id);if(def.bodies.length)continue;
    for(const belt of def.features.filter(f=>f.type==='open_belt')){
      if(!Array.isArray(belt.end_port_ids)||belt.end_port_ids.length!==2)return unresolved('belt_motion_unverified');
      const ends=belt.end_port_ids.map(id=>connections[0].links.get(portKey(component.id,id)));
      if(ends.some(e=>!e)||motion.isMovingBody(ends[0].c,ends[0].p.body_id)!==motion.isMovingBody(ends[1].c,ends[1].p.body_id))return unresolved('belt_motion_unverified');
    }
  }
  if(cuttingVolumes){
    const r=fixture.machining,tool={componentId:r.tool_component,featureId:r.tool_feature},workpiece={componentId:r.workpiece_component,featureId:r.workpiece_feature};
    let contact;
    try {
      contact=resolveCuttingContact({...model,bodyPose:poses[0],tool,workpiece,depthMm:startDepth});
      resolveCuttingContact({...model,bodyPose:poses[1],tool,workpiece,depthMm:endDepth});
    } catch { return unresolved('cutting_depth_or_contact_unverified'); }
    if(JSON.stringify(findCuttingVolumes(contact))!==JSON.stringify(cuttingVolumes))return unresolved('cutting_volume_contract_mismatch');
  }
  const positions=[startPosition,(startPosition+endPosition)/2,endPosition],frames=positions.map(q=>gather(model,fixture,motion.poseAt(q)));
  const maps=frames.map(f=>new Map(f.shapes.map(s=>[key(s),s]))), first=frames[0].shapes, collisions=[], unknown=[], cutting=[],proofs=[];
  for(const f of frames)unknown.push(...f.issues);
  if(maps.some(m=>m.size!==maps[0].size||[...maps[0].keys()].some(k=>!m.has(k))))unknown.push({reason:'shape_topology_changed'});
  for(let i=0;i<first.length;i++)for(let j=i+1;j<first.length;j++){
    const a=first[i],b=first[j];if(a.componentId===b.componentId&&a.bodyId===b.bodyId)continue;
    const aa=maps.map(m=>m.get(key(a))),bb=maps.map(m=>m.get(key(b)));if(aa.some(x=>!x)||bb.some(x=>!x))continue;
    const toolSide=cuttingVolumes?.toolVolumes.some(r=>matches(a,r))?aa:cuttingVolumes?.toolVolumes.some(r=>matches(b,r))?bb:null;
    const stockSide=toolSide===aa&&cuttingVolumes?.workVolumes.some(r=>matches(b,r))?bb:toolSide===bb&&cuttingVolumes?.workVolumes.some(r=>matches(a,r))?aa:null;
    const cut=toolSide&&stockSide&&startDepth>=-EPS&&endDepth>=startDepth-EPS&&positions.every((q,k)=>{
      const c=model.components.get(cuttingVolumes.workComponentId),pose=motion.poseAt(q)(c,cuttingVolumes.workBodyId),face=pose.position.map((v,i)=>v+dot(pose.orientation[i],cuttingVolumes.faceCenter)),axis=cuttingVolumes.direction,depth=startDepth+(endDepth-startDepth)*k/2;
      const interval=s=>{const center=dot(sub(s.center,face),axis);return [center-s.halfLength,center+s.halfLength];};
      const t=interval(toolSide[k]),w=interval(stockSide[k]),lo=Math.max(t[0],w[0]),hi=Math.min(t[1],w[1]);
      return hi<=lo+EPS||(lo>=-EPS&&hi<=depth+EPS);
    });
    if(cut){
      if(a.quality==='exact'&&b.quality==='exact')cutting.push({a:key(a),b:key(b),depthMm:endDepth});
      else unknown.push({reason:'cutting_geometry_approximate',a:key(a),b:key(b)});
      continue;
    }
    const results=aa.map((x,k)=>classifyGeometryPair(x,bb[k]));
    const refs=fixture.machining;
    if(!cuttingVolumes&&((a.componentId===refs.tool_component&&b.componentId===refs.workpiece_component)||(b.componentId===refs.tool_component&&a.componentId===refs.workpiece_component))&&results.some(r=>r==='overlap'||r==='unknown')){unknown.push({reason:'cutting_volume_unverified',a:key(a),b:key(b)});continue;}
    const certain=results.some((result,k)=>result==='overlap'&&(aa[k].quality==='exact'||aa[k].guaranteed_solid)&&(bb[k].quality==='exact'||bb[k].guaranteed_solid));
    if(certain){collisions.push({a:key(a),b:key(b)});continue;}
    if(aa.some(x=>x.quality==='approximate')||bb.some(x=>x.quality==='approximate')){unknown.push({reason:'approximate_geometry',a:key(a),b:key(b)});continue;}
    const interval=classifyLinearTranslationPair(aa,bb,results,{motion,model,startPosition,endPosition});
    if(!excludesCollision(interval.status))unknown.push({reason:interval.reason,a:key(a),b:key(b)});
    else if(includeProofs)proofs.push({a:key(a),b:key(b),status:interval.status,method:interval.method,startPosition,endPosition,qualityA:a.quality,qualityB:b.quality});
  }
  return {status:collisions.length?'overlap':unknown.length?'unknown':'clear',collisions,unknown,cutting,...(includeProofs?{proofs}: {})};
}
