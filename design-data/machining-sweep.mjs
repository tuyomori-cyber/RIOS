import {collectWorldCollisionGeometry,classifyGeometryPair} from './collision.mjs';
import {validateConnections} from './connections.mjs';
import {buildBeltCollisionEnvelope} from './belt-geometry.mjs';

const EPS=1e-7;
const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0);
const sub=(a,b)=>a.map((x,i)=>x-b[i]);
const norm=a=>Math.hypot(...a);
const scale=(a,n)=>a.map(x=>x*n);
const near=(a,b)=>Math.abs(a-b)<EPS;
const parallel=(a,b)=>near(Math.abs(dot(a,b)),1);

// Only cylinders whose end coincides with the declared tip and machining face
// can describe this prototype's straight cylindrical cutting region.
export function findCuttingVolumes(contact) {
  const {drill,work}=contact, tip=drill.geometry.shape.position_mm, dir=drill.feature.cutting_direction;
  const face=work.geometry.shape, normal=face.normal;
  const aligned=(axis,point,center)=>{const d=sub(point,center),along=dot(d,axis);return norm(sub(d,scale(axis,along)))<EPS;};
  const tool=drill.def.geometry.filter(g=>g.body_id===drill.feature.body_id&&g.purpose.includes('collision')&&g.shape.type==='cylinder').filter(g=>{
    const s=g.shape, tipDelta=sub(tip,s.center_mm);
    return parallel(s.axis,dir)&&aligned(s.axis,tip,s.center_mm)&&near(dot(tipDelta,dir),s.length_mm/2)&&near(s.outer_radius_mm,drill.feature.diameter_mm/2)&&near(s.inner_radius_mm,0);
  });
  const stock=work.def.geometry.filter(g=>g.body_id===work.feature.body_id&&g.purpose.includes('collision')&&g.shape.type==='cylinder').filter(g=>{
    const s=g.shape, faceDelta=sub(face.center_mm,s.center_mm);
    return parallel(s.axis,normal)&&aligned(s.axis,face.center_mm,s.center_mm)&&near(dot(faceDelta,normal),s.length_mm/2)&&near(s.outer_radius_mm,face.diameter_mm/2)&&near(s.length_mm,work.feature.thickness_mm)&&near(s.inner_radius_mm,0);
  });
  if(tool.length!==1||stock.length!==1)return null;
  const toolVolumes=drill.def.geometry.filter(g=>g.body_id===drill.feature.body_id&&g.purpose.includes('collision')&&g.shape.type==='cylinder').filter(g=>{
    const s=g.shape;return parallel(s.axis,dir)&&aligned(s.axis,tip,s.center_mm)&&s.outer_radius_mm<=drill.feature.diameter_mm/2+EPS&&dot(sub(s.center_mm,tip),dir)+s.length_mm/2<=EPS;
  }).map(g=>({componentId:drill.c.id,bodyId:g.body_id,geometryId:g.id}));
  // No permitted workpiece cylinder may extend in front of the entry plane;
  // combined with the tool's leading edge this bounds the whole interval.
  const workVolumes=work.def.geometry.filter(g=>g.body_id===work.feature.body_id&&g.purpose.includes('collision')&&g.shape.type==='cylinder'&&parallel(g.shape.axis,normal)&&-dot(sub(g.shape.center_mm,face.center_mm),normal)-g.shape.length_mm/2>=-EPS).map(g=>({componentId:work.c.id,bodyId:g.body_id,geometryId:g.id}));
  return {toolVolumes,workVolumes,workComponentId:work.c.id,workBodyId:work.feature.body_id,faceCenter:face.center_mm,direction:contact.direction,diameterMm:drill.feature.diameter_mm};
}

function bounds(shape) {
  if(!shape.center||!['box','cylinder'].includes(shape.type))return null;
  const r=[0,1,2].map(i=>shape.type==='box'?shape.axes.reduce((s,a,j)=>s+Math.abs(a[i])*shape.half[j],0):Math.abs(shape.axis[i])*shape.halfLength+shape.outer*Math.sqrt(Math.max(0,1-shape.axis[i]**2)));
  return {min:shape.center.map((x,i)=>x-r[i]),max:shape.center.map((x,i)=>x+r[i])};
}
function swept(a,b){const x=bounds(a),y=bounds(b);if(!x||!y)return null;return {min:x.min.map((v,i)=>Math.min(v,y.min[i])),max:x.max.map((v,i)=>Math.max(v,y.max[i]))};}
const disjoint=(a,b)=>a.min.some((v,i)=>v>b.max[i]+EPS||b.min[i]>a.max[i]+EPS);
// A single fixed box axis that separates the projected interiors at both ends
// separates them throughout linear relative translation. Equality is contact.
function boxesNonoverlapDuringTranslation(a0,a1,b0,b1){
  if(a0.type!=='box'||b0.type!=='box')return false;
  const d0=sub(b0.center,a0.center),d1=sub(b1.center,a1.center);
  return [...a0.axes,...b0.axes].some(axis=>{
    const radius=a0.axes.reduce((s,v,i)=>s+Math.abs(dot(axis,v))*a0.half[i],0)+b0.axes.reduce((s,v,i)=>s+Math.abs(dot(axis,v))*b0.half[i],0);
    const x=dot(d0,axis),y=dot(d1,axis);
    return (x>=radius&&y>=radius)||(x<=-radius&&y<=-radius);
  });
}
const key=s=>JSON.stringify([s.componentId,s.bodyId,s.geometryId]);
const matches=(s,r)=>s.componentId===r.componentId&&s.bodyId===r.bodyId&&s.geometryId===r.geometryId;
function gather(model,fixture,pose){
  const connection=validateConnections(fixture.connections,model.components,model.defs,pose);
  const collected=collectWorldCollisionGeometry(model.components,model.defs,pose), shapes=[], issues=[];
  for(const body of collected.bodies){if(!body.shapes.length)issues.push('missing_geometry');for(const shape of body.shapes)shapes.push({...shape,quality:body.quality});}
  for(const {componentId} of collected.nonRigid){const c=model.components.get(componentId),result=buildBeltCollisionEnvelope(c,model.defs.get(c.definition_id),connection,model.defs);if(!result.body)issues.push(result.reason);else for(const shape of result.body.shapes)shapes.push({...shape,quality:result.body.quality});}
  return {shapes,issues};
}

// The sampled solid overlap is conclusive only for exact/guaranteed solids.
// Swept outer AABBs can prove separation, never continuous collision freedom
// when they overlap. Changing shape orientation/deformation is unverified.
export function diagnoseMachiningSweep({model,fixture,motion,startPosition,endPosition,cuttingVolumes,startDepth,endDepth}) {
  const positions=[startPosition,(startPosition+endPosition)/2,endPosition],frames=positions.map(q=>gather(model,fixture,motion.poseAt(q)));
  const maps=frames.map(f=>new Map(f.shapes.map(s=>[key(s),s]))), first=frames[0].shapes, collisions=[], unknown=[], cutting=[];
  for(const f of frames)for(const reason of f.issues)unknown.push({reason});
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
    if(aa.some(x=>!x.center)||bb.some(x=>!x.center)){unknown.push({reason:'unsupported_shape',a:key(a),b:key(b)});continue;}
    const sameShape=(x,y)=>x.type===y.type&&JSON.stringify({...x,center:null})===JSON.stringify({...y,center:null});
    if(!sameShape(aa[0],aa[1])||!sameShape(aa[0],aa[2])||!sameShape(bb[0],bb[1])||!sameShape(bb[0],bb[2])||norm(sub(aa[1].center,aa[0].center.map((v,i)=>(v+aa[2].center[i])/2)))>EPS||norm(sub(bb[1].center,bb[0].center.map((v,i)=>(v+bb[2].center[i])/2)))>EPS){unknown.push({reason:'nonlinear_or_deforming_geometry',a:key(a),b:key(b)});continue;}
    const aBounds=swept(aa[0],aa[2]),bBounds=swept(bb[0],bb[2]);
    if(!aBounds||!bBounds){unknown.push({reason:'unsupported_shape',a:key(a),b:key(b)});continue;}
    if(disjoint(aBounds,bBounds))continue;
    if(boxesNonoverlapDuringTranslation(aa[0],aa[2],bb[0],bb[2]))continue;
    const da=sub(aa[2].center,aa[0].center),db=sub(bb[2].center,bb[0].center);
    // When the relative translation is zero and sampled geometry is unchanged,
    // the existing static result holds throughout the interval.
    if(norm(sub(da,db))<EPS&&sameShape(aa[0],aa[2])&&sameShape(bb[0],bb[2])&&results.every(r=>r==='separated'||r==='contact'))continue;
    unknown.push({reason:'swept_bounds_overlap',a:key(a),b:key(b)});
  }
  return {status:collisions.length?'overlap':unknown.length?'unknown':'clear',collisions,unknown,cutting};
}
