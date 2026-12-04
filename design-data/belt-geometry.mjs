import {portKey} from './identifiers.mjs';

const EPS=1e-8;
const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0);
const add=(a,b)=>a.map((x,i)=>x+b[i]);
const sub=(a,b)=>a.map((x,i)=>x-b[i]);
const scale=(a,s)=>a.map(x=>x*s);
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const norm=a=>Math.hypot(...a);

// 開きベルトの外包：接線側の2直線帯と両プーリー外周の完全な環。
// 環の一部だけが実際の巻掛けだが、完全な環はその安全側の外包である。
export function buildBeltCollisionEnvelope(component,def,connection,defs) {
  const features=def.features.filter(f=>f.type==='open_belt');
  if (features.length!==1) return {reason:'belt_feature_unavailable'};
  const f=features[0], width=f.collision_width_mm, thickness=f.collision_thickness_mm;
  if (!Number.isFinite(width)||width<=0||!Number.isFinite(thickness)||thickness<=0) return {reason:'belt_collision_dimensions_unavailable'};
  if (!connection || !Array.isArray(f.end_port_ids) || f.end_port_ids.length!==2) return {reason:'belt_connections_unavailable'};
  const ends=f.end_port_ids.map(id=>connection.links.get(portKey(component.id,id)));
  if (ends.some(e=>!e?.position || !e.axis)) return {reason:'belt_end_unconnected'};
  const wheels=ends.map(e=>defs.get(e.c.definition_id).features.find(x=>x.type==='pulley' && x.port_id===e.p.id && x.body_id===e.p.body_id));
  if (wheels.some(w=>!w || !Number.isFinite(w.diameter_mm) || w.diameter_mm<=0)) return {reason:'belt_pulley_geometry_unavailable'};
  const axis=ends[0].axis, otherAxis=ends[1].axis, delta=sub(ends[1].position,ends[0].position), dist=norm(delta);
  const [r0,r1]=wheels.map(w=>w.diameter_mm/2);
  if (norm(cross(axis,otherAxis))>EPS || Math.abs(dot(delta,axis))>EPS || dist<=Math.abs(r0-r1)+EPS) return {reason:'belt_geometry_invalid'};
  const u=scale(delta,1/dist), v=cross(axis,u), k=(r0-r1)/dist, h=Math.sqrt(1-k*k), shapes=[];
  const base={componentId:component.id,bodyId:'$belt'};
  for (const [i,e] of ends.entries()) shapes.push({...base,geometryId:`wrap_bound_${i}`,type:'cylinder',center:e.position,axis,halfLength:width/2,inner:i?r1:r0,outer:(i?r1:r0)+thickness});
  for (const sign of [-1,1]) {
    const out=add(scale(u,k),scale(v,sign*h));
    const a=add(ends[0].position,scale(out,r0)), b=add(ends[1].position,scale(out,r1)), line=sub(b,a), length=norm(line);
    shapes.push({...base,geometryId:`span_${sign}`,type:'box',center:add(scale(add(a,b),0.5),scale(out,thickness/2)),axes:[scale(line,1/length),out,axis],half:[length/2,thickness/2,width/2],guaranteed_solid:true});
  }
  return {body:{componentId:component.id,bodyId:'$belt',quality:'outer_bound',shapes}};
}
