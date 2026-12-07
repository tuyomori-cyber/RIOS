// Geometry-only operations. Samples must belong to the supplied motion/model;
// the caller is responsible for collecting the corresponding shapes.
import {isVerifiedFeedMotion} from './equipment-motion.mjs';
const EPS=1e-7;
const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0);
const sub=(a,b)=>a.map((x,i)=>x-b[i]);
const norm=a=>Math.hypot(...a);
export function shapeBounds(shape){
  if(!shape?.center||!['box','cylinder'].includes(shape.type))return null;
  const r=[0,1,2].map(i=>shape.type==='box'?shape.axes.reduce((s,a,j)=>s+Math.abs(a[i])*shape.half[j],0):Math.abs(shape.axis[i])*shape.halfLength+shape.outer*Math.sqrt(Math.max(0,1-shape.axis[i]**2)));
  return {min:shape.center.map((x,i)=>x-r[i]),max:shape.center.map((x,i)=>x+r[i])};
}
export function sweptShapeBounds(a,b){const x=shapeBounds(a),y=shapeBounds(b);if(!x||!y)return null;return {min:x.min.map((v,i)=>Math.min(v,y.min[i])),max:x.max.map((v,i)=>Math.max(v,y.max[i]))};}
export const boundsSeparated=(a,b)=>a.min.some((v,i)=>v>b.max[i]+EPS||b.min[i]>a.max[i]+EPS);
const sameShape=(x,y)=>x.type===y.type&&JSON.stringify({...x,center:null})===JSON.stringify({...y,center:null});
function boxesNonoverlap(a0,a1,b0,b1){
  if(a0.type!=='box'||b0.type!=='box')return false;
  const d0=sub(b0.center,a0.center),d1=sub(b1.center,a1.center);
  return [...a0.axes,...b0.axes].some(axis=>{
    const radius=a0.axes.reduce((s,v,i)=>s+Math.abs(dot(axis,v))*a0.half[i],0)+b0.axes.reduce((s,v,i)=>s+Math.abs(dot(axis,v))*b0.half[i],0);
    const x=dot(d0,axis),y=dot(d1,axis);return (x>=radius&&y>=radius)||(x<=-radius&&y<=-radius);
  });
}
export function classifyLinearTranslationPair(aa,bb,results,{motion,model,startPosition,endPosition}={}){
  if(!isVerifiedFeedMotion(motion,model))return {status:'unknown',reason:'continuous_motion_unverified'};
  if(![startPosition,endPosition].every(Number.isFinite)||[startPosition,endPosition].some(q=>q<motion.range[0]-1e-8||q>motion.range[1]+1e-8))return {status:'unknown',reason:'motion_interval_invalid'};
  if(aa.some(x=>!x.center)||bb.some(x=>!x.center))return {status:'unknown',reason:'unsupported_shape'};
  if(!sameShape(aa[0],aa[1])||!sameShape(aa[0],aa[2])||!sameShape(bb[0],bb[1])||!sameShape(bb[0],bb[2])||norm(sub(aa[1].center,aa[0].center.map((v,i)=>(v+aa[2].center[i])/2)))>EPS||norm(sub(bb[1].center,bb[0].center.map((v,i)=>(v+bb[2].center[i])/2)))>EPS)return {status:'unknown',reason:'nonlinear_or_deforming_geometry'};
  const a=sweptShapeBounds(aa[0],aa[2]),b=sweptShapeBounds(bb[0],bb[2]);
  if(!a||!b)return {status:'unknown',reason:'unsupported_shape'};
  if(boundsSeparated(a,b))return {status:'separated',method:'swept_bounds'};
  if(boxesNonoverlap(aa[0],aa[2],bb[0],bb[2]))return {status:'nonoverlap',method:'box_projection'};
  const da=sub(aa[2].center,aa[0].center),db=sub(bb[2].center,bb[0].center);
  if(norm(sub(da,db))<EPS&&results.every(r=>r==='separated'||r==='contact'))return {status:results.every(r=>r==='separated')?'separated':'nonoverlap',method:'fixed_relative_pose'};
  return {status:'unknown',reason:'swept_bounds_overlap'};
}
