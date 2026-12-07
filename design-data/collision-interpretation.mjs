// Static solid interpretation only. Contact is not automatically a load path
// and machining overlap is judged by a separate policy.
export function interpretStaticShapePairs(a,b,shapePairs){
  const provenOverlap=shapePairs.some(p=>p.result==='overlap'&&(a.quality==='exact'||a.shapes.find(x=>x.geometryId===p.a)?.guaranteed_solid)&&(b.quality==='exact'||b.shapes.find(x=>x.geometryId===p.b)?.guaranteed_solid));
  const results=shapePairs.map(p=>p.result),exact=a.quality==='exact'&&b.quality==='exact';
  const bounded=['exact','outer_bound'].includes(a.quality)&&['exact','outer_bound'].includes(b.quality),reasons=[];
  if(!a.shapes.length||!b.shapes.length)reasons.push('missing_geometry');
  if(results.includes('unknown'))reasons.push('unsupported_shape_pair');
  if(a.quality==='approximate'||b.quality==='approximate')reasons.push('approximate_geometry');
  let status='unknown';
  if(provenOverlap)status='overlap';
  else if(!reasons.length&&results.every(r=>r==='separated'))status='separated';
  else if(!reasons.length&&exact&&results.includes('contact')&&!results.includes('overlap'))status='contact';
  else if(!reasons.length&&bounded&&results.every(r=>r==='contact'||r==='separated'))status='nonoverlap';
  else if(!reasons.length)reasons.push('outer_bound_not_separated');
  return {status,reasons};
}

// Collision clearance allows contact; exclusion of support contact does not.
export const excludesCollision=relation=>relation==='separated'||relation==='nonoverlap';
export const excludesContact=relation=>relation==='separated';
