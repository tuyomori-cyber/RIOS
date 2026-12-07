// The permitted material-removal region is machining policy, not a generic
// collision exception. Only this limited straight cylindrical cut is modeled.
const EPS=1e-7;
const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0);
const sub=(a,b)=>a.map((x,i)=>x-b[i]);
const scale=(a,n)=>a.map(x=>x*n);
const norm=a=>Math.hypot(...a);
const near=(a,b)=>Math.abs(a-b)<EPS;
const parallel=(a,b)=>near(Math.abs(dot(a,b)),1);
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
  const workVolumes=work.def.geometry.filter(g=>g.body_id===work.feature.body_id&&g.purpose.includes('collision')&&g.shape.type==='cylinder'&&parallel(g.shape.axis,normal)&&-dot(sub(g.shape.center_mm,face.center_mm),normal)-g.shape.length_mm/2>=-EPS).map(g=>({componentId:work.c.id,bodyId:g.body_id,geometryId:g.id}));
  return {toolVolumes,workVolumes,workComponentId:work.c.id,workBodyId:work.feature.body_id,faceCenter:face.center_mm,direction:contact.direction,diameterMm:drill.feature.diameter_mm};
}
