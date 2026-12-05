// ドリル先端と円形加工面の初期接触。単位・許容差は既存試作に従う。
const EPS = 1e-8;
const vector = v => Array.isArray(v) && v.length === 3 && v.every(Number.isFinite);
const add = (a,b) => a.map((x,i) => x+b[i]);
const sub = (a,b) => a.map((x,i) => x-b[i]);
const scale = (a,n) => a.map(x => x*n);
const dot = (a,b) => a.reduce((s,x,i) => s+x*b[i],0);
const norm = a => Math.hypot(...a);
const mat = (m,v) => m.map(row => dot(row,v));

export function resolveCuttingContact({components,defs,bodyPose,tool,workpiece,point,depthMm=0}) {
  const findFeature = (ref,type) => {
    const c = components.get(ref?.componentId), def = c && defs.get(c.definition_id);
    const feature = def?.features.find(f => f.id === ref.featureId && f.type === type);
    if (!feature || !def.bodies.some(b => b.id === feature.body_id)) throw Error(`${type}: 部品または機能参照不正`);
    const geometry = def.geometry.find(g => g.id === feature.contact_geometry_id && g.body_id === feature.body_id && g.purpose.includes('contact'));
    if (!geometry) throw Error(`${type}: 接触形状参照不正`);
    return {c,def,feature,geometry,pose:bodyPose(c,feature.body_id)};
  };
  const drill = findFeature(tool,'drill'), work = findFeature(workpiece,'workpiece');
  if (drill.c.id === work.c.id && drill.feature.body_id === work.feature.body_id) throw Error('工具と加工対象は別剛体が必要');
  const tip = drill.geometry.shape, surface = work.geometry.shape;
  if (tip.type !== 'point' || surface.type !== 'disk' || !vector(tip.position_mm) || !vector(surface.center_mm) || !vector(surface.normal) || Math.abs(norm(surface.normal)-1)>EPS || !vector(drill.feature.cutting_direction) || Math.abs(norm(drill.feature.cutting_direction)-1)>EPS || !Number.isFinite(surface.diameter_mm) || !Number.isFinite(drill.feature.diameter_mm) || drill.feature.diameter_mm <= 0 || surface.diameter_mm < drill.feature.diameter_mm) throw Error('加工接触形状不正');
  const tipPoint = add(drill.pose.position,mat(drill.pose.orientation,tip.position_mm));
  const center = add(work.pose.position,mat(work.pose.orientation,surface.center_mm));
  const normal = mat(work.pose.orientation,surface.normal), direction = mat(drill.pose.orientation,drill.feature.cutting_direction);
  if (point !== undefined && (!vector(point) || norm(sub(point,tipPoint)) > EPS)) throw Error('加工点が接触条件を満たさない');
  const relative = sub(tipPoint,center), height = dot(relative,normal);
  if (!Number.isFinite(depthMm) || depthMm<0 || depthMm>work.feature.thickness_mm+EPS) throw Error('加工深さ不正');
  if (Math.abs(height+depthMm)>EPS || norm(sub(relative,scale(normal,height))) > (surface.diameter_mm-drill.feature.diameter_mm)/2+EPS) throw Error('加工面の範囲外');
  if (Math.abs(dot(normal,direction)+1)>EPS) throw Error('切削方向が不適合');
  return {drill,work,point:tipPoint,normal,direction};
}
