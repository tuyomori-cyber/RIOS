// 初期姿勢の干渉検査。未対応の組合せは clear と区別する。
const EPS = 1e-8;
const dot = (a,b) => a.reduce((s,v,i) => s+v*b[i],0);
const sub = (a,b) => a.map((v,i) => v-b[i]);
const cross = (a,b) => [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const norm = a => Math.sqrt(dot(a,a));
const add = (a,b) => a.map((v,i) => v+b[i]);
const mat = (m,v) => m.map(row => dot(row,v));
const vec = v => Array.isArray(v) && v.length === 3 && v.every(Number.isFinite);
const axis = (m,i) => m.map(row => row[i]);

// 精度は単一形状ではなく、その剛体の干渉体積（全形状の和集合）に付ける。
export function validateCollisionGeometry(def) {
  const bodyIds = new Set(def.bodies.map(b => b.id)), ids = new Set();
  for (const g of def.geometry) {
    if (typeof g.id !== 'string' || !g.id || ids.has(g.id) || !bodyIds.has(g.body_id)) throw Error(`${def.id}: geometry IDまたは剛体参照不正`);
    ids.add(g.id);
    if (!Array.isArray(g.purpose) || !g.purpose.length || g.purpose.some(p => typeof p !== 'string') || new Set(g.purpose).size !== g.purpose.length) throw Error(`${def.id}/${g.id}: geometry用途不正`);
    if (!g.purpose.includes('collision')) continue;
    const shape = g.shape;
    if (!shape || !vec(shape.center_mm)) throw Error(`${def.id}/${g.id}: 干渉形状の中心不正`);
    if (shape.type === 'box' && (!vec(shape.size_mm) || shape.size_mm.some(v => v <= 0))) throw Error(`${def.id}/${g.id}: 直方体寸法不正`);
    if (shape.type === 'cylinder' && (!vec(shape.axis) || Math.abs(norm(shape.axis)-1)>EPS || !Number.isFinite(shape.length_mm) || shape.length_mm<=0 || !Number.isFinite(shape.outer_radius_mm) || shape.outer_radius_mm<=0 || !Number.isFinite(shape.inner_radius_mm) || shape.inner_radius_mm<0 || shape.inner_radius_mm>=shape.outer_radius_mm)) throw Error(`${def.id}/${g.id}: 円柱寸法または軸不正`);
  }
  for (const body of def.bodies) {
    const hasShapes = def.geometry.some(g => g.body_id === body.id && g.purpose.includes('collision'));
    if (hasShapes && !['exact','outer_bound','approximate'].includes(body.collision_quality)) throw Error(`${def.id}/${body.id}: 干渉形状の精度不正`);
    if (!hasShapes && body.collision_quality !== undefined) throw Error(`${def.id}/${body.id}: 干渉形状なしに精度指定`);
  }
}

function boxPair(a,b) {
  const axes = [...a.axes,...b.axes];
  for (const x of a.axes) for (const y of b.axes) axes.push(cross(x,y));
  const delta = sub(b.center,a.center); let contact = false;
  for (const candidate of axes) {
    const n = norm(candidate); if (n < EPS) continue;
    const v = candidate.map(x => x/n);
    const radius = box => box.axes.reduce((s,x,i) => s+box.half[i]*Math.abs(dot(x,v)),0);
    const overlap = radius(a)+radius(b)-Math.abs(dot(delta,v));
    if (overlap < -EPS) return 'separated';
    if (overlap <= EPS) contact = true;
  }
  return contact ? 'contact' : 'overlap';
}
function cylinderPair(a,b) {
  if (norm(cross(a.axis,b.axis)) > EPS) return 'unknown';
  const d = sub(b.center,a.center), along = dot(d,a.axis);
  if (norm(sub(d,a.axis.map(x => x*along))) > EPS) return 'unknown';
  const axial = a.halfLength+b.halfLength-Math.abs(along);
  const radial = Math.min(a.outer,b.outer)-Math.max(a.inner,b.inner);
  if (axial < -EPS || radial < -EPS) return 'separated';
  return axial <= EPS || radial <= EPS ? 'contact' : 'overlap';
}
// 形状はワールド姿勢に変換済みの箱または円筒。部品・接続は参照しない。
export function classifyGeometryPair(a,b) {
  if (a.type==='box' && b.type==='box') return boxPair(a,b);
  if (a.type==='cylinder' && b.type==='cylinder') return cylinderPair(a,b);
  return 'unknown';
}
export function checkCollisions(components, defs, bodyPose) {
  const shapes = [], unknown = [], collisions = [];
  for (const c of components.values()) {
    const def = defs.get(c.definition_id);
    for (const body of def.bodies) {
      const geometries = def.geometry.filter(g => g.body_id === body.id && g.purpose?.includes('collision'));
      if (!geometries.length) unknown.push(`${c.id}/${body.id}: 干渉形状なし`);
      for (const g of geometries) {
        const s = g.shape, label = `${c.id}/${body.id}/${g.id}`;
        if (!s || !vec(s.center_mm)) throw new Error(`${label}: 干渉形状の中心不正`);
        const pose = bodyPose(c, body.id), center = add(pose.position,mat(pose.orientation,s.center_mm));
        if (s.type === 'box') {
          if (!vec(s.size_mm) || s.size_mm.some(v => v <= 0)) throw new Error(`${label}: 直方体寸法不正`);
          shapes.push({label, body:`${c.id}/${body.id}`, type:'box', center, axes:[0,1,2].map(i => axis(pose.orientation,i)), half:s.size_mm.map(v => v/2)});
        } else if (s.type === 'cylinder') {
          if (!vec(s.axis) || Math.abs(norm(s.axis)-1)>EPS || !Number.isFinite(s.length_mm) || s.length_mm<=0 || !Number.isFinite(s.outer_radius_mm) || s.outer_radius_mm<=0 || !Number.isFinite(s.inner_radius_mm) || s.inner_radius_mm<0 || s.inner_radius_mm>=s.outer_radius_mm) throw new Error(`${label}: 円柱寸法または軸不正`);
          shapes.push({label, body:`${c.id}/${body.id}`, type:'cylinder', center, axis:mat(pose.orientation,s.axis), halfLength:s.length_mm/2, outer:s.outer_radius_mm, inner:s.inner_radius_mm});
        } else unknown.push(`${label}: 未対応形状`);
      }
    }
  }
  for (let i=0;i<shapes.length;i++) for (let j=i+1;j<shapes.length;j++) {
    const a=shapes[i], b=shapes[j]; if (a.body===b.body) continue;
    const result = classifyGeometryPair(a,b);
    if (result==='overlap') collisions.push([a.label,b.label]);
    if (result==='unknown') unknown.push(`${a.label} / ${b.label}: 未対応形状の組合せ`);
  }
  return {collisions, unknown};
}
