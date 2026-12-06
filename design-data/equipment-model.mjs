import {validateCollisionGeometry} from './collision.mjs';
import {validatePortDefinitions,validateConnections} from './connections.mjs';

const eps = 1e-8;
const add = (a, b) => a.map((v, i) => v + b[i]);
const sub = (a, b) => a.map((v, i) => v - b[i]);
const scale = (a, n) => a.map(v => v * n);
const dot = (a, b) => a.reduce((s, v, i) => s + v * b[i], 0);
const norm = a => Math.sqrt(dot(a, a));
const mat = (m, v) => m.map(row => dot(row, v));
const identity = [[1,0,0],[0,1,0],[0,0,1]];
const multiply = (a, b) => a.map(row => b[0].map((_, i) => row.reduce((sum, v, j) => sum + v * b[j][i], 0)));
const transpose = m => m[0].map((_, i) => m.map(row => row[i]));
const rotationValid = m => Array.isArray(m) && m.length === 3 && m.every(unit) && close(dot(m[0],m[1]),0) && close(dot(m[0],m[2]),0) && close(dot(m[1],m[2]),0) && close(dot(m[0], [m[1][1]*m[2][2]-m[1][2]*m[2][1], m[1][2]*m[2][0]-m[1][0]*m[2][2], m[1][0]*m[2][1]-m[1][1]*m[2][0]]),1);
const axisRotation = (a, q) => { const [x,y,z] = a, c = Math.cos(q), s = Math.sin(q), t = 1-c; return [[t*x*x+c,t*x*y-s*z,t*x*z+s*y],[t*x*y+s*z,t*y*y+c,t*y*z-s*x],[t*x*z-s*y,t*y*z+s*x,t*z*z+c]]; };
const vector = v => Array.isArray(v) && v.length === 3 && v.every(Number.isFinite);
const close = (a, b) => Math.abs(a - b) <= eps;
const unit = a => Array.isArray(a) && a.length === 3 && close(norm(a), 1);
const fail = message => { throw new Error(message); };

export function prepareEquipment(catalogue, fixture, materialIds) {
  if (!(materialIds instanceof Set)) fail('素材IDの検証が必要');
  if (fixture.schema_version !== '0.1.0-draft' || fixture.catalog_version !== catalogue.catalog_version) fail('バージョン不一致');
  const defs = new Map();
  for (const def of catalogue.definitions) {
    if (defs.has(def.id)) fail(`部品定義ID重複: ${def.id}`);
    defs.set(def.id, def);
    validateCollisionGeometry(def);
    const bodies = new Set(def.bodies.map(x => x.id));
    const ports = new Set(def.ports.map(x => x.id));
    const joints = new Set(def.joints.map(x => x.id));
    if (bodies.size !== def.bodies.length || ports.size !== def.ports.length || joints.size !== def.joints.length) fail(`${def.id}: ID重複`);
    if (def.bodies.length ? !bodies.has(def.root_body_id) : def.root_body_id !== null) fail(`${def.id}: root_body_id不正`);
    validatePortDefinitions(def);
    const adjustablePorts=new Set();
    for (const g of def.geometry.filter(g=>g.adjustable_grip_port_id !== undefined)) {
      const p=def.ports.find(p=>p.id===g.adjustable_grip_port_id);
      if (!p || p.kind!=='grip' || p.role!=='holder' || p.body_id!==g.body_id || g.shape?.type!=='cylinder' || !g.purpose.includes('collision') || p.diameter_range_mm[1]/2>=g.shape.outer_radius_mm || adjustablePorts.has(p.id)) fail(`${def.id}/${g.id}: 可変把持形状不正`);
      const offset=sub(g.shape.center_mm,p.position_mm??[0,0,0]), along=dot(offset,p.axis);
      if (!close(Math.abs(dot(g.shape.axis,p.axis)),1) || norm(sub(offset,scale(p.axis,along)))>eps || !close(g.shape.length_mm,p.grip_width_mm) || !close(Math.abs(along),p.grip_width_mm/2)) fail(`${def.id}/${g.id}: 可変把持形状の軸または範囲不正`);
      adjustablePorts.add(p.id);
    }
    const children = new Set();
    for (const j of def.joints) {
      if (!bodies.has(j.parent_body_id) || !bodies.has(j.child_body_id) || j.parent_body_id === j.child_body_id || children.has(j.child_body_id) || !unit(j.axis)) fail(`${def.id}/${j.id}: joint不正`);
      if (!['revolute', 'prismatic'].includes(j.type)) fail(`${def.id}/${j.id}: 未対応joint`);
      if (j.type === 'prismatic' && (!Array.isArray(j.limits_mm) || j.limits_mm.length !== 2 || !j.limits_mm.every(Number.isFinite) || j.limits_mm[0] > j.limits_mm[1])) fail(`${def.id}/${j.id}: 可動範囲不正`);
      if (j.type === 'revolute' && j.limits_rad !== undefined && (!Array.isArray(j.limits_rad) || j.limits_rad.length !== 2 || !j.limits_rad.every(Number.isFinite) || j.limits_rad[0] > j.limits_rad[1])) fail(`${def.id}/${j.id}: 回転範囲不正`);
      if (!vector(j.frame_on_parent_mm) || !vector(j.frame_on_child_mm) || !rotationValid(j.orientation_on_parent ?? identity) || !rotationValid(j.orientation_on_child ?? identity)) fail(`${def.id}/${j.id}: ジョイント座標系不正`);
      const q = j.initial_displacement ?? 0;
      if (!Number.isFinite(q) || (j.type === 'prismatic' && (q < j.limits_mm[0] || q > j.limits_mm[1])) || (j.type === 'revolute' && j.limits_rad && (q < j.limits_rad[0] || q > j.limits_rad[1]))) fail(`${def.id}/${j.id}: 初期変位不正`);
      children.add(j.child_body_id);
    }
    if (def.bodies.length && (children.has(def.root_body_id) || children.size !== def.bodies.length - 1)) fail(`${def.id}: 内部jointは根付き木である必要があります`);
    for (const b of def.bodies) {
      let id = b.id; const visited = new Set();
      while (id !== def.root_body_id) {
        if (visited.has(id)) fail(`${def.id}: 内部jointが循環`);
        visited.add(id);
        const joint = def.joints.find(j => j.child_body_id === id);
        if (!joint) fail(`${def.id}: 内部jointが未接続`);
        id = joint.parent_body_id;
      }
    }
    for (const f of def.features) {
      if (f.body_id && !bodies.has(f.body_id)) fail(`${def.id}: featureのbody参照不正`);
      if (f.joint_id && !joints.has(f.joint_id)) fail(`${def.id}: featureのjoint参照不正`);
      if (f.port_id && !ports.has(f.port_id)) fail(`${def.id}: featureのport参照不正`);
      if (f.end_port_ids && f.end_port_ids.some(id => !ports.has(id))) fail(`${def.id}: belt端点参照不正`);
      if (f.contact_geometry_id) {
        const geometry = def.geometry.find(g => g.id === f.contact_geometry_id);
        if (!geometry || geometry.body_id !== f.body_id || !geometry.purpose.includes('contact')) fail(`${def.id}: 接触形状参照不正`);
      }
      if (f.type === 'drill' && (!unit(f.cutting_direction) || !(f.diameter_mm > 0) || !Array.isArray(f.compatible_material_ids))) fail(`${def.id}: ドリル定義不正`);
      if (f.type === 'workpiece' && (!(f.thickness_mm > 0) || !f.material_id)) fail(`${def.id}: 加工対象定義不正`);
      if (f.type === 'workpiece' && !materialIds.has(f.material_id)) fail(`${def.id}: 素材参照不正`);
      if (f.type === 'drill' && f.compatible_material_ids.some(id => !materialIds.has(id))) fail(`${def.id}: 対応素材参照不正`);
      if (f.type === 'grip_capacity' && (!(f.max_torque_nm > 0) || !(f.max_axial_force_n > 0) || !def.ports.some(p => p.id === f.port_id && p.kind === 'grip' && p.role === 'holder'))) fail(`${def.id}: 保持容量定義不正`);
      if (f.type === 'shaft_capacity' && f.axis !== undefined && (!unit(f.axis) || !Number.isFinite(f.max_torque_nm) || f.max_torque_nm<=0 || !bodies.has(f.body_id))) fail(`${def.id}: 軸容量定義不正`);
    }
    for (const g of def.geometry) if (!bodies.has(g.body_id)) fail(`${def.id}: geometryのbody参照不正`);
  }
  const components = new Map();
  for (const c of fixture.components) {
    if (components.has(c.id) || !defs.has(c.definition_id)) fail(`部品ID重複または定義なし: ${c.id}`);
    if (!vector(c.position_mm)) fail(`${c.id}: 位置不正`);
    const def=defs.get(c.definition_id), adjustable=def.geometry.filter(g=>g.adjustable_grip_port_id !== undefined), openings=c.grip_openings_mm??{};
    if (!openings || typeof openings!=='object' || Array.isArray(openings) || Object.keys(openings).some(id=>!adjustable.some(g=>g.adjustable_grip_port_id===id))) fail(`${c.id}: 把持開口指定不正`);
    for (const g of adjustable) { const p=def.ports.find(p=>p.id===g.adjustable_grip_port_id), diameter=openings[p.id]; if (!Number.isFinite(diameter) || diameter<p.diameter_range_mm[0] || diameter>p.diameter_range_mm[1]) fail(`${c.id}/${p.id}: 把持開口径不正`); }
    const rows = c.orientation;
    if (!Array.isArray(rows) || rows.length !== 3 || rows.some(r => !unit(r)) || !close(dot(rows[0], rows[1]), 0) || !close(dot(rows[0], rows[2]), 0) || !close(dot(rows[1], rows[2]), 0)) fail(`${c.id}: 姿勢不正`);
    const determinant = rows[0][0]*(rows[1][1]*rows[2][2]-rows[1][2]*rows[2][1])-rows[0][1]*(rows[1][0]*rows[2][2]-rows[1][2]*rows[2][0])+rows[0][2]*(rows[1][0]*rows[2][1]-rows[1][1]*rows[2][0]);
    if (!close(determinant, 1)) fail(`${c.id}: 右手系回転ではない`);
    components.set(c.id, c);
  }
  // T_world_child = T_world_parent T_parent_joint motion(q) inverse(T_child_joint).
  function bodyPose(c, bodyId) {
    if (components.get(c?.id) !== c || !defs.get(c.definition_id).bodies.some(b => b.id === bodyId)) fail('検証済み設備の剛体参照不正');
    const def = defs.get(c.definition_id); let id = bodyId; let position = c.position_mm, orientation = c.orientation; const chain = [];
    while (id !== def.root_body_id) {
      const joint = def.joints.find(j => j.child_body_id === id);
      if (!joint) fail(`${c.id}/${id}: rootに到達できない`);
      chain.unshift(joint); id = joint.parent_body_id;
    }
    for (const j of chain) {
      const jointOrientation = multiply(orientation, j.orientation_on_parent ?? identity);
      const axis = mat(transpose(j.orientation_on_parent ?? identity), j.axis);
      const q = j.initial_displacement ?? 0;
      const motionRotation = j.type === 'revolute' ? axisRotation(axis, q) : identity;
      const motionPosition = j.type === 'prismatic' ? scale(axis, q) : [0,0,0];
      const childOrientation = multiply(multiply(jointOrientation, motionRotation), transpose(j.orientation_on_child ?? identity));
      position = sub(add(add(position, mat(orientation, j.frame_on_parent_mm)), mat(jointOrientation, motionPosition)), mat(childOrientation, j.frame_on_child_mm));
      orientation = childOrientation;
    }
    return {position, orientation};
  }
  const bodyPosition = (c, id) => bodyPose(c, id).position;
  const connection = validateConnections(fixture.connections,components,defs,bodyPose);
  return {components,defs,bodyPose,bodyPosition,connection};
}
