import { readFileSync } from 'node:fs';
import { dirname, join } from 'node:path';
import { fileURLToPath } from 'node:url';
import assert from 'node:assert/strict';
import { checkCollisions, validateCollisionGeometry } from './collision.mjs';
import { traceDrive } from './network.mjs';

const directory = dirname(fileURLToPath(import.meta.url));
const readJson = path => JSON.parse(readFileSync(path, 'utf8'));
const catalog = readJson(join(directory, 'component_catalog.json'));
const materials = readJson(join(directory, 'material_catalog.json'));
const materialIds = new Set(materials.materials.map(m => m.id));
assert.equal(materials.schema_version, '0.1.0-draft');
assert.equal(materials.catalog_version, catalog.catalog_version);
assert.equal(materialIds.size, materials.materials.length, '素材ID重複');
for (const m of materials.materials) assert.ok(m.cutting_coefficients.k_t > 0 && m.cutting_coefficients.k_f > 0, `${m.id}: 切削係数不正`);
const files = ['parallel_bearings.json', 'parallel_slide.json', 'belt_transmission.json', 'holding_rotating_tool.json', 'holding_rotating_workpiece.json'];
const fixtures = files.map(file => readJson(join(directory, 'fixtures', file)));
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
const vectorClose = (a, b) => norm(sub(a, b)) <= eps;
const unit = a => Array.isArray(a) && a.length === 3 && close(norm(a), 1);
const key = (component, body) => `${component}/${body}`;
const fail = message => { throw new Error(message); };

function validate(catalogue, fixture) {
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
    for (const p of def.ports) {
      if (p.body_id !== null && !bodies.has(p.body_id)) fail(`${def.id}/${p.id}: body参照不正`);
      if (p.body_id === null && (def.bodies.length || p.kind !== 'belt')) fail(`${def.id}/${p.id}: 非剛体ポート不正`);
      if (p.axis && !unit(p.axis)) fail(`${def.id}/${p.id}: 軸不正`);
      if (p.attachment && (p.kind !== 'fixed' || p.interface !== 'shaft_surface_20' || p.attachment.kind !== 'axis_segment' || !unit(p.attachment.axis) || !Number.isFinite(p.attachment.min_mm) || !Number.isFinite(p.attachment.max_mm) || p.attachment.min_mm >= p.attachment.max_mm)) fail(`${def.id}/${p.id}: 取付領域不正`);
      if (p.interface === 'shaft_surface_20' && !p.attachment) fail(`${def.id}/${p.id}: 軸上取付領域が必要`);
      if (p.interface === 'shaft_bore_20' && (p.kind !== 'fixed' || !unit(p.axis) || !Number.isFinite(p.occupancy_width_mm) || p.occupancy_width_mm <= 0)) fail(`${def.id}/${p.id}: 軸受取付寸法または軸不正`);
      if (p.interface === 'planar_mount' && (p.kind !== 'fixed' || !unit(p.axis))) fail(`${def.id}/${p.id}: 取付面法線不正`);
      if (p.kind === 'grip') {
        if (!unit(p.axis) || p.interface !== 'cylindrical_grip' || !['holder', 'held'].includes(p.role)) fail(`${def.id}/${p.id}: 把持ポート不正`);
        if (p.role === 'holder' && (!Array.isArray(p.diameter_range_mm) || p.diameter_range_mm.length !== 2 || !(p.diameter_range_mm[0] > 0) || !(p.diameter_range_mm[1] >= p.diameter_range_mm[0]))) fail(`${def.id}/${p.id}: 把持径範囲不正`);
        if (p.role === 'held' && (!(p.diameter_mm > 0) || !(p.grip_length_mm > 0) || !Number.isFinite(p.grip_length_mm))) fail(`${def.id}/${p.id}: 把持径または把持長不正`);
        if (p.role === 'holder' && (!(p.grip_width_mm > 0) || !Number.isFinite(p.grip_width_mm) || !(p.min_grip_length_mm > 0) || !Number.isFinite(p.min_grip_length_mm) || p.min_grip_length_mm > p.grip_width_mm)) fail(`${def.id}/${p.id}: 保持幅または必要把持長不正`);
      }
    }
    const children = new Set();
    for (const j of def.joints) {
      if (!bodies.has(j.parent_body_id) || !bodies.has(j.child_body_id) || j.parent_body_id === j.child_body_id || children.has(j.child_body_id) || !unit(j.axis)) fail(`${def.id}/${j.id}: joint不正`);
      if (!['revolute', 'prismatic'].includes(j.type)) fail(`${def.id}/${j.id}: 未対応joint`);
      if (j.type === 'prismatic' && (!Array.isArray(j.limits_mm) || j.limits_mm.length !== 2 || !j.limits_mm.every(Number.isFinite) || j.limits_mm[0] > j.limits_mm[1])) fail(`${def.id}/${j.id}: 可動範囲不正`);
      if (!vector(j.frame_on_parent_mm) || !vector(j.frame_on_child_mm) || !rotationValid(j.orientation_on_parent ?? identity) || !rotationValid(j.orientation_on_child ?? identity)) fail(`${def.id}/${j.id}: ジョイント座標系不正`);
      const q = j.initial_displacement ?? 0;
      if (!Number.isFinite(q) || (j.type === 'prismatic' && (q < j.limits_mm[0] || q > j.limits_mm[1]))) fail(`${def.id}/${j.id}: 初期変位不正`);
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
    }
    for (const g of def.geometry) if (!bodies.has(g.body_id)) fail(`${def.id}: geometryのbody参照不正`);
  }
  const components = new Map(); const parent = new Map();
  const find = x => { if (!parent.has(x)) fail(`剛体参照不正: ${x}`); if (parent.get(x) !== x) parent.set(x, find(parent.get(x))); return parent.get(x); };
  const union = (a, b) => { const x = find(a), y = find(b); if (x !== y) parent.set(x, y); };
  for (const c of fixture.components) {
    if (components.has(c.id) || !defs.has(c.definition_id)) fail(`部品ID重複または定義なし: ${c.id}`);
    const rows = c.orientation;
    if (!Array.isArray(rows) || rows.length !== 3 || rows.some(r => !unit(r)) || !close(dot(rows[0], rows[1]), 0) || !close(dot(rows[0], rows[2]), 0) || !close(dot(rows[1], rows[2]), 0)) fail(`${c.id}: 姿勢不正`);
    const determinant = rows[0][0]*(rows[1][1]*rows[2][2]-rows[1][2]*rows[2][1])-rows[0][1]*(rows[1][0]*rows[2][2]-rows[1][2]*rows[2][0])+rows[0][2]*(rows[1][0]*rows[2][1]-rows[1][1]*rows[2][0]);
    if (!close(determinant, 1)) fail(`${c.id}: 右手系回転ではない`);
    components.set(c.id, c);
    for (const body of defs.get(c.definition_id).bodies) parent.set(key(c.id, body.id), key(c.id, body.id));
  }
  // T_world_child = T_world_parent T_parent_joint motion(q) inverse(T_child_joint).
  function bodyPose(c, bodyId) {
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
  const endpoint = e => {
    const c = components.get(e.component_id); if (!c) fail(`部品がない: ${e.component_id}`);
    const p = defs.get(c.definition_id).ports.find(x => x.id === e.port_id); if (!p) fail(`ポートがない: ${e.component_id}/${e.port_id}`);
    let local = p.position_mm || [0, 0, 0];
    if (p.attachment) {
      if (p.attachment.kind !== 'axis_segment' || !Number.isFinite(e.attachment?.offset_mm)) fail('軸上取付位置が必要');
      const offset = e.attachment.offset_mm;
      if (offset < p.attachment.min_mm || offset > p.attachment.max_mm) fail('取付位置が軸の範囲外');
      local = add(local, scale(p.attachment.axis, offset));
    } else if (e.attachment) fail('取付領域がないポートに取付位置を指定');
    const pose = p.body_id === null ? null : bodyPose(c, p.body_id);
    return { c, p, position: pose ? add(pose.position, mat(pose.orientation, local)) : null, axis: pose && p.axis ? mat(pose.orientation, p.axis) : pose && p.attachment ? mat(pose.orientation, p.attachment.axis) : null };
  };
  const seen = new Map(), occupancy = new Map(), links = new Map(), connectionIds = new Set();
  const compatible = (a, b) => a === b && ['mount', 'planar_mount', 'shaft_end_20', 'cylindrical_grip'].includes(a) || [a,b].sort().join('/') === 'shaft_bore_20/shaft_surface_20' || [a,b].sort().join('/') === 'belt_end/belt_wheel';
  for (const conn of fixture.connections) {
    if (connectionIds.has(conn.id)) fail(`接続ID重複: ${conn.id}`); connectionIds.add(conn.id);
    const a = endpoint(conn.a), b = endpoint(conn.b);
    if (conn.a.component_id === conn.b.component_id || a.p.kind !== b.p.kind || !compatible(a.p.interface, b.p.interface)) fail(`${conn.id}: ポート不適合`);
    for (const e of [conn.a, conn.b]) { const k = `${e.component_id}/${e.port_id}`; seen.set(k, (seen.get(k) || 0) + 1); const p = endpoint(e).p; if (p.max_connections !== null && seen.get(k) > p.max_connections) fail(`${k}: 接続数超過`); }
    if (a.p.kind === 'fixed' || a.p.kind === 'grip') {
      if (!vectorClose(a.position, b.position)) fail(`${conn.id}: 接続位置不一致`);
      if (a.p.interface === 'planar_mount') {
        if (!a.axis || !b.axis || !close(dot(a.axis, b.axis), -1)) fail(`${conn.id}: 取付面の法線が対向しない`);
      } else if (a.axis && b.axis && !close(Math.abs(dot(a.axis, b.axis)), 1)) fail(`${conn.id}: 軸不一致`);
      if (a.p.kind === 'grip') {
        if (a.p.role === b.p.role) fail(`${conn.id}: 把持の役割不一致`);
        const holder = a.p.role === 'holder' ? a.p : b.p, held = a.p.role === 'held' ? a.p : b.p;
        if (held.diameter_mm < holder.diameter_range_mm[0] || held.diameter_mm > holder.diameter_range_mm[1]) fail(`${conn.id}: 把持径の範囲外`);
        if (Math.min(holder.grip_width_mm, held.grip_length_mm) < holder.min_grip_length_mm) fail(`${conn.id}: 把持長不足`);
      }
      union(key(a.c.id, a.p.body_id), key(b.c.id, b.p.body_id));
      const segment = a.p.attachment ? [a, conn.a, b] : b.p.attachment ? [b, conn.b, a] : null;
      if (segment) {
        const [shaft, ref, receiver] = segment, width = receiver.p.occupancy_width_mm;
        if (!Number.isFinite(width) || width <= 0) fail(`${conn.id}: 取付幅未定義`);
        const lo = ref.attachment.offset_mm - width / 2, hi = ref.attachment.offset_mm + width / 2;
        if (lo < shaft.p.attachment.min_mm || hi > shaft.p.attachment.max_mm) fail(`${conn.id}: 軸端からはみ出し`);
        const k = `${ref.component_id}/${ref.port_id}`; const intervals = occupancy.get(k) || [];
        if (intervals.some(i => lo < i[1] - eps && hi > i[0] + eps)) fail(`${conn.id}: 軸上占有重複`);
        intervals.push([lo, hi]); occupancy.set(k, intervals);
      }
    } else {
      const belt = a.p.body_id === null ? a : b, wheel = a.p.body_id === null ? b : a;
      if (belt.p.body_id !== null || wheel.p.body_id === null) fail(`${conn.id}: belt端点不正`);
      links.set(`${belt.c.id}/${belt.p.id}`, wheel);
    }
  }
  const groups = new Set([...parent.keys()].map(find));
  const jointGroups = new Map();
  for (const c of components.values()) for (const j of defs.get(c.definition_id).joints) {
    const a = find(key(c.id, j.parent_body_id)), b = find(key(c.id, j.child_body_id));
    if (a === b) fail(`${c.id}/${j.id}: 固定で自由度が拘束される`);
    const pose = bodyPose(c, j.parent_body_id);
    const axis = mat(pose.orientation, j.axis);
    const origin = add(pose.position, mat(pose.orientation, j.frame_on_parent_mm));
    const ordinary = (j.initial_displacement ?? 0) === 0 && [j.orientation_on_parent ?? identity, j.orientation_on_child ?? identity].every(m => m.every((row, i) => vectorClose(row, identity[i])));
    const pair = [a,b].sort().join('|'); const existing = jointGroups.get(pair);
    if (existing) {
      if (existing.type !== j.type || !close(Math.abs(dot(existing.axis, axis)), 1)) fail(`${c.id}/${j.id}: 並列拘束の方向不一致`);
      if (j.type === 'revolute') {
        const d = sub(origin, existing.origin); if (norm(sub(d, scale(existing.axis, dot(d, existing.axis)))) > eps) fail(`${c.id}/${j.id}: 回転軸が同軸でない`);
      } else {
        // 各ジョイントの初期姿勢が同じ剛体グループの配置を表すことは固定接続の検査が前提。
        const sign = (a === existing.a ? 1 : -1) * (dot(existing.axis, axis) > 0 ? 1 : -1);
        const q0 = j.initial_displacement ?? 0;
        const mapped = j.limits_mm.map(q => existing.initial + sign * (q - q0)).sort((x,y) => x-y);
        existing.limits = [Math.max(existing.limits[0],mapped[0]),Math.min(existing.limits[1],mapped[1])];
        if (existing.limits[0] > existing.limits[1] + eps) fail('可動範囲の共通部分がない');
      }
      existing.members.push(`${c.id}/${j.id}`);
    } else jointGroups.set(pair, {a, b, type: j.type, axis, origin, ordinary, initial:j.initial_displacement ?? 0, members: [`${c.id}/${j.id}`], limits: j.limits_mm?.slice()});
  }
  const transmissions = [];
  for (const c of components.values()) {
    const def = defs.get(c.definition_id), belt = def.features.find(f => f.type === 'open_belt'); if (!belt) continue;
    const ends = belt.end_port_ids.map(id => links.get(`${c.id}/${id}`));
    if (!ends[0] || !ends[1]) continue; // 未接続ベルトは伝達を生成しない。
    const [a,b] = ends; if (a.c.id === b.c.id) fail('同じプーリーへのベルト接続');
    if (!close(Math.abs(dot(a.axis,b.axis)),1)) fail('ベルトの軸が平行でない');
    const delta = sub(b.position,a.position);
    if (Math.abs(dot(delta,a.axis)) > eps) fail('プーリー面が一致しない');
    const pulley = e => defs.get(e.c.definition_id).features.find(f => f.type === 'pulley' && f.port_id === e.p.id);
    const p1 = pulley(a), p2 = pulley(b); if (!p1 || !p2) fail('プーリー機能なし');
    if (norm(delta) <= Math.abs(p1.diameter_mm-p2.diameter_mm)/2) fail('開きベルトの接線を作れない');
    const sign = dot(a.axis,b.axis) >= 0 ? 1 : -1;
    transmissions.push({drive: a.c.id, driven: b.c.id, ratio: sign*p1.diameter_mm/p2.diameter_mm, reverse_ratio: sign*p2.diameter_mm/p1.diameter_mm});
  }
  const collision = checkCollisions(components, defs, bodyPose);
  return {groups, jointGroups, transmissions, find, components, defs, bodyPosition, bodyPose, collision};
}

function checkExpected(fixture, result) {
  assert.equal(result.groups.size, fixture.expectations.rigid_groups, `${fixture.id}: 剛体グループ数`);
  assert.equal(result.jointGroups.size, fixture.expectations.effective_joints.length, `${fixture.id}: 実効ジョイント数`);
  for (const expected of fixture.expectations.effective_joints) {
    const group = [...result.jointGroups.values()].find(g => g.members.includes(expected.members[0]));
    assert.ok(group, `${fixture.id}: ジョイントなし`); assert.equal(group.type, expected.type);
    assert.deepEqual([...group.members].sort(), [...expected.members].sort());
    if (expected.limits_mm) assert.deepEqual(group.limits, expected.limits_mm);
  }
  const t = fixture.expectations.transmission;
  if (t) {
    assert.equal(result.transmissions.length, 1); const actual = result.transmissions[0];
    assert.equal(actual.drive,t.drive_component); assert.equal(actual.driven,t.driven_component); assert.ok(close(actual.ratio,t.speed_ratio));
    assert.ok(close(t.input_rpm * actual.ratio,t.output_rpm)); assert.ok(close(t.output_load_nm * actual.ratio,t.input_load_nm));
  }
  const f = fixture.expectations.follow_check;
  if (f) {
    const group = [...result.jointGroups.values()].find(g => g.members.includes(f.joint));
    const component = result.components.get(f.component_id), def = result.defs.get(component.definition_id);
    assert.equal(result.find(key(component.id,def.root_body_id)),group.b);
    assert.ok(vectorClose(scale(group.axis,f.delta_mm),f.expected_delta_mm));
  }
  const contact = fixture.expectations.contact;
  if (contact) {
    const tool = result.components.get(contact.tool_component), work = result.components.get(contact.workpiece_component);
    const toolDef = result.defs.get(tool.definition_id), workDef = result.defs.get(work.definition_id);
    const drill = toolDef.features.find(x => x.type === 'drill'), piece = workDef.features.find(x => x.type === 'workpiece');
    assert.ok(drill && piece, '加工機能がない');
    assert.ok(drill.compatible_material_ids.includes(piece.material_id), '工具と素材が不適合');
    const tip = toolDef.geometry.find(x => x.id === drill.contact_geometry_id), surface = workDef.geometry.find(x => x.id === piece.contact_geometry_id);
    assert.equal(tip.shape.type, 'point'); assert.equal(surface.shape.type, 'disk');
    const point = add(result.bodyPosition(tool, tip.body_id), mat(result.bodyPose(tool, tip.body_id).orientation, tip.shape.position_mm));
    const center = add(result.bodyPosition(work, surface.body_id), mat(result.bodyPose(work, surface.body_id).orientation, surface.shape.center_mm));
    const normal = mat(result.bodyPose(work, surface.body_id).orientation, surface.shape.normal), direction = mat(result.bodyPose(tool, drill.body_id).orientation, drill.cutting_direction);
    assert.ok(unit(normal) && unit(direction));
    const relative = sub(point, center), height = dot(relative, normal);
    assert.ok(close(height, 0) && norm(sub(relative, scale(normal,height))) <= (surface.shape.diameter_mm - drill.diameter_mm) / 2 + eps, '加工面の範囲外');
    assert.ok(close(dot(normal, direction), -1), '切削方向が不適合');
    assert.ok(vectorClose(point, contact.point_mm), '接触点が不一致');
    const groupOf = id => { const c = result.components.get(id), def = result.defs.get(c.definition_id); return result.find(key(id, def.root_body_id)); };
    const rotary = [...result.jointGroups.values()].find(g => g.members.includes('motor/rotation'));
    assert.ok(rotary && groupOf(contact.rotating_component) === rotary.b && groupOf(contact.fixed_component) === rotary.a, '回転側・固定側の保持が不一致');
  }
}

for (const fixture of fixtures) { const result = validate(catalog, fixture); checkExpected(fixture, result); console.log(`PASS ${fixture.id} (形状重複: ${result.collision.collisions.length}件、未検査: ${result.collision.unknown.length}件)`); for (const pair of result.collision.collisions) console.log(`  仮形状の重複: ${pair.join(' / ')}`); }
const clone = value => structuredClone(value);
const bearings = fixtures[0], slide = fixtures[1], belt = fixtures[2];
const badPosition = clone(bearings); badPosition.components.find(c => c.id === 'bearing2').position_mm[0] = 1;
assert.throws(() => validate(catalog,badPosition), /位置不一致/);
const badOverlap = clone(bearings); badOverlap.components.find(c => c.id === 'bearing2').position_mm[2] = 40; badOverlap.connections.find(c => c.id === 'bearing2_mount').a.port_id = 'p40'; badOverlap.connections.find(c => c.id === 'bearing1_mount').a.port_id = 'p120';
// 軸の占有判定だけを狙うため、独立した固定基盤側の接続を取り除く。
badOverlap.connections = badOverlap.connections.filter(c => !['bearing1_mount','bearing2_mount'].includes(c.id));
badOverlap.connections.find(c => c.id === 'bearing2_shaft').b.attachment.offset_mm = 40;
assert.throws(() => validate(catalog,badOverlap), /占有重複/);
const badAxisCatalog = clone(catalog); badAxisCatalog.definitions.find(d => d.id === 'ACT-01').joints[0].axis = [1,0,0];
assert.throws(() => validate(badAxisCatalog,slide), /方向不一致/);
const unbelted = clone(belt); unbelted.connections = unbelted.connections.filter(c => c.id !== 'belt_b');
assert.equal(validate(catalog,unbelted).transmissions.length,0);
console.log('PASS 異常系: 接続ずれ、軸上占有、並列軸不一致、ベルト解除');
const toolFixture = fixtures[3], workFixture = fixtures[4];
const oversized = clone(catalog); oversized.definitions.find(d => d.id === 'DRL-010').ports[0].diameter_mm = 31;
assert.throws(() => validate(oversized,toolFixture), /把持径の範囲外/);
const wrongRole = clone(catalog); const rolePort = wrongRole.definitions.find(d => d.id === 'DRL-010').ports[0]; rolePort.role = 'holder'; rolePort.diameter_range_mm = [1,30]; rolePort.grip_width_mm = 10; rolePort.min_grip_length_mm = 10;
assert.throws(() => validate(wrongRole,toolFixture), /把持の役割不一致/);
const badMaterial = clone(catalog); badMaterial.definitions.find(d => d.id === 'DRL-010').features[0].compatible_material_ids = [];
assert.throws(() => checkExpected(workFixture,validate(badMaterial,workFixture)), /工具と素材が不適合/);
const missedSurface = clone(catalog); missedSurface.definitions.find(d => d.id === 'DRL-010').geometry.find(g => g.id === 'tip').shape.position_mm[0] = 40;
assert.throws(() => checkExpected(toolFixture,validate(missedSurface,toolFixture)), /加工面の範囲外/);
const badDirection = clone(catalog); badDirection.definitions.find(d => d.id === 'DRL-010').features[0].cutting_direction = [0,0,1];
assert.throws(() => checkExpected(toolFixture,validate(badDirection,toolFixture)), /切削方向が不適合/);
console.log('PASS 異常系: 把持径、役割、素材、接触範囲、切削方向');
for (const fixture of [toolFixture, workFixture]) {
  const largerTool = clone(fixture); largerTool.components.find(c => c.id === 'drill').definition_id = 'DRL-030';
  checkExpected(largerTool, validate(catalog, largerTool));
  const transformed = clone(fixture), rotation = [[1,0,0],[0,0,-1],[0,1,0]], shift = [200,-30,80];
  for (const c of transformed.components) {
    c.position_mm = add(mat(rotation, c.position_mm), shift);
    c.orientation = rotation.map(row => c.orientation[0].map((_, col) => row.reduce((sum, v, i) => sum + v * c.orientation[i][col], 0)));
  }
  transformed.expectations.contact.point_mm = add(mat(rotation, transformed.expectations.contact.point_mm), shift);
  const transformedResult = validate(catalog, transformed);
  checkExpected(transformed, transformedResult);
  assert.deepEqual(transformedResult.collision, validate(catalog, fixture).collision);
}
console.log('PASS 工具径30mmの保持、全体の90度回転・平行移動');

// 一般姿勢の解析例: 親フレームをZ回り90度、子フレームをX回り90度、回転変位90度。
const poseCatalog = clone(catalog), motorJoint = poseCatalog.definitions.find(d => d.id === 'MOT-01').joints[0];
const rz = [[0,-1,0],[1,0,0],[0,0,1]], rx = [[1,0,0],[0,0,-1],[0,1,0]];
Object.assign(motorJoint, {frame_on_parent_mm: [1,2,3], frame_on_child_mm: [1,0,0], orientation_on_parent: rz, orientation_on_child: rx, initial_displacement: Math.PI/2});
const poseFixture = {schema_version: '0.1.0-draft', catalog_version: catalog.catalog_version, components: [{id:'motor', definition_id:'MOT-01', position_mm:[10,20,30], orientation: identity}], connections: []};
const poseResult = validate(poseCatalog, poseFixture), pose = poseResult.bodyPose(poseFixture.components[0], 'rotor');
assert.ok(vectorClose(pose.position, [12,22,33]));
assert.ok(vectorClose(mat(pose.orientation, [1,0,0]), [-1,0,0]));
assert.ok(vectorClose(mat(pose.orientation, [0,1,0]), [0,0,-1]));
const slideCatalog = clone(catalog), slideJoint = slideCatalog.definitions.find(d => d.id === 'GDE-01').joints[0];
Object.assign(slideJoint, {orientation_on_parent: rx, orientation_on_child: rz, initial_displacement: 25});
const singleSlide = {schema_version:'0.1.0-draft', catalog_version:catalog.catalog_version, components:[{id:'guide', definition_id:'GDE-01', position_mm:[0,0,0], orientation:identity}], connections:[]};
const slidePose = validate(slideCatalog, singleSlide).bodyPose(singleSlide.components[0], 'slider');
assert.ok(vectorClose(slidePose.position, [0,0,25]));
assert.ok(vectorClose(mat(slidePose.orientation, [1,0,0]), [0,0,-1]));
const invalidFrame = clone(poseCatalog); invalidFrame.definitions.find(d => d.id === 'MOT-01').joints[0].orientation_on_child = [[1,0,0],[0,1,0],[0,0,-1]];
assert.throws(() => validate(invalidFrame, poseFixture), /ジョイント座標系不正/);
const invalidDisplacement = clone(slideCatalog); invalidDisplacement.definitions.find(d => d.id === 'GDE-01').joints[0].initial_displacement = 101;
assert.throws(() => validate(invalidDisplacement, singleSlide), /初期変位不正/);
console.log('PASS ジョイント座標系の回転、初期変位、異常系');

// 面の対向と円筒把持の重なりを、それぞれ接続順序に依存せず検査する。
const planeCatalog = clone(catalog);
const planeGround = planeCatalog.definitions.find(d => d.id === 'GND-01').ports.find(p => p.id === 'p0');
const planeMotor = planeCatalog.definitions.find(d => d.id === 'MOT-01').ports.find(p => p.id === 'mount');
Object.assign(planeGround, {interface:'planar_mount', axis:[0,0,1]});
Object.assign(planeMotor, {interface:'planar_mount', axis:[0,0,-1]});
const planeFixture = clone(bearings); validate(planeCatalog, planeFixture);
const reversed = clone(planeFixture), planeConnection = reversed.connections.find(c => c.id === 'motor_mount');
[planeConnection.a, planeConnection.b] = [planeConnection.b, planeConnection.a];
validate(planeCatalog, reversed);
const movedPlane = clone(planeFixture);
for (const c of movedPlane.components) { c.position_mm = add(mat(rx, c.position_mm), [30,40,50]); c.orientation = multiply(rx, c.orientation); }
validate(planeCatalog, movedPlane);
const parallelNormals = clone(planeCatalog); parallelNormals.definitions.find(d => d.id === 'MOT-01').ports.find(p => p.id === 'mount').axis = [0,0,1];
assert.throws(() => validate(parallelNormals, planeFixture), /法線が対向しない/);
const absentNormal = clone(planeCatalog); delete absentNormal.definitions.find(d => d.id === 'MOT-01').ports.find(p => p.id === 'mount').axis;
assert.throws(() => validate(absentNormal, planeFixture), /取付面法線不正/);
const incompatiblePlane = clone(planeCatalog); incompatiblePlane.definitions.find(d => d.id === 'MOT-01').ports.find(p => p.id === 'mount').interface = 'mount';
assert.throws(() => validate(incompatiblePlane, planeFixture), /ポート不適合/);
const shortGrip = clone(catalog); shortGrip.definitions.find(d => d.id === 'DRL-010').ports[0].grip_length_mm = 9;
assert.throws(() => validate(shortGrip, toolFixture), /把持長不足/);
const missingGripLength = clone(catalog); delete missingGripLength.definitions.find(d => d.id === 'DRL-010').ports[0].grip_length_mm;
assert.throws(() => validate(missingGripLength, toolFixture), /把持径または把持長不正/);
console.log('PASS 面法線の対向、互換性、把持長と異常系');

// 20mm幅の取付けは軸端と他の取付区間に接することができる。
const axisFixture = (first, second) => {
  const f = clone(bearings);
  f.connections = f.connections.filter(c => !['bearing1_mount','bearing2_mount'].includes(c.id));
  for (const [id, offset] of [['bearing1',first], ['bearing2',second]]) {
    f.components.find(c => c.id === id).position_mm[2] = offset;
    f.connections.find(c => c.id === `${id}_shaft`).b.attachment.offset_mm = offset;
  }
  return f;
};
validate(catalog, axisFixture(10,30));
validate(catalog, axisFixture(170,190));
assert.throws(() => validate(catalog, axisFixture(9, 120)), /軸端からはみ出し/);
assert.throws(() => validate(catalog, axisFixture(40, 191)), /軸端からはみ出し/);
assert.throws(() => validate(catalog, axisFixture(40, 59)), /軸上占有重複/);
const missingBoreAxis = clone(catalog); delete missingBoreAxis.definitions.find(d => d.id === 'BRG-01').ports.find(p => p.id === 'bore').axis;
assert.throws(() => validate(missingBoreAxis, bearings), /軸受取付寸法または軸不正/);
const badSegment = clone(catalog); badSegment.definitions.find(d => d.id === 'SHA-01').ports.find(p => p.id === 'surface').attachment.max_mm = null;
assert.throws(() => validate(badSegment, bearings), /取付領域不正/);
console.log('PASS 軸端・占有区間の境界、軸・寸法の不正');

// 干渉専用の形状で、接触・内部重複・未検査を分ける。
const collisionCatalog = clone(catalog), groundDef = collisionCatalog.definitions.find(d => d.id === 'GND-01');
groundDef.bodies[0].collision_quality = 'exact';
groundDef.geometry = [{id:'volume', body_id:'base', purpose:['collision'], shape:{type:'box',center_mm:[0,0,0],size_mm:[10,10,10]}}];
const collisionFixture = {schema_version:'0.1.0-draft',catalog_version:catalog.catalog_version,components:[
  {id:'a',definition_id:'GND-01',position_mm:[0,0,0],orientation:identity},
  {id:'b',definition_id:'GND-01',position_mm:[10,0,0],orientation:identity}],connections:[]};
assert.deepEqual(validate(collisionCatalog,collisionFixture).collision,{collisions:[],unknown:[]});
collisionFixture.components[1].position_mm = [9,0,0];
assert.equal(validate(collisionCatalog,collisionFixture).collision.collisions.length,1);
collisionFixture.components[1].orientation = rz;
assert.equal(validate(collisionCatalog,collisionFixture).collision.collisions.length,1);
collisionFixture.components[1].position_mm = [20,0,0];
assert.equal(validate(collisionCatalog,collisionFixture).collision.collisions.length,0);
const cylinderCatalog = clone(catalog), cylinderGround = cylinderCatalog.definitions.find(d => d.id === 'GND-01');
cylinderGround.bodies[0].collision_quality = 'exact';
cylinderGround.geometry = [{id:'volume',body_id:'base',purpose:['collision'],shape:{type:'cylinder',center_mm:[0,0,0],axis:[0,0,1],length_mm:20,inner_radius_mm:0,outer_radius_mm:10}}];
const ringDef = clone(cylinderGround); ringDef.id='RING'; ringDef.geometry[0].shape.inner_radius_mm=10; ringDef.geometry[0].shape.outer_radius_mm=15; cylinderCatalog.definitions.push(ringDef);
const cylinderFixture = clone(collisionFixture); cylinderFixture.components[1].definition_id='RING'; cylinderFixture.components[1].position_mm=[0,0,0]; cylinderFixture.components[1].orientation=identity;
assert.deepEqual(validate(cylinderCatalog,cylinderFixture).collision,{collisions:[],unknown:[]});
ringDef.geometry[0].shape.inner_radius_mm=9;
assert.equal(validate(cylinderCatalog,cylinderFixture).collision.collisions.length,1);
cylinderFixture.components[1].position_mm=[1,0,0];
assert.equal(validate(cylinderCatalog,cylinderFixture).collision.unknown.length,1);
const realBearingCollision=validate(catalog,bearings).collision;
assert.ok(!realBearingCollision.collisions.some(pair => pair.some(id => id.includes('shaft_collision')) && pair.some(id => id.includes('inner_ring_collision')))); assert.ok(realBearingCollision.unknown.length > 0);
const tightBore=clone(catalog); tightBore.definitions.find(d => d.id === 'BRG-01').geometry.find(g => g.id === 'inner_ring_collision').shape.inner_radius_mm=9;
assert.ok(validate(tightBore,bearings).collision.collisions.some(pair => pair.some(id => id.includes('shaft_collision')) && pair.some(id => id.includes('inner_ring_collision'))));
console.log('PASS 初期姿勢の直方体・同軸円筒干渉と未検査診断');

// 並列直線の座標を初期姿勢基準で変換する。
const reversedAxisCatalog = clone(catalog), actJoint = reversedAxisCatalog.definitions.find(d => d.id === 'ACT-01').joints[0];
actJoint.axis = [0,0,-1]; actJoint.limits_mm = [-80,0];
let parallelGroup = [...validate(reversedAxisCatalog,slide).jointGroups.values()].find(g => g.members.includes('guide/slide'));
assert.deepEqual(parallelGroup.limits, [0,80]);
const offsetCatalog = clone(catalog), offsetJoint = offsetCatalog.definitions.find(d => d.id === 'ACT-01').joints[0];
offsetJoint.initial_displacement=20; offsetJoint.frame_on_child_mm=[0,0,20]; offsetJoint.limits_mm=[10,70];
parallelGroup = [...validate(offsetCatalog,slide).jointGroups.values()].find(g => g.members.includes('guide/slide'));
assert.deepEqual(parallelGroup.limits,[0,50]);
const reversedParent = clone(catalog), actDef = reversedParent.definitions.find(d => d.id === 'ACT-01'), reversedJoint = actDef.joints[0];
actDef.root_body_id='slider'; [reversedJoint.parent_body_id,reversedJoint.child_body_id] = [reversedJoint.child_body_id,reversedJoint.parent_body_id]; reversedJoint.limits_mm=[-60,0];
parallelGroup = [...validate(reversedParent,slide).jointGroups.values()].find(g => g.members.includes('guide/slide'));
assert.deepEqual(parallelGroup.limits,[0,60]);
console.log('PASS 並列直線ジョイントの軸符号・初期原点・親子順と可動範囲');

// 開きベルトはワールドの回転方向を保持し、逆向きの軸では符号が反転する。
const flippedBelt = clone(belt); flippedBelt.components.find(c => c.id === 'driven_pulley').orientation=[[1,0,0],[0,-1,0],[0,0,-1]];
const flippedTransmission = validate(catalog,flippedBelt).transmissions[0];
assert.ok(close(flippedTransmission.ratio,-0.5) && close(flippedTransmission.reverse_ratio,-2));
const reversedBelt = clone(belt);
const endA = reversedBelt.connections.find(c => c.id === 'belt_a').b, endB = reversedBelt.connections.find(c => c.id === 'belt_b').b;
[endA.component_id,endB.component_id] = [endB.component_id,endA.component_id];
const reversedTransmission = validate(catalog,reversedBelt).transmissions[0];
assert.ok(close(reversedTransmission.ratio,2) && close(reversedTransmission.reverse_ratio,0.5));
console.log('PASS 開きベルトの軸符号と双方向の速度比');

// 回転の軸符号と初期位相を変えても初期姿勢と軸が一致すれば同一自由度。
const phasedCatalog = clone(catalog), phased = phasedCatalog.definitions.find(d => d.id === 'BRG-01').joints[0];
phased.axis=[0,0,-1]; phased.initial_displacement=Math.PI/2;
phased.orientation_on_parent=rz; phased.orientation_on_child=identity;
const phasedResult=validate(phasedCatalog,bearings);
assert.equal([...phasedResult.jointGroups.values()].find(g => g.members.includes('motor/rotation')).members.length,3);
console.log('PASS 並列回転ジョイントの軸符号・初期位相');

// 静的fixtureの回転支持から、明示した速度の動力源を双方向に辿る限定例。
function fixtureDriveGraph(result, fixture, sourceId, speed) {
  const groundComp=fixture.components.find(c => result.defs.get(c.definition_id).features.some(f => f.type === 'ground'));
  if (!groundComp) throw Error('基盤なし');
  const ground=result.find(key(groundComp.id,result.defs.get(groundComp.definition_id).root_body_id));
  const wheel = id => {
    const c=result.components.get(id), d=result.defs.get(c.definition_id), feature=d.features.find(f => f.type==='pulley');
    const port=d.ports.find(p => p.id===feature.port_id), group=result.find(key(id,feature.body_id));
    const support=[...result.jointGroups.values()].filter(j => j.type==='revolute' && (j.a===group || j.b===group) && (j.a===ground || j.b===ground));
    if (support.length !== 1) throw Error('回転支持が一意でない');
    const j=support[0], pose=result.bodyPose(c,feature.body_id), wheelAxis=mat(pose.orientation,port.axis);
    // 基盤に対する回転グループの軸を基準にする。
    return {group, sign:(j.b===group?1:-1)*(dot(j.axis,wheelAxis)>0?1:-1)};
  };
  const edges=result.transmissions.map((t,i) => { const a=wheel(t.drive), b=wheel(t.driven); return {id:`belt-${i}`,a:a.group,b:b.group,ratio:t.ratio*a.sign*b.sign}; });
  const source=wheel(sourceId);
  return traceDrive({edges,sources:[{node:source.group,speed:speed*source.sign}]});
}
const beltResult=validate(catalog,belt);
const forward=fixtureDriveGraph(beltResult,belt,'drive_pulley',1200);
const reverse=fixtureDriveGraph(beltResult,belt,'driven_pulley',600);
assert.equal(forward[0].status,'ok'); assert.ok(Object.values(forward[0].speeds).some(v=>close(v,600)));
assert.equal(reverse[0].status,'ok'); assert.ok(Object.values(reverse[0].speeds).some(v=>close(v,1200)));
console.log('PASS 実fixtureの回転支持と明示した動力源からの両方向探索');

// 実形状を未確定の抽象基盤以外は、全剛体に試作形状がある。
for (const def of catalog.definitions) {
  if (def.id === 'GND-01') continue;
  for (const body of def.bodies) assert.ok(def.geometry.some(g => g.body_id === body.id && g.purpose.includes('collision')), `${def.id}/${body.id}: 干渉形状なし`);
}
const largeDrill = catalog.definitions.find(d => d.id === 'DRL-030');
assert.equal(largeDrill.geometry.find(g => g.id === 'flute_collision').shape.outer_radius_mm * 2, 30);
assert.equal(largeDrill.geometry.find(g => g.id === 'shank_collision').shape.outer_radius_mm * 2, 20);
console.log('PASS 試作形状の剛体別網羅性と工具径・把持径');

const badQuality=clone(catalog); delete badQuality.definitions.find(d=>d.id==='SHA-01').bodies[0].collision_quality;
assert.throws(()=>validate(badQuality,bearings),/干渉形状の精度不正/);
const wrongQuality=clone(catalog); wrongQuality.definitions.find(d=>d.id==='SHA-01').bodies[0].collision_quality='unknown';
assert.throws(()=>validate(wrongQuality,bearings),/干渉形状の精度不正/);
const duplicateGeometry=clone(catalog); const shaftGeometry=duplicateGeometry.definitions.find(d=>d.id==='SHA-01').geometry; shaftGeometry.push(clone(shaftGeometry[0]));
assert.throws(()=>validate(duplicateGeometry,bearings),/geometry IDまたは剛体参照不正/);
const unusedBadGeometry=clone(catalog); unusedBadGeometry.definitions.find(d=>d.id==='DRL-030').geometry.find(g=>g.id==='flute_collision').shape.outer_radius_mm=-1;
assert.throws(()=>validate(unusedBadGeometry,bearings),/円柱寸法または軸不正/);
const inconsistentQuality=clone(catalog); inconsistentQuality.definitions.find(d=>d.id==='GND-01').bodies[0].collision_quality='exact';
assert.throws(()=>validate(inconsistentQuality,bearings),/干渉形状なしに精度指定/);
console.log('PASS 形状精度・剛体所属・ID・未使用部品の寸法検証');
