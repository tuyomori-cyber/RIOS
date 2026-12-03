import { readFileSync } from 'node:fs';
import { dirname, join } from 'node:path';
import { fileURLToPath } from 'node:url';
import assert from 'node:assert/strict';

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
    const bodies = new Set(def.bodies.map(x => x.id));
    const ports = new Set(def.ports.map(x => x.id));
    const joints = new Set(def.joints.map(x => x.id));
    if (bodies.size !== def.bodies.length || ports.size !== def.ports.length || joints.size !== def.joints.length) fail(`${def.id}: ID重複`);
    if (def.bodies.length ? !bodies.has(def.root_body_id) : def.root_body_id !== null) fail(`${def.id}: root_body_id不正`);
    for (const p of def.ports) {
      if (p.body_id !== null && !bodies.has(p.body_id)) fail(`${def.id}/${p.id}: body参照不正`);
      if (p.body_id === null && (def.bodies.length || p.kind !== 'belt')) fail(`${def.id}/${p.id}: 非剛体ポート不正`);
      if (p.axis && !unit(p.axis)) fail(`${def.id}/${p.id}: 軸不正`);
      if (p.attachment && (!unit(p.attachment.axis) || p.attachment.min_mm > p.attachment.max_mm)) fail(`${def.id}/${p.id}: 取付領域不正`);
      if (p.kind === 'grip') {
        if (!unit(p.axis) || p.interface !== 'cylindrical_grip' || !['holder', 'held'].includes(p.role)) fail(`${def.id}/${p.id}: 把持ポート不正`);
        if (p.role === 'holder' && (!Array.isArray(p.diameter_range_mm) || p.diameter_range_mm.length !== 2 || !(p.diameter_range_mm[0] > 0) || !(p.diameter_range_mm[1] >= p.diameter_range_mm[0]))) fail(`${def.id}/${p.id}: 把持径範囲不正`);
        if (p.role === 'held' && !(p.diameter_mm > 0)) fail(`${def.id}/${p.id}: 把持径不正`);
      }
    }
    const children = new Set();
    for (const j of def.joints) {
      if (!bodies.has(j.parent_body_id) || !bodies.has(j.child_body_id) || j.parent_body_id === j.child_body_id || children.has(j.child_body_id) || !unit(j.axis)) fail(`${def.id}/${j.id}: joint不正`);
      if (!['revolute', 'prismatic'].includes(j.type)) fail(`${def.id}/${j.id}: 未対応joint`);
      if (j.type === 'prismatic' && (!j.limits_mm || j.limits_mm[0] > j.limits_mm[1])) fail(`${def.id}/${j.id}: 可動範囲不正`);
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
  // このプロトタイプは内部ジョイントの初期変位0、ジョイント座標系の回転なしのみ扱う。
  function bodyPosition(c, bodyId) {
    const def = defs.get(c.definition_id); let id = bodyId; let position = c.position_mm; const chain = [];
    while (id !== def.root_body_id) {
      const joint = def.joints.find(j => j.child_body_id === id);
      if (!joint) fail(`${c.id}/${id}: rootに到達できない`);
      chain.unshift(joint); id = joint.parent_body_id;
    }
    for (const joint of chain) position = add(position, mat(c.orientation, sub(joint.frame_on_parent_mm, joint.frame_on_child_mm)));
    return position;
  }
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
    return { c, p, position: p.body_id === null ? null : add(bodyPosition(c, p.body_id), mat(c.orientation, local)), axis: p.axis ? mat(c.orientation, p.axis) : p.attachment ? mat(c.orientation, p.attachment.axis) : null };
  };
  const seen = new Map(), occupancy = new Map(), links = new Map(), connectionIds = new Set();
  const compatible = (a, b) => a === b && ['mount', 'shaft_end_20', 'cylindrical_grip'].includes(a) || [a,b].sort().join('/') === 'shaft_bore_20/shaft_surface_20' || [a,b].sort().join('/') === 'belt_end/belt_wheel';
  for (const conn of fixture.connections) {
    if (connectionIds.has(conn.id)) fail(`接続ID重複: ${conn.id}`); connectionIds.add(conn.id);
    const a = endpoint(conn.a), b = endpoint(conn.b);
    if (conn.a.component_id === conn.b.component_id || a.p.kind !== b.p.kind || !compatible(a.p.interface, b.p.interface)) fail(`${conn.id}: ポート不適合`);
    for (const e of [conn.a, conn.b]) { const k = `${e.component_id}/${e.port_id}`; seen.set(k, (seen.get(k) || 0) + 1); const p = endpoint(e).p; if (p.max_connections !== null && seen.get(k) > p.max_connections) fail(`${k}: 接続数超過`); }
    if (a.p.kind === 'fixed' || a.p.kind === 'grip') {
      if (!vectorClose(a.position, b.position)) fail(`${conn.id}: 接続位置不一致`);
      if (a.axis && b.axis && !close(Math.abs(dot(a.axis, b.axis)), 1)) fail(`${conn.id}: 軸不一致`);
      if (a.p.kind === 'grip') {
        if (a.p.role === b.p.role) fail(`${conn.id}: 把持の役割不一致`);
        const holder = a.p.role === 'holder' ? a.p : b.p, held = a.p.role === 'held' ? a.p : b.p;
        if (held.diameter_mm < holder.diameter_range_mm[0] || held.diameter_mm > holder.diameter_range_mm[1]) fail(`${conn.id}: 把持径の範囲外`);
      }
      union(key(a.c.id, a.p.body_id), key(b.c.id, b.p.body_id));
      const segment = a.p.attachment ? [a, conn.a, b] : b.p.attachment ? [b, conn.b, a] : null;
      if (segment) {
        const [shaft, ref, receiver] = segment, width = receiver.p.occupancy_width_mm;
        if (!(width > 0)) fail(`${conn.id}: 取付幅未定義`);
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
    const axis = mat(c.orientation, j.axis);
    const origin = add(bodyPosition(c, j.parent_body_id), mat(c.orientation, j.frame_on_parent_mm));
    const pair = [a,b].sort().join('|'); const existing = jointGroups.get(pair);
    if (existing) {
      if (existing.type !== j.type || !close(Math.abs(dot(existing.axis, axis)), 1)) fail(`${c.id}/${j.id}: 並列拘束の方向不一致`);
      if (j.type === 'revolute') { const d = sub(origin, existing.origin); if (norm(sub(d, scale(existing.axis, dot(d, existing.axis)))) > eps) fail(`${c.id}/${j.id}: 回転軸が同軸でない`); }
      // 全fixtureでは親子の順序・軸符号・原点変位が一致する範囲のみ対応。
      if (j.type === 'prismatic' && (a !== existing.a || b !== existing.b || !close(dot(existing.axis, axis), 1) || !close(dot(sub(origin, existing.origin), axis), 0))) fail(`${c.id}/${j.id}: 並列直線ジョイントの座標変換は未対応`);
      existing.members.push(`${c.id}/${j.id}`);
      if (j.limits_mm) { existing.limits = [Math.max(existing.limits[0],j.limits_mm[0]), Math.min(existing.limits[1],j.limits_mm[1])]; if (existing.limits[0] > existing.limits[1]) fail('可動範囲の共通部分がない'); }
    } else jointGroups.set(pair, {a, b, type: j.type, axis, origin, members: [`${c.id}/${j.id}`], limits: j.limits_mm?.slice()});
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
    transmissions.push({drive: a.c.id, driven: b.c.id, ratio: p1.diameter_mm/p2.diameter_mm});
  }
  return {groups, jointGroups, transmissions, find, components, defs, bodyPosition};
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
    const point = add(result.bodyPosition(tool, tip.body_id), mat(tool.orientation, tip.shape.position_mm));
    const center = add(result.bodyPosition(work, surface.body_id), mat(work.orientation, surface.shape.center_mm));
    const normal = mat(work.orientation, surface.shape.normal), direction = mat(tool.orientation, drill.cutting_direction);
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

for (const fixture of fixtures) { checkExpected(fixture, validate(catalog, fixture)); console.log(`PASS ${fixture.id}`); }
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
const wrongRole = clone(catalog); const rolePort = wrongRole.definitions.find(d => d.id === 'DRL-010').ports[0]; rolePort.role = 'holder'; rolePort.diameter_range_mm = [1,30];
assert.throws(() => validate(wrongRole,toolFixture), /把持の役割不一致/);
const badMaterial = clone(catalog); badMaterial.definitions.find(d => d.id === 'DRL-010').features[0].compatible_material_ids = [];
assert.throws(() => checkExpected(workFixture,validate(badMaterial,workFixture)), /工具と素材が不適合/);
const missedSurface = clone(catalog); missedSurface.definitions.find(d => d.id === 'DRL-010').geometry[0].shape.position_mm[0] = 40;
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
  checkExpected(transformed, validate(catalog, transformed));
}
console.log('PASS 工具径30mmの保持、全体の90度回転・平行移動');
