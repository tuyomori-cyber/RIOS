import { readFileSync } from 'node:fs';
import { dirname, join } from 'node:path';
import { fileURLToPath } from 'node:url';
import assert from 'node:assert/strict';
import { checkCollisions } from './collision.mjs';
import { traceDrive } from './network.mjs';
import { prepareEquipment } from './equipment-model.mjs';
import { diagnoseEquipment } from './equipment-diagnostics.mjs';
import {assessGeneratedLoadPath, buildLoadPathGraph, loadBodyId} from './load-path-graph.mjs';
import {assessCuttingLoads} from './cutting-loads.mjs';
import {resolveCuttingContact} from './cutting-contact.mjs';
import {bodyKey,portKey,unorderedPairKey} from './identifiers.mjs';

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
const close = (a, b) => Math.abs(a - b) <= eps;
const vectorClose = (a, b) => norm(sub(a, b)) <= eps;
const key = bodyKey;
const fail = message => { throw new Error(message); };

function validate(catalogue, fixture) {
  const {components,defs,bodyPose,bodyPosition} = prepareEquipment(catalogue,fixture,materialIds);
  const parent = new Map();
  const find = x => { if (!parent.has(x)) fail(`剛体参照不正: ${x}`); if (parent.get(x) !== x) parent.set(x, find(parent.get(x))); return parent.get(x); };
  const union = (a, b) => { const x = find(a), y = find(b); if (x !== y) parent.set(x, y); };
  for (const c of components.values()) for (const body of defs.get(c.definition_id).bodies) parent.set(key(c.id,body.id),key(c.id,body.id));
  const diagnosis = diagnoseEquipment(fixture.connections, components, defs, bodyPose);
  if (diagnosis.connection.status === 'invalid') fail(diagnosis.connection.reason);
  const {fixedPairs, links} = diagnosis.connection;
  for (const [a,b] of fixedPairs) union(key(a.componentId,a.bodyId), key(b.componentId,b.bodyId));
  const groups = new Set([...parent.keys()].map(find));
  const jointGroups = new Map();
  for (const c of components.values()) for (const j of defs.get(c.definition_id).joints) {
    const a = find(key(c.id, j.parent_body_id)), b = find(key(c.id, j.child_body_id));
    if (a === b) fail(`${c.id}/${j.id}: 固定で自由度が拘束される`);
    const pose = bodyPose(c, j.parent_body_id);
    const axis = mat(pose.orientation, j.axis);
    const origin = add(pose.position, mat(pose.orientation, j.frame_on_parent_mm));
    const ordinary = (j.initial_displacement ?? 0) === 0 && [j.orientation_on_parent ?? identity, j.orientation_on_child ?? identity].every(m => m.every((row, i) => vectorClose(row, identity[i])));
    const pair = unorderedPairKey(a,b); const existing = jointGroups.get(pair);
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
      existing.memberIds.push(key(c.id,j.id));
    } else jointGroups.set(pair, {a, b, type: j.type, axis, origin, ordinary, initial:j.initial_displacement ?? 0, members: [`${c.id}/${j.id}`], memberIds:[key(c.id,j.id)], limits: j.limits_mm?.slice()});
  }
  const transmissions = [];
  for (const c of components.values()) {
    const def = defs.get(c.definition_id), belt = def.features.find(f => f.type === 'open_belt'); if (!belt) continue;
    const ends = belt.end_port_ids.map(id => links.get(portKey(c.id,id)));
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
  return {groups, jointGroups, transmissions, find, components, defs, bodyPosition, bodyPose, collision, diagnosis};
}

function checkExpected(fixture, result) {
  // 既存fixtureの期待値は表示用文字列。曖昧な参照は推測せず拒否する。
  const jointRef = label => {
    const matches = [...result.components.values()].flatMap(c => result.defs.get(c.definition_id).joints.filter(j => `${c.id}/${j.id}` === label).map(j => key(c.id,j.id)));
    if (matches.length !== 1) fail(`ジョイント期待値が不明または曖昧: ${label}`);
    return matches[0];
  };
  assert.equal(result.groups.size, fixture.expectations.rigid_groups, `${fixture.id}: 剛体グループ数`);
  assert.equal(result.jointGroups.size, fixture.expectations.effective_joints.length, `${fixture.id}: 実効ジョイント数`);
  for (const expected of fixture.expectations.effective_joints) {
    const expectedIds = expected.members.map(jointRef);
    const group = [...result.jointGroups.values()].find(g => g.memberIds.includes(expectedIds[0]));
    assert.ok(group, `${fixture.id}: ジョイントなし`); assert.equal(group.type, expected.type);
    assert.deepEqual([...group.memberIds].sort(), expectedIds.sort());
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
    const group = [...result.jointGroups.values()].find(g => g.memberIds.includes(jointRef(f.joint)));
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
    const {point} = resolveCuttingContact({components:result.components,defs:result.defs,bodyPose:result.bodyPose,tool:{componentId:tool.id,featureId:drill.id},workpiece:{componentId:work.id,featureId:piece.id}});
    assert.ok(vectorClose(point, contact.point_mm), '接触点が不一致');
    const groupOf = id => { const c = result.components.get(id), def = result.defs.get(c.definition_id); return result.find(key(id, def.root_body_id)); };
    const rotary = [...result.jointGroups.values()].find(g => g.memberIds.includes(key('motor','rotation')));
    assert.ok(rotary && groupOf(contact.rotating_component) === rotary.b && groupOf(contact.fixed_component) === rotary.a, '回転側・固定側の保持が不一致');
  }
}

const expectedCandidateCounts = new Map([['parallel-bearings',1],['parallel-slide',4],['belt-transmission',1],['holding-rotating-tool',2],['holding-rotating-workpiece',5]]);
for (const fixture of fixtures) {
  const result = validate(catalog, fixture); checkExpected(fixture, result);
  assert.equal(result.diagnosis.status,'unknown');
  assert.ok(result.diagnosis.geometry.issues.some(i => i.reason === 'missing_geometry' && i.componentId === 'ground'));
  if (fixture.id === 'belt-transmission') assert.ok(result.diagnosis.geometry.issues.some(i => i.reason === 'non_rigid_geometry_unavailable'));
  assert.equal(result.collision.collisions.length,expectedCandidateCounts.get(fixture.id));
  for (const candidate of result.collision.collisions) {
    const match = result.diagnosis.geometry.pairs.find(p => p.shapePairs.some(s => s.result === 'overlap' && candidate.includes(`${p.a.componentId}/${p.a.bodyId}/${s.a}`) && candidate.includes(`${p.b.componentId}/${p.b.bodyId}/${s.b}`)));
    assert.ok(match,`${fixture.id}: 重複候補が設備診断にない`);
    assert.equal(match.status,'unknown');
    assert.ok(match.reasons.includes('approximate_geometry'));
  }
  console.log(`PASS ${fixture.id} (設備診断: ${result.diagnosis.status}、形状重複候補: ${result.collision.collisions.length}件、未検査: ${result.collision.unknown.length}件)`);
  const reasons = new Map();
  for (const reason of [...result.diagnosis.geometry.issues.map(i => i.reason), ...result.diagnosis.geometry.pairs.flatMap(p => p.reasons)]) reasons.set(reason,(reasons.get(reason) || 0)+1);
  console.log(`  診断理由: ${[...reasons].map(([reason,count]) => `${reason}=${count}`).join(', ')}`);
  for (const pair of result.collision.collisions) console.log(`  仮形状の重複: ${pair.join(' / ')}`);
}
const clone = value => structuredClone(value);
const bearings = fixtures[0], slide = fixtures[1], belt = fixtures[2];
const badComponentPosition = clone(bearings); badComponentPosition.components[0].position_mm = [NaN,0,0];
assert.throws(() => validate(catalog,badComponentPosition),/位置不正/);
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
  assert.deepEqual(transformedResult.diagnosis.geometry, validate(catalog, fixture).diagnosis.geometry);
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

// 軸・軸受fixture: 中空円筒の正常な挿入は幾何だけで確認し、偏心・傾き・径は接続の整合性で拒否する。
const inserted = validate(catalog, bearings);
assert.ok(!inserted.collision.collisions.some(pair => pair.some(id => id.includes('shaft_collision')) && pair.some(id => id.includes('inner_ring_collision'))), '正常な軸挿入が干渉になった');
const eccentricBearing = clone(bearings); eccentricBearing.components.find(c => c.id === 'bearing1').position_mm[0] = 1;
assert.throws(() => validate(catalog, eccentricBearing), /接続位置不一致/);
const tiltedBearing = clone(bearings); tiltedBearing.components.find(c => c.id === 'bearing1').orientation = [[1,0,0],[0,0,-1],[0,1,0]];
assert.throws(() => validate(catalog, tiltedBearing), /軸不一致/);
const wrongBore = clone(catalog); wrongBore.definitions.find(d => d.id === 'BRG-01').ports.find(p => p.id === 'bore').interface = 'shaft_bore_25';
assert.throws(() => validate(wrongBore, bearings), /ポート不適合/);
const shiftedBearing = axisFixture(40, 191);
assert.throws(() => validate(catalog, shiftedBearing), /軸端からはみ出し/);
const transformedBearings = clone(bearings), bearingRotation = [[1,0,0],[0,0,-1],[0,1,0]], bearingShift = [200,-30,80];
for (const c of transformedBearings.components) {
  c.position_mm = add(mat(bearingRotation, c.position_mm), bearingShift);
  c.orientation = multiply(bearingRotation, c.orientation);
}
const transformedBearingResult = validate(catalog, transformedBearings);
assert.deepEqual(transformedBearingResult.collision, inserted.collision);
assert.deepEqual(transformedBearingResult.diagnosis.geometry, inserted.diagnosis.geometry);
checkExpected(transformedBearings, transformedBearingResult);
console.log('PASS 軸・軸受: 挿入、径不一致、偏心、傾き、範囲外、全体変換');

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
assert.equal(validate(cylinderCatalog,cylinderFixture).collision.collisions.length,1);
const realBearingCollision=validate(catalog,bearings).collision;
assert.ok(!realBearingCollision.collisions.some(pair => pair.some(id => id.includes('shaft_collision')) && pair.some(id => id.includes('inner_ring_collision')))); assert.ok(realBearingCollision.unknown.length > 0);
const tightBore=clone(catalog); tightBore.definitions.find(d => d.id === 'BRG-01').geometry.find(g => g.id === 'inner_ring_collision').shape.inner_radius_mm=9;
assert.ok(validate(tightBore,bearings).collision.collisions.some(pair => pair.some(id => id.includes('shaft_collision')) && pair.some(id => id.includes('inner_ring_collision'))));
const bearingGroups = validate(tightBore, bearings);
assert.equal(bearingGroups.find(key('shaft','shaft')), bearingGroups.find(key('bearing1','inner')));
assert.ok(bearingGroups.collision.collisions.some(pair => pair.includes('shaft/shaft/shaft_collision') && pair.includes('bearing1/inner/inner_ring_collision')), '固定接続された同一グループの剛体間重複が必要');
const outsideCatalog = clone(catalog);
outsideCatalog.definitions.find(d => d.id === 'BRG-01').geometry.push({id:'outside_collision',body_id:'inner',purpose:['collision'],shape:{type:'cylinder',center_mm:[0,0,30],axis:[0,0,1],length_mm:10,inner_radius_mm:9,outer_radius_mm:15}});
assert.ok(validate(outsideCatalog,bearings).collision.collisions.some(pair => pair.includes('shaft/shaft/shaft_collision') && pair.includes('bearing1/inner/outside_collision')), '軸受取付幅の外の重複が必要');
const sameBodyCatalog = clone(collisionCatalog);
sameBodyCatalog.definitions.find(d => d.id === 'GND-01').geometry.push({id:'second',body_id:'base',purpose:['collision'],shape:{type:'box',center_mm:[0,0,0],size_mm:[10,10,10]}});
const oneBodyFixture = {...collisionFixture, components:[collisionFixture.components[0]]};
assert.deepEqual(validate(sameBodyCatalog, oneBodyFixture).collision, {collisions:[],unknown:[]});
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

// 実fixtureの元の剛体・接続・ジョイントを残して方向別の反力経路を生成する。
const loadGraph = (fixture,kind,direction) => {
  const result = validate(catalog,fixture);
  return buildLoadPathGraph({fixture,components:result.components,defs:result.defs,bodyPose:result.bodyPose,kind,direction});
};
const axialLoads = loadGraph(bearings,'force',[0,0,1]);
const bearingEdge = id => JSON.stringify(['joint',id,'rotation']);
assert.equal(axialLoads.edges.find(e => e.id === bearingEdge('bearing1')).capacity,5000);
assert.equal(assessGeneratedLoadPath({graph:axialLoads,source:loadBodyId('shaft','shaft'),demand:500}).status,'ambiguous');
const radialLoads = loadGraph(bearings,'force',[1,0,0]);
assert.equal(radialLoads.edges.find(e => e.id === bearingEdge('bearing1')).reason,'bearing_radial');
const torqueLoads = loadGraph(bearings,'torque',[0,0,1]);
assert.equal(torqueLoads.edges.find(e => e.id === bearingEdge('bearing1')).support,'blocked');
assert.equal(torqueLoads.edges.find(e => e.id === bearingEdge('motor')).support,'unknown');
const singleBearing = clone(bearings);
singleBearing.connections = singleBearing.connections.filter(c => !['motor_shaft','bearing2_shaft'].includes(c.id));
const onePath = loadGraph(singleBearing,'force',[0,0,1]);
assert.equal(assessGeneratedLoadPath({graph:onePath,source:loadBodyId('shaft','shaft'),demand:500}).status,'unknown');
const disconnected = clone(singleBearing); disconnected.connections = disconnected.connections.filter(c => c.id !== 'bearing1_shaft');
assert.equal(assessGeneratedLoadPath({graph:loadGraph(disconnected,'force',[0,0,1]),source:loadBodyId('shaft','shaft'),demand:500}).status,'no_path');
const gripping = loadGraph(toolFixture,'force',[0,0,1]);
assert.equal(gripping.edges.find(e => e.id === JSON.stringify(['connection','workpiece_grip'])).capacity,5000);
assert.equal(assessGeneratedLoadPath({graph:gripping,source:loadBodyId('workpiece','body'),demand:500}).status,'unknown');
const gripTorque = loadGraph(toolFixture,'torque',[0,0,1]);
assert.equal(gripTorque.edges.find(e => e.id === JSON.stringify(['connection','workpiece_grip'])).capacity,60);
assert.equal(loadGraph(slide,'force',[0,0,1]).edges.find(e => e.id === JSON.stringify(['joint','guide','slide'])).support,'blocked');
assert.equal(loadGraph(slide,'force',[0,0,1]).edges.find(e => e.id === JSON.stringify(['joint','actuator','slide'])).support,'unknown');
const obliqueLoads = loadGraph(bearings,'force',[Math.SQRT1_2,0,Math.SQRT1_2]);
assert.equal(obliqueLoads.edges.find(e => e.id === bearingEdge('bearing1')).support,'unknown');
assert.equal(loadGraph(belt,'force',[0,0,1]).edges.find(e => e.reason === 'belt_load_transfer_unknown').support,'unknown');
const rotatedLoads = loadGraph(transformedBearings,'force',[0,-1,0]);
assert.deepEqual(rotatedLoads.edges,axialLoads.edges);
assert.equal(assessGeneratedLoadPath({graph:rotatedLoads,source:loadBodyId('shaft','shaft'),demand:500}).status,'ambiguous');
assert.throws(() => loadGraph(bearings,'force',[0,0,2]),/反力方向または種類不正/);
assert.throws(() => assessGeneratedLoadPath({graph:axialLoads,source:loadBodyId('missing','body'),demand:1}),/反力源の剛体がない/);
console.log('PASS 実fixtureからの方向別反力経路: 容量・分岐・切断・自由方向・全体変換');

// 接触点に入力した工具側荷重を両側に作用させ、各経路を独立に調べる。
const cuttingLoads = (fixture,forceOnTool,torqueOnTool,point=fixture.expectations.contact.point_mm) => {
  const result = validate(catalog,fixture);
  return assessCuttingLoads({fixture,components:result.components,defs:result.defs,bodyPose:result.bodyPose,tool:{componentId:'drill',featureId:'cutting'},workpiece:{componentId:'workpiece',featureId:'workpiece'},point,forceOnTool,torqueOnTool});
};
for (const fixture of [toolFixture,workFixture]) {
  const assessed = cuttingLoads(fixture,[0,0,500],[0,0,4]);
  assert.deepEqual(assessed.loads.force.tool.vector,[0,0,500]);
  assert.ok(vectorClose(assessed.loads.force.workpiece.vector,[0,0,-500]));
  assert.ok(vectorClose(assessed.loads.torque.workpiece.vector,[0,0,-4]));
  assert.equal(assessed.loads.force.tool.status,'unknown');
  assert.equal(assessed.loads.force.workpiece.status,'unknown');
  const cut = clone(fixture); cut.connections = cut.connections.filter(c => c.id !== 'workpiece_grip');
  const severed = cuttingLoads(cut,[0,0,500],[0,0,4]);
  assert.equal(severed.loads.force.workpiece.status,'no_path');
  assert.equal(severed.loads.force.tool.status,'unknown');
  const cutTool = clone(fixture); cutTool.connections = cutTool.connections.filter(c => c.id !== 'tool_grip');
  const severedTool = cuttingLoads(cutTool,[0,0,500],[0,0,4]);
  assert.equal(severedTool.loads.force.tool.status,'no_path');
  assert.equal(severedTool.loads.force.workpiece.status,'unknown');
  const boundary = cuttingLoads(fixture,[0,0,5000],[0,0,60]);
  assert.equal(boundary.loads.force.tool.capacityExceededCandidates.length,0);
  assert.equal(boundary.loads.torque.workpiece.capacityExceededCandidates.length,0);
  const excess = cuttingLoads(fixture,[0,0,6000],[0,0,70]);
  for (const side of ['tool','workpiece']) {
    assert.equal(excess.loads.force[side].status,'unknown');
    assert.ok(excess.loads.force[side].capacityExceededCandidates.some(x => x.capacity === 5000));
    assert.ok(excess.loads.torque[side].capacityExceededCandidates.some(x => x.capacity === 60));
  }
  const rotation = [[1,0,0],[0,0,-1],[0,1,0]], shift = [200,-30,80], moved = clone(fixture);
  for (const c of moved.components) { c.position_mm = add(mat(rotation,c.position_mm),shift); c.orientation = multiply(rotation,c.orientation); }
  moved.expectations.contact.point_mm = add(mat(rotation,moved.expectations.contact.point_mm),shift);
  const turned = cuttingLoads(moved,mat(rotation,[0,0,500]),mat(rotation,[0,0,4]));
  for (const kind of ['force','torque']) for (const side of ['tool','workpiece']) {
    assert.equal(turned.loads[kind][side].status,assessed.loads[kind][side].status);
    assert.deepEqual(turned.loads[kind][side].edges,assessed.loads[kind][side].edges);
    assert.ok(vectorClose(turned.loads[kind][side].vector,mat(rotation,assessed.loads[kind][side].vector)));
  }
  assert.throws(() => cuttingLoads(fixture,[0,0,500],[0,0,4],add(fixture.expectations.contact.point_mm,[1,0,0])),/接触条件/);
  assert.equal(cuttingLoads(fixture,[0,0,0],[0,0,0]).loads.force.tool.status,'no_load');
  assert.equal(cuttingLoads(fixture,[0,0,0],[0,0,4]).loads.torque.workpiece.status,'unknown');
}
assert.throws(() => cuttingLoads(toolFixture,[NaN,0,0],[0,0,0]),/荷重ベクトル不正/);
console.log('PASS 加工点両側の反力: 逆向き荷重、片側切断、保持容量超過候補、全体変換');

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
