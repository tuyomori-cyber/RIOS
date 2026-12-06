// 静的接続の試作検証。姿勢とカタログの基本参照は呼び出し側で検証する。
import {portKey} from './identifiers.mjs';
const EPS = 1e-8;
const add = (a,b) => a.map((v,i) => v+b[i]);
const sub = (a,b) => a.map((v,i) => v-b[i]);
const scale = (a,n) => a.map(v => v*n);
const dot = (a,b) => a.reduce((s,v,i) => s+v*b[i],0);
const norm = a => Math.sqrt(dot(a,a));
const mat = (m,v) => m.map(row => dot(row,v));
const close = (a,b) => Math.abs(a-b) <= EPS;
const unit = a => Array.isArray(a) && a.length === 3 && a.every(Number.isFinite) && close(norm(a),1);
const cross = (a,b) => [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const rotation = m => Array.isArray(m) && m.length===3 && m.every(unit) && close(dot(m[0],m[1]),0) && close(dot(m[0],m[2]),0) && close(dot(m[1],m[2]),0) && close(dot(m[0],cross(m[1],m[2])),1);
const multiply = (a,b) => a.map(row=>b[0].map((_,i)=>row.reduce((s,x,j)=>s+x*b[j][i],0)));
export class ConnectionValidationError extends Error {}
const fail = message => { throw new ConnectionValidationError(message); };

export function validatePortDefinitions(def) {
  const bodies = new Set(def.bodies.map(b => b.id));
  for (const p of def.ports) {
    if (p.body_id !== null && !bodies.has(p.body_id)) fail(`${def.id}/${p.id}: body参照不正`);
    if (p.body_id === null && (def.bodies.length || p.kind !== 'belt')) fail(`${def.id}/${p.id}: 非剛体ポート不正`);
    if (p.axis && !unit(p.axis)) fail(`${def.id}/${p.id}: 軸不正`);
    if (p.orientation_on_body !== undefined && (p.kind!=='fixed' || !['mount','shaft_end_20'].includes(p.interface) || !rotation(p.orientation_on_body))) fail(`${def.id}/${p.id}: 固定ポート姿勢不正`);
    if (p.attachment && (p.kind !== 'fixed' || p.interface !== 'shaft_surface_20' || p.attachment.kind !== 'axis_segment' || !unit(p.attachment.axis) || !Number.isFinite(p.attachment.min_mm) || !Number.isFinite(p.attachment.max_mm) || p.attachment.min_mm >= p.attachment.max_mm)) fail(`${def.id}/${p.id}: 取付領域不正`);
    if (p.interface === 'shaft_surface_20' && !p.attachment) fail(`${def.id}/${p.id}: 軸上取付領域が必要`);
    if (p.interface === 'shaft_bore_20' && (p.kind !== 'fixed' || !unit(p.axis) || !Number.isFinite(p.occupancy_width_mm) || p.occupancy_width_mm <= 0)) fail(`${def.id}/${p.id}: 軸受取付寸法または軸不正`);
    if (p.interface === 'planar_mount' && (p.kind !== 'fixed' || !unit(p.axis))) fail(`${def.id}/${p.id}: 取付面法線不正`);
    if (p.kind === 'grip') {
      if (!unit(p.axis) || p.interface !== 'cylindrical_grip' || !['holder','held'].includes(p.role)) fail(`${def.id}/${p.id}: 把持ポート不正`);
      if (p.role === 'holder' && (!Array.isArray(p.diameter_range_mm) || p.diameter_range_mm.length !== 2 || !p.diameter_range_mm.every(Number.isFinite) || !(p.diameter_range_mm[0] > 0) || !(p.diameter_range_mm[1] >= p.diameter_range_mm[0]))) fail(`${def.id}/${p.id}: 把持径範囲不正`);
      if (p.role === 'held' && (!Number.isFinite(p.diameter_mm) || !(p.diameter_mm > 0) || !Number.isFinite(p.grip_length_mm) || !(p.grip_length_mm > 0))) fail(`${def.id}/${p.id}: 把持径または把持長不正`);
      if (p.role === 'holder' && (!Number.isFinite(p.grip_width_mm) || !(p.grip_width_mm > 0) || !Number.isFinite(p.min_grip_length_mm) || !(p.min_grip_length_mm > 0) || p.min_grip_length_mm > p.grip_width_mm)) fail(`${def.id}/${p.id}: 保持幅または必要把持長不正`);
    }
  }
}

// 入力は検証済み定義と部品、剛体のワールド姿勢。グループや干渉には触れない。
export function validateConnections(connections, components, defs, bodyPose) {
  const endpoint = e => {
    const c = components.get(e.component_id); if (!c) fail(`部品がない: ${e.component_id}`);
    const p = defs.get(c.definition_id).ports.find(x => x.id === e.port_id); if (!p) fail(`ポートがない: ${e.component_id}/${e.port_id}`);
    let local = p.position_mm || [0,0,0];
    if (p.attachment) {
      if (p.attachment.kind !== 'axis_segment' || !Number.isFinite(e.attachment?.offset_mm)) fail('軸上取付位置が必要');
      const offset = e.attachment.offset_mm;
      if (offset < p.attachment.min_mm || offset > p.attachment.max_mm) fail('取付位置が軸の範囲外');
      local = add(local,scale(p.attachment.axis,offset));
    } else if (e.attachment) fail('取付領域がないポートに取付位置を指定');
    const pose = p.body_id === null ? null : bodyPose(c,p.body_id);
    return {c,p,position:pose ? add(pose.position,mat(pose.orientation,local)) : null,axis:pose && p.axis ? mat(pose.orientation,p.axis) : pose && p.attachment ? mat(pose.orientation,p.attachment.axis) : null};
  };
  const seen = new Map(), occupancy = new Map(), links = new Map(), connectionIds = new Set(), fixedPairs = [], fixedConnections = [];
  const compatible = (a,b) => a === b && ['mount','planar_mount','shaft_end_20','cylindrical_grip'].includes(a) || [a,b].sort().join('/') === 'shaft_bore_20/shaft_surface_20' || [a,b].sort().join('/') === 'belt_end/belt_wheel';
  for (const conn of connections) {
    if (connectionIds.has(conn.id)) fail(`接続ID重複: ${conn.id}`); connectionIds.add(conn.id);
    const a = endpoint(conn.a), b = endpoint(conn.b);
    if (conn.a.component_id === conn.b.component_id || a.p.kind !== b.p.kind || !compatible(a.p.interface,b.p.interface)) fail(`${conn.id}: ポート不適合`);
    if (conn.load_capacity !== undefined) {
      const cap=conn.load_capacity;
      if (a.p.kind!=='fixed' || a.p.body_id===null || !cap || !unit(cap.axis_on_a) || !['axial_force_n','axial_torque_nm'].some(k=>cap[k]!==undefined) || ['axial_force_n','axial_torque_nm'].some(k=>cap[k]!==undefined && (!Number.isFinite(cap[k]) || cap[k]<=0))) fail(`${conn.id}: 固定接続容量不正`);
    }
    for (const [ref, resolved] of [[conn.a,a],[conn.b,b]]) {
      const k = portKey(ref.component_id,ref.port_id); seen.set(k,(seen.get(k) || 0)+1);
      if (resolved.p.max_connections !== null && seen.get(k) > resolved.p.max_connections) fail(`${ref.component_id}/${ref.port_id}: 接続数超過`);
    }
    if (a.p.kind === 'fixed' || a.p.kind === 'grip') {
      if (!(norm(sub(a.position,b.position)) <= EPS)) fail(`${conn.id}: 接続位置不一致`);
      let relativeOrientation='unknown';
      if (a.p.orientation_on_body && b.p.orientation_on_body) {
        const af=multiply(bodyPose(a.c,a.p.body_id).orientation,a.p.orientation_on_body), bf=multiply(bodyPose(b.c,b.p.body_id).orientation,b.p.orientation_on_body);
        if (af.some((row,i)=>row.some((v,j)=>!close(v,bf[i][j])))) fail(`${conn.id}: 固定ポート姿勢不一致`);
        relativeOrientation='verified';
      }
      if (a.p.interface === 'planar_mount') {
        if (!a.axis || !b.axis || !close(dot(a.axis,b.axis),-1)) fail(`${conn.id}: 取付面の法線が対向しない`);
      } else if (a.axis && b.axis && !close(Math.abs(dot(a.axis,b.axis)),1)) fail(`${conn.id}: 軸不一致`);
      if (a.p.kind === 'grip') {
        if (a.p.role === b.p.role) fail(`${conn.id}: 把持の役割不一致`);
        const holder = a.p.role === 'holder' ? a.p : b.p, held = a.p.role === 'held' ? a.p : b.p;
        if (held.diameter_mm < holder.diameter_range_mm[0] || held.diameter_mm > holder.diameter_range_mm[1]) fail(`${conn.id}: 把持径の範囲外`);
        if (Math.min(holder.grip_width_mm,held.grip_length_mm) < holder.min_grip_length_mm) fail(`${conn.id}: 把持長不足`);
        const holderEndpoint=a.p.role==='holder'?a:b, opening=holderEndpoint.c.grip_openings_mm?.[holder.id];
        if (opening!==undefined && !close(opening,held.diameter_mm)) fail(`${conn.id}: 把持開口径と対象径が不一致`);
      }
      const segment = a.p.attachment ? [a,conn.a,b] : b.p.attachment ? [b,conn.b,a] : null;
      if (segment) {
        const [shaft,ref,receiver] = segment, width = receiver.p.occupancy_width_mm;
        if (!Number.isFinite(width) || width <= 0) fail(`${conn.id}: 取付幅未定義`);
        const lo = ref.attachment.offset_mm-width/2, hi = ref.attachment.offset_mm+width/2;
        if (lo < shaft.p.attachment.min_mm || hi > shaft.p.attachment.max_mm) fail(`${conn.id}: 軸端からはみ出し`);
        const k = portKey(ref.component_id,ref.port_id), intervals = occupancy.get(k) || [];
        if (intervals.some(i => lo < i[1]-EPS && hi > i[0]+EPS)) fail(`${conn.id}: 軸上占有重複`);
        intervals.push([lo,hi]); occupancy.set(k,intervals);
      }
      const bodies=[{componentId:a.c.id,bodyId:a.p.body_id},{componentId:b.c.id,bodyId:b.p.body_id}];
      fixedPairs.push(bodies); fixedConnections.push({id:conn.id,bodies,relativeOrientation});
    } else {
      const belt = a.p.body_id === null ? a : b, wheel = a.p.body_id === null ? b : a;
      if (belt.p.body_id !== null || wheel.p.body_id === null) fail(`${conn.id}: belt端点不正`);
      links.set(portKey(belt.c.id,belt.p.id),wheel);
    }
  }
  return {fixedPairs,fixedConnections,links};
}
