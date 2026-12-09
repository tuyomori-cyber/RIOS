import {validateConnections} from './connections.mjs';
import {assessLoadPath} from './network.mjs';
import {bodyKey,compositeId,portKey} from './identifiers.mjs';

const EPS = 1e-8;
const dot = (a,b) => a.reduce((sum,x,i) => sum+x*b[i],0);
const norm = a => Math.sqrt(dot(a,a));
const mat = (m,v) => m.map(row => dot(row,v));
export const loadBodyId = bodyKey;
const edgeId = compositeId;
const relation = (direction,axis) => {
  const v = Math.abs(dot(direction,axis));
  return Math.abs(v-1) <= EPS ? 'axial' : v <= EPS ? 'radial' : 'oblique';
};

// 呼び出し側が部品定義、ID、姿勢と部品内ジョイントの木を検証した初期姿勢。
// 生成するのは接触位置・モーメント腕を考慮しない、単一成分の接続グラフ。
export function buildLoadPathGraph({fixture,components,defs,bodyPose,kind,direction,activeDrives=[],mvpRotaryDrive=null,mvpSupport=false}) {
  if (!['force','torque'].includes(kind) || !Array.isArray(direction) || direction.length !== 3 || !direction.every(Number.isFinite) || Math.abs(norm(direction)-1)>EPS) throw Error('反力方向または種類不正');
  const active=new Set();
  for (const ref of activeDrives) {
    const c=components.get(ref.componentId), def=c && defs.get(c.definition_id), f=def?.features.find(x=>x.id===ref.featureId && x.type==='linear_drive');
    if (!f || !def.joints.some(j=>j.id===f.joint_id && j.type==='prismatic') || !Number.isFinite(f.max_force_n) || f.max_force_n<=0 || active.has(compositeId(c.id,f.id))) throw Error('反力用の駆動指定不正');
    active.add(compositeId(c.id,f.id));
  }
  const {links} = validateConnections(fixture.connections,components,defs,bodyPose);
  const nodes = [], grounds = [], edges = [], bodyCapacities = [];
  for (const c of components.values()) {
    const def = defs.get(c.definition_id);
    for (const body of def.bodies) nodes.push(loadBodyId(c.id,body.id));
    for (const feature of def.features) if (feature.type === 'ground') grounds.push(loadBodyId(c.id,feature.body_id));
    for (const feature of def.features) if (feature.type === 'shaft_capacity' && feature.axis && kind === 'torque') {
      const axis=mat(bodyPose(c,feature.body_id).orientation,feature.axis);
      if (relation(direction,axis)==='axial' && Number.isFinite(feature.max_torque_nm) && feature.max_torque_nm>0) bodyCapacities.push({node:loadBodyId(c.id,feature.body_id),componentId:c.id,bodyId:feature.body_id,featureId:feature.id,capacity:feature.max_torque_nm,reason:'shaft_axial_torque_capacity'});
    }
    for (const joint of def.joints) {
      const axis = mat(bodyPose(c,joint.parent_body_id).orientation,joint.axis);
      const alignment = relation(direction,axis);
      const bearing = def.features.find(f => f.type === 'bearing' && f.joint_id === joint.id);
      const drive = def.features.some(f => ['rotary_drive','linear_drive'].includes(f.type) && f.joint_id === joint.id);
      const activeLinear = def.features.find(f=>f.type==='linear_drive' && f.joint_id===joint.id && active.has(compositeId(c.id,f.id)));
      let support = 'unknown', capacity = null, reason = 'joint_capacity_or_constraint_unknown';
      const mvpTorque = mvpSupport && kind==='torque' && alignment==='axial' && Number.isFinite(joint.mvp_axial_torque_nm) && joint.mvp_axial_torque_nm>=0;
      const rotaryActive = mvpRotaryDrive && mvpRotaryDrive.componentId===c.id && def.features.some(f=>f.id===mvpRotaryDrive.featureId && f.type==='rotary_drive' && f.joint_id===joint.id);
      if (mvpTorque && (joint.type==='prismatic' || (joint.type==='revolute' && rotaryActive))) {
        support='supported'; capacity=joint.mvp_axial_torque_nm; reason='mvp_joint_axial_torque';
      } else if (joint.type==='prismatic' && kind==='force' && alignment==='axial' && activeLinear) {
        support='supported'; capacity=activeLinear.max_force_n; reason='explicit_active_linear_drive';
      } else if (joint.type === 'revolute' && kind === 'torque' && alignment === 'axial' && !drive) {
        support = 'blocked'; reason = 'free_revolute_axis';
      } else if (joint.type === 'prismatic' && kind === 'force' && alignment === 'axial' && !drive) {
        support = 'blocked'; reason = 'free_prismatic_axis';
      } else if (joint.type === 'revolute' && kind === 'force' && bearing && alignment !== 'oblique') {
        const value = alignment === 'axial' ? bearing.axial_load_n : bearing.radial_load_n;
        if (Number.isFinite(value) && value >= 0) { support = 'supported'; capacity = value; reason = `bearing_${alignment}`; }
      }
      edges.push({id:edgeId('joint',c.id,joint.id),a:loadBodyId(c.id,joint.parent_body_id),b:loadBodyId(c.id,joint.child_body_id),support,capacity,reason});
    }
  }
  for (const connection of fixture.connections) {
    const endpoints = [connection.a,connection.b].map(ref => {
      const c = components.get(ref.component_id), def = defs.get(c.definition_id);
      return {c,def,port:def.ports.find(p => p.id === ref.port_id)};
    });
    const [a,b] = endpoints;
    if (a.port.body_id === null || b.port.body_id === null) continue;
    let support = 'unknown', capacity = null, reason = 'connection_capacity_unknown';
    if (a.port.kind === 'fixed' && connection.load_capacity) {
      const spec=connection.load_capacity, axis=mat(bodyPose(a.c,a.port.body_id).orientation,spec.axis_on_a);
      const value=kind==='force' ? spec.axial_force_n : spec.axial_torque_nm;
      if (relation(direction,axis)==='axial' && Number.isFinite(value) && value>0) { support='supported'; capacity=value; reason='fixed_axial_capacity'; }
      else reason='fixed_direction_or_capacity_unknown';
    } else if (a.port.kind === 'grip') {
      const holder = endpoints.find(e => e.port.role === 'holder');
      const axis = mat(bodyPose(holder.c,holder.port.body_id).orientation,holder.port.axis);
      const feature = holder.def.features.find(f => f.type === 'grip_capacity' && f.port_id === holder.port.id);
      const value = kind === 'force' ? feature?.max_axial_force_n : feature?.max_torque_nm;
      if (relation(direction,axis) === 'axial' && Number.isFinite(value) && value >= 0) { support = 'supported'; capacity = value; reason = 'grip_axial_capacity'; }
      else reason = 'grip_direction_or_capacity_unknown';
    }
    edges.push({id:edgeId('connection',connection.id),a:loadBodyId(a.c.id,a.port.body_id),b:loadBodyId(b.c.id,b.port.body_id),support,capacity,reason});
  }
  // ベルトの力・トルクの反力は未定義。接続両端間の可能性を除外しない。
  for (const c of components.values()) for (const belt of defs.get(c.definition_id).features.filter(f => f.type === 'open_belt')) {
    const ends = belt.end_port_ids.map(id => links.get(portKey(c.id,id)));
    if (ends.every(Boolean)) {
      const aligned=ends.every(e=>e.p.axis && relation(direction,mat(bodyPose(e.c,e.p.body_id).orientation,e.p.axis))==='axial');
      const rated=mvpSupport && kind==='torque' && aligned && Number.isFinite(belt.mvp_axial_torque_nm) && belt.mvp_axial_torque_nm>=0;
      edges.push({id:edgeId('belt',c.id,belt.id),a:loadBodyId(ends[0].c.id,ends[0].p.body_id),b:loadBodyId(ends[1].c.id,ends[1].p.body_id),support:rated?'supported':'unknown',capacity:rated?belt.mvp_axial_torque_nm:null,reason:rated?'mvp_belt_axial_torque':'belt_load_transfer_unknown'});
    }
  }
  return {nodes,grounds,edges,bodyCapacities,kind,direction:[...direction]};
}

export function assessGeneratedLoadPath({graph,source,demand}) {
  if (!Number.isFinite(demand) || demand < 0) throw Error('反力入力不正');
  if (!graph.nodes.includes(source)) throw Error('反力源の剛体がない');
  if (!graph.grounds.length) return {status:'unknown',reason:'ground_not_defined'};
  const result = assessLoadPath({edges:graph.edges,source,grounds:graph.grounds,demand});
  const pathNodes = new Set([source]);
  for (const id of result.edges ?? []) { const edge=graph.edges.find(e=>e.id===id); pathNodes.add(edge.a); pathNodes.add(edge.b); }
  const bodyCapacityExceededCandidates = result.edges ? (graph.bodyCapacities ?? []).filter(c=>pathNodes.has(c.node) && demand>c.capacity) : [];
  // 剛体内部の容量、偏心・モーメントと接点の荷重はまだ経路に組み込まれていない。
  if (result.status === 'ok') return {...result,status:'unknown',reason:'body_capacity_and_load_application_unverified',bodyCapacityExceededCandidates};
  return {...result,bodyCapacityExceededCandidates};
}
