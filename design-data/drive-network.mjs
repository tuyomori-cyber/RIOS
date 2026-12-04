import {bodyKey,compositeId,portKey} from './identifiers.mjs';
import {rigidGroups} from './rigid-groups.mjs';
import {traceDrive} from './network.mjs';
import {analyzeParallelJoints} from './parallel-joints.mjs';

const EPS=1e-8;
const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0);
const sub=(a,b)=>a.map((x,i)=>x-b[i]);
const scale=(a,n)=>a.map(x=>x*n);
const norm=a=>Math.hypot(...a);
const mat=(m,v)=>m.map(row=>dot(row,v));

// 指令が与えられた駆動機能だけを有効な源とする。電源・能力は評価しない。
export function analyzeBeltDrive(model,commands=[]) {
  const {find}=rigidGroups(model), ground=new Set(), support=new Map(), issues=[], candidates=[], wheels=new Map();
  for (const c of model.components.values()) for (const f of model.defs.get(c.definition_id).features) if (f.type==='ground') ground.add(find(bodyKey(c.id,f.body_id)));
  if (!ground.size) issues.push({reason:'ground_not_defined'});
  // 一段の並進台のみ対象とする。並列拘束が不整合・未検証なら支持と断定しない。
  const carriers=new Set(ground), uncertainCarriers=new Set();
  for (const g of analyzeParallelJoints(model)) if (g.type==='prismatic' && ground.has(g.a)!==ground.has(g.b)) {
    const carrier=ground.has(g.a)?g.b:g.a;
    if (g.status==='ok') carriers.add(carrier);
    else uncertainCarriers.add(carrier);
  }
  for (const c of model.components.values()) for (const j of model.defs.get(c.definition_id).joints) if (j.type==='revolute') {
    const parent=find(bodyKey(c.id,j.parent_body_id)),child=find(bodyKey(c.id,j.child_body_id));
    if (parent===child || carriers.has(parent)===carriers.has(child)) { issues.push({reason:uncertainCarriers.has(parent)||uncertainCarriers.has(child)?'rotation_carrier_unverified':'rotation_support_not_grounded',componentId:c.id,jointId:j.id}); continue; }
    const carrier=carriers.has(parent)?parent:child, node=carrier===parent?child:parent, pose=model.bodyPose(c,j.parent_body_id);
    const axis=mat(pose.orientation,j.axis), origin=pose.position.map((x,i)=>x+mat(pose.orientation,j.frame_on_parent_mm)[i]);
    const old=support.get(node);
    if (old) {
      const d=sub(origin,old.origin), lateral=sub(d,scale(old.axis,dot(d,old.axis)));
      if (old.carrier!==carrier || Math.abs(Math.abs(dot(old.axis,axis))-1)>EPS || norm(lateral)>EPS) { issues.push({reason:'rotation_support_mismatch',componentId:c.id,jointId:j.id}); old.invalid=true; }
    } else support.set(node,{axis,origin,carrier,invalid:false});
  }
  for (const c of model.components.values()) {
    const def=model.defs.get(c.definition_id);
    for (const f of def.features.filter(x=>x.type==='pulley')) {
      const port=def.ports.find(p=>p.id===f.port_id), node=find(bodyKey(c.id,f.body_id)), basis=support.get(node);
      if (!port?.axis || !Number.isFinite(f.diameter_mm) || f.diameter_mm<=0 || !basis || basis.invalid) { issues.push({reason:'pulley_support_unverified',componentId:c.id,featureId:f.id}); continue; }
      const pose=model.bodyPose(c,f.body_id), axis=mat(pose.orientation,port.axis);
      if (Math.abs(Math.abs(dot(axis,basis.axis))-1)>EPS) { issues.push({reason:'pulley_axis_mismatch',componentId:c.id,featureId:f.id}); continue; }
      const center=pose.position.map((x,i)=>x+mat(pose.orientation,port.position_mm ?? [0,0,0])[i]);
      const delta=sub(center,basis.origin);
      if (norm(sub(delta,scale(basis.axis,dot(delta,basis.axis))))>EPS) { issues.push({reason:'pulley_axis_offset',componentId:c.id,featureId:f.id}); continue; }
      wheels.set(compositeId(c.id,f.port_id),{node,axis,carrier:basis.carrier,sign:dot(axis,basis.axis)>=0?1:-1,diameter:f.diameter_mm});
    }
    for (const f of def.features.filter(x=>x.type==='rotary_drive')) {
      const j=def.joints.find(x=>x.id===f.joint_id);
      if (!j) { issues.push({reason:'drive_joint_missing',componentId:c.id,featureId:f.id}); continue; }
      const a=find(bodyKey(c.id,j.parent_body_id)), b=find(bodyKey(c.id,j.child_body_id));
      const node=carriers.has(a)?b:carriers.has(b)?a:null, basis=support.get(node);
      if (!basis || basis.invalid || carriers.has(a)===carriers.has(b)) { issues.push({reason:'drive_support_unverified',componentId:c.id,featureId:f.id}); continue; }
      const axis=mat(model.bodyPose(c,j.parent_body_id).orientation,j.axis);
      candidates.push({componentId:c.id,featureId:f.id,node,sign:(node===b?1:-1)*(dot(axis,basis.axis)>=0?1:-1)});
    }
  }
  const edges=[];
  for (const c of model.components.values()) for (const f of model.defs.get(c.definition_id).features.filter(x=>x.type==='open_belt')) {
    const ends=f.end_port_ids.map(id=>model.connection.links.get(portKey(c.id,id)));
    if (ends.some(x=>!x)) { issues.push({reason:'belt_not_connected',componentId:c.id,featureId:f.id}); continue; }
    const ws=ends.map(e=>wheels.get(compositeId(e.c.id,e.p.id)));
    if (ws.some(x=>!x)) { issues.push({reason:'belt_end_unverified',componentId:c.id,featureId:f.id}); continue; }
    const [a,b]=ws, delta=sub(ends[1].position,ends[0].position);
    if (a.carrier!==b.carrier) { issues.push({reason:'belt_carriers_differ',componentId:c.id,featureId:f.id}); continue; }
    if (a.node===b.node || Math.abs(Math.abs(dot(a.axis,b.axis))-1)>EPS || Math.abs(dot(delta,a.axis))>EPS || norm(delta)<=Math.abs(a.diameter-b.diameter)/2) { issues.push({reason:'belt_geometry_invalid',componentId:c.id,featureId:f.id}); continue; }
    const ratio=(dot(a.axis,b.axis)>=0?1:-1)*a.diameter/b.diameter*a.sign*b.sign;
    edges.push({id:compositeId('belt',c.id,f.id),a:a.node,b:b.node,ratio});
  }
  const sources=[], seen=new Set();
  for (const cmd of commands) {
    const id=compositeId(cmd.componentId,cmd.featureId), candidate=candidates.find(c=>c.componentId===cmd.componentId && c.featureId===cmd.featureId);
    const component=model.components.get(cmd.componentId), feature=component && model.defs.get(component.definition_id).features.find(f=>f.id===cmd.featureId && f.type==='rotary_drive');
    if (!feature || seen.has(id) || !Number.isFinite(cmd.speed)) throw Error('回転動力源の指令不正');
    seen.add(id);
    if (!candidate) { issues.push({reason:'command_source_support_unverified',componentId:cmd.componentId,featureId:cmd.featureId}); continue; }
    sources.push({node:candidate.node,speed:cmd.speed*candidate.sign});
  }
  const networks=traceDrive({edges,sources});
  for (const node of support.keys()) if (!networks.some(n=>n.nodes.includes(node))) networks.push({nodes:[node],status:'no_source'});
  const status=issues.length ? 'unknown' : networks.some(n=>['multiple_sources','cycle'].includes(n.status)) ? 'conflict' : networks.some(n=>n.status==='no_source') ? 'no_source' : networks.length ? 'kinematic_only' : 'unknown';
  return {status,candidates,wheels,edges,networks,issues};
}
