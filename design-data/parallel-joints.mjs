import {bodyKey,unorderedPairKey} from './identifiers.mjs';
import {rigidGroups} from './rigid-groups.mjs';

const EPS=1e-8;
const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0);
const sub=(a,b)=>a.map((x,i)=>x-b[i]);
const add=(a,b)=>a.map((x,i)=>x+b[i]);
const scale=(a,n)=>a.map(x=>x*n);
const norm=a=>Math.hypot(...a);
const mat=(m,v)=>m.map(row=>dot(row,v));

// 速度指令は明示入力。定格や無負荷速度は指令とみなさない。
export function analyzeParallelJoints(model,commands=[]) {
  const {find}=rigidGroups(model), groups=new Map(), cmdMap=new Map();
  // 並列ジョイントの同じ側の剛体同士を、姿勢が検証済みの固定接続で辿る。
  // グループにぶら下がる無関係な把持等を、拘束経路の不足として数えない。
  const verifiedLinks=new Map();
  for (const {bodies:[x,y],relativeOrientation} of model.connection.fixedConnections) {
    if (relativeOrientation!=='verified') continue;
    const a=bodyKey(x.componentId,x.bodyId), b=bodyKey(y.componentId,y.bodyId);
    if (!verifiedLinks.has(a)) verifiedLinks.set(a,[]);
    if (!verifiedLinks.has(b)) verifiedLinks.set(b,[]);
    verifiedLinks.get(a).push(b); verifiedLinks.get(b).push(a);
  }
  const reachable=(start,end)=>{
    const seen=new Set([start]), pending=[start];
    for (let i=0;i<pending.length;i++) for (const next of verifiedLinks.get(pending[i])??[]) if (!seen.has(next)) { seen.add(next); pending.push(next); }
    return seen.has(end);
  };
  for (const command of commands) {
    const c=model.components.get(command.componentId), def=c && model.defs.get(c.definition_id);
    const j=def?.joints.find(x=>x.id===command.jointId);
    if (!j || !Number.isFinite(command.velocity) || !def.features.some(f=>f.joint_id===j.id && (f.type === (j.type==='revolute'?'rotary_drive':'linear_drive')))) throw Error('駆動指令不正');
    const id=bodyKey(c.id,j.id); if (cmdMap.has(id)) throw Error('駆動指令重複'); cmdMap.set(id,command.velocity);
  }
  for (const c of model.components.values()) for (const j of model.defs.get(c.definition_id).joints) {
    const a=find(bodyKey(c.id,j.parent_body_id)),b=find(bodyKey(c.id,j.child_body_id));
    const pose=model.bodyPose(c,j.parent_body_id), axis=mat(pose.orientation,j.axis), origin=add(pose.position,mat(pose.orientation,j.frame_on_parent_mm));
    const id=unorderedPairKey(a,b), initial=j.initial_displacement ?? 0;
    let group=groups.get(id);
    if (!group) { group={a,b,type:j.type,axis,origin,initial,members:[],reasons:[],conflicts:[],ranges:[],commands:[]}; groups.set(id,group); }
    const aligned=Math.abs(Math.abs(dot(group.axis,axis))-1)<=EPS;
    if (a===b) group.conflicts.push('fixed_joint');
    if (group.type!==j.type || !aligned) group.conflicts.push('joint_direction_mismatch');
    if (group.type==='revolute' && aligned) {
      const d=sub(origin,group.origin); if (norm(sub(d,scale(group.axis,dot(d,group.axis))))>EPS) group.conflicts.push('rotation_axes_not_coaxial');
    }
    const sign=(a===group.a ? 1 : -1)*(dot(group.axis,axis)>=0 ? 1 : -1);
    const limit=j.type==='prismatic' ? j.limits_mm : j.limits_rad;
    if (limit) group.ranges.push(limit.map(q=>group.initial+sign*(q-initial)).sort((x,y)=>x-y));
    else if (j.type==='revolute') group.reasons.push('rotation_range_unspecified');
    const member={componentId:c.id,jointId:j.id,sign}; group.members.push(member);
    (group.endpointPairs??=[]).push(a===group.a ? [bodyKey(c.id,j.parent_body_id),bodyKey(c.id,j.child_body_id)] : [bodyKey(c.id,j.child_body_id),bodyKey(c.id,j.parent_body_id)]);
    const cmd=cmdMap.get(bodyKey(c.id,j.id)); if (cmd!==undefined) group.commands.push({...member,velocity:cmd,commonVelocity:sign*cmd});
  }
  for (const group of groups.values()) {
    if (group.ranges.length) {
      group.commonRange=[Math.max(...group.ranges.map(r=>r[0])),Math.min(...group.ranges.map(r=>r[1]))];
      if (group.commonRange[0]>group.commonRange[1]+EPS) group.conflicts.push('joint_range_disjoint');
    } else group.commonRange=null;
    if (group.commands.length>1) {
      if (group.commands.some(c=>Math.abs(c.commonVelocity-group.commands[0].commonVelocity)>EPS)) group.conflicts.push('drive_command_conflict');
      else group.reasons.push('multiple_drive_load_sharing_unverified');
    }
    if (group.members.length>1 && group.endpointPairs.some(pair=>!reachable(group.endpointPairs[0][0],pair[0]) || !reachable(group.endpointPairs[0][1],pair[1]))) group.reasons.push('fixed_relative_pose_unverified');
    delete group.endpointPairs;
    group.reasons=[...new Set(group.reasons)]; group.conflicts=[...new Set(group.conflicts)];
    group.status=group.conflicts.length?'conflict':group.reasons.length?'unknown':'ok';
  }
  return [...groups.values()];
}
