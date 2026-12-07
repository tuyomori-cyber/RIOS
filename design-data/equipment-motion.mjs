import {bodyKey} from './identifiers.mjs';
import {rigidGroups} from './rigid-groups.mjs';
import {analyzeParallelJoints} from './parallel-joints.mjs';
import {diagnoseEquipment} from './equipment-diagnostics.mjs';

// Only motions constructed here have the continuous, fixed-orientation
// translation guarantee; a similarly shaped user object is not evidence.
const verifiedFeedMotions=new WeakMap();
export function isVerifiedFeedMotion(motion,model) { return motion!==null&&typeof motion==='object'&&model!==undefined&&verifiedFeedMotions.has(motion)&&verifiedFeedMotions.get(motion)===model; }

// 初期姿勢から、共通の直線拘束の片側とその回転支持群を並進する限定試作。
export function createFeedMotion(model, {componentId, jointId}) {
  const groups=analyzeParallelJoints(model), slide=groups.find(g=>g.members.some(m=>m.componentId===componentId && m.jointId===jointId));
  if (!slide || slide.type!=='prismatic' || slide.status!=='ok' || !slide.commonRange) throw Error('送り拘束を検証できません');
  const member=slide.members.find(m=>m.componentId===componentId && m.jointId===jointId);
  const component=model.components.get(componentId), joint=model.defs.get(component.definition_id).joints.find(j=>j.id===jointId);
  const initial=joint.initial_displacement??0, {find}=rigidGroups(model);
  const fixed=find(bodyKey(componentId,joint.parent_body_id)), moving=find(bodyKey(componentId,joint.child_body_id));
  const adjacency=new Map();
  for (const group of groups) {
    if (group===slide) continue;
    if (group.type!=='revolute') throw Error('複数段の並進は未対応');
    if (group.conflicts.length) throw Error('回転拘束が不整合');
    for (const [a,b] of [[group.a,group.b],[group.b,group.a]]) {
      if (!adjacency.has(a)) adjacency.set(a,[]);
      adjacency.get(a).push(b);
    }
  }
  const movingGroups=new Set([moving]), queue=[moving];
  for (const id of queue) for (const next of adjacency.get(id)??[]) if (!movingGroups.has(next)) { movingGroups.add(next); queue.push(next); }
  if (movingGroups.has(fixed)) throw Error('送りを横断する拘束は未対応');
  const orientation=model.bodyPose(component,joint.parent_body_id).orientation;
  const axis=orientation.map(row=>row.reduce((sum,x,i)=>sum+x*joint.axis[i],0));
  const motion={
    range: Object.freeze(slide.commonRange.map(q=>initial+member.sign*(q-slide.initial)).sort((a,b)=>a-b)),
    isMovingBody(c,id) {
      model.bodyPose(c,id); // Validate the body against the original model.
      return movingGroups.has(find(bodyKey(c.id,id)));
    },
    poseAt(q) {
      if (!Number.isFinite(q) || q<this.range[0]-1e-8 || q>this.range[1]+1e-8) throw Error('送り位置が可動範囲外');
      const delta=axis.map(x=>x*(q-initial));
      return (c,id)=> {
        const pose=model.bodyPose(c,id);
        return movingGroups.has(find(bodyKey(c.id,id))) ? {...pose,position:pose.position.map((x,i)=>x+delta[i])} : pose;
      };
    }
  };
  Object.freeze(motion);verifiedFeedMotions.set(motion,model);return motion;
}

// 標本点だけを判定する。標本間の離隔は証明しない。
export function diagnoseFeedSamples(model, fixture, motion, positions) {
  if (!Array.isArray(positions) || positions.length===0) throw Error('送り標本が必要');
  const samples=positions.map(position=>({position,diagnostic:diagnoseEquipment(fixture.connections,model.components,model.defs,motion.poseAt(position))}));
  return {status:samples.some(s=>s.diagnostic.geometry.status==='overlap')?'overlap':'unknown',reasons:['between_samples_unverified'],samples};
}
