import {assessEquipmentCuttingSupport} from './equipment-support.mjs';
import {buildLoadPathGraph,loadBodyId} from './load-path-graph.mjs';
import {diagnoseEquipment} from './equipment-diagnostics.mjs';

// Initial-pose inventory, not a proof of all contacts over a motion interval.
export function auditSupportContacts({model,fixture,kind,side,demand}) {
  if(!['force','torque'].includes(kind)||!['tool','workpiece'].includes(side)||!Number.isFinite(demand)||demand<=0)throw Error('支持接触診断の入力不正');
  const r=fixture.machining,support=assessEquipmentCuttingSupport({model,fixture,requiredForceN:kind==='force'?demand:0,requiredTorqueNm:kind==='torque'?demand:0});
  const load=support.loads[kind][side];
  if(!load.edges?.length)return {status:'unknown',reason:'single_path_not_available',kind,side,contacts:[],uncertain:[],unconfirmedConnections:[]};
  const graph=buildLoadPathGraph({fixture,components:model.components,defs:model.defs,bodyPose:model.bodyPose,kind,direction:load.direction,activeDrives:[{componentId:r.actuator_component,featureId:r.actuator_feature}]});
  const path=load.edges.map(id=>graph.edges.find(e=>e.id===id));
  if(path.some(e=>!e))throw Error('支持経路の辺がありません');
  const nodes=new Set(path.flatMap(e=>[e.a,e.b]));
  const diagnostic=diagnoseEquipment(fixture.connections,model.components,model.defs,model.bodyPose),contacts=[],uncertain=[],unconfirmedConnections=[];
  for(const pair of diagnostic.geometry.pairs){
    const a=loadBodyId(pair.a.componentId,pair.a.bodyId),b=loadBodyId(pair.b.componentId,pair.b.bodyId);
    if(!nodes.has(a)&&!nodes.has(b))continue;
    const links=graph.edges.filter(e=>(e.a===a&&e.b===b)||(e.a===b&&e.b===a));
    const cutting=[pair.a.componentId,pair.b.componentId].includes(r.tool_component)&&[pair.a.componentId,pair.b.componentId].includes(r.workpiece_component);
    const entry={a:pair.a,b:pair.b,status:pair.status,category:cutting?'cutting_contact':links.length?'modeled_connection':'unmodeled_contact',edgeIds:links.map(e=>e.id),reasons:pair.reasons};
    if(pair.status==='contact'||pair.status==='overlap')contacts.push(entry);
    else if(pair.status==='unknown'||pair.status==='nonoverlap')uncertain.push(entry);
    else if(pair.status==='separated'&&links.length)unconfirmedConnections.push(entry);
  }
  return {status:'unknown',reason:'contact_support_and_motion_unverified',kind,side,pathEdges:[...load.edges],contacts,uncertain,unconfirmedConnections,issues:diagnostic.geometry.issues};
}
