import {analyzeBeltDrive} from './drive-network.mjs';
import {rigidGroups} from './rigid-groups.mjs';
import {bodyKey,portKey} from './identifiers.mjs';

// Ideal single-belt tangential load only; no pretension, slip or efficiency.
export function assessIdealBeltCapacity({model,fixture,requiredTorqueNm}) {
  if(!Number.isFinite(requiredTorqueNm)||requiredTorqueNm<0) throw Error('ベルト要求トルク不正');
  const r=fixture.machining,unknown=reason=>({status:'unknown',reason});
  const drive=analyzeBeltDrive(model,[{componentId:r.motor_component,featureId:r.motor_feature,speed:1}]);
  if(drive.status!=='kinematic_only'||drive.edges.length!==1)return unknown('single_belt_drive_unverified');
  const tool=model.components.get(r.tool_component),work=model.components.get(r.workpiece_component);
  const feature=(c,id)=>model.defs.get(c.definition_id).features.find(f=>f.id===id);
  const {find}=rigidGroups(model),nodes=[find(bodyKey(tool.id,feature(tool,r.tool_feature).body_id)),find(bodyKey(work.id,feature(work,r.workpiece_feature).body_id))];
  const network=drive.networks.find(n=>n.status==='ok'&&nodes.filter(node=>Object.hasOwn(n.speeds,node)).length===1);
  if(!network)return unknown('rotating_side_unverified');
  const rotating=nodes.find(node=>Object.hasOwn(network.speeds,node));
  const belts=[];
  for(const c of model.components.values())for(const f of model.defs.get(c.definition_id).features.filter(x=>x.type==='open_belt'))belts.push({c,f});
  if(belts.length!==1)return unknown('single_belt_unverified');
  const {c,f}=belts[0],ends=f.end_port_ids.map(id=>model.connection.links.get(portKey(c.id,id)));
  if(ends.some(x=>!x))return unknown('belt_not_connected');
  const wheel=ends.map(e=>drive.wheels.get(portKey(e.c.id,e.p.id))).find(w=>w?.node===rotating);
  if(!wheel||!Number.isFinite(f.max_tension_difference_n)||f.max_tension_difference_n<=0)return unknown('belt_capacity_unverified');
  const requiredN=requiredTorqueNm/(wheel.diameter/2000),limitN=f.max_tension_difference_n;
  return {status:requiredN>limitN?'over_limit':'within_limit',requiredN,limitN,diameterMm:wheel.diameter,componentId:c.id,reasons:['ideal_tension_difference_only','pretension_slip_efficiency_unverified']};
}
