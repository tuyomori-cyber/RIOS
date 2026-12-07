import {collectWorldCollisionGeometry} from './collision.mjs';
import {buildBeltCollisionEnvelope} from './belt-geometry.mjs';

// A single pose; geometry precision belongs to each body union. The caller
// supplies the validated connection result for this same pose, if available.
export function collectCollisionSnapshot({components,defs,bodyPose,connection}) {
  const {bodies,nonRigid}=collectWorldCollisionGeometry(components,defs,bodyPose),issues=[];
  for(const ref of nonRigid){
    const c=components.get(ref.componentId),def=defs.get(c.definition_id);
    if(!def.features?.some(f=>f.type==='open_belt'&&(f.collision_width_mm!==undefined||f.collision_thickness_mm!==undefined))){issues.push({reason:'non_rigid_geometry_unavailable',...ref});continue;}
    const result=buildBeltCollisionEnvelope(c,def,connection,defs);
    if(result.body)bodies.push(result.body);else issues.push({reason:result.reason,...ref});
  }
  for(const body of bodies){
    if(!body.shapes.length)issues.push({reason:'missing_geometry',componentId:body.componentId,bodyId:body.bodyId});
    for(const shape of body.shapes)if(shape.type==='unsupported')issues.push({reason:'unsupported_geometry',componentId:shape.componentId,bodyId:shape.bodyId,geometryId:shape.geometryId});
  }
  return {bodies,issues};
}
