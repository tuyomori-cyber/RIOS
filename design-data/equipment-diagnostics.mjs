import {classifyGeometryPair} from './collision.mjs';
import {ConnectionValidationError, validateConnections} from './connections.mjs';
import {collectCollisionSnapshot} from './collision-snapshot.mjs';
import {interpretStaticShapePairs} from './collision-interpretation.mjs';

// 事前にカタログ、ID、部品姿勢、剛体の木構造を検証して渡す。
export function diagnoseEquipment(connections, components, defs, bodyPose) {
  let connection;
  try {
    connection = {status:'valid', ...validateConnections(connections,components,defs,bodyPose)};
  } catch (error) {
    if (!(error instanceof ConnectionValidationError)) throw error;
    connection = {status:'invalid', reason:error.message};
  }
  const {bodies,issues}=collectCollisionSnapshot({components,defs,bodyPose,connection:connection.status==='valid'?connection:null});
  if (bodies.length < 2) issues.push({reason:'insufficient_rigid_bodies'});
  const pairs = [];
  for (let i=0;i<bodies.length;i++) for (let j=i+1;j<bodies.length;j++) {
    const a = bodies[i], b = bodies[j], shapePairs = [];
    for (const x of a.shapes) for (const y of b.shapes) {
      const result=classifyGeometryPair(x,y);
      shapePairs.push({a:x.geometryId,b:y.geometryId,result});
    }
    const {status,reasons}=interpretStaticShapePairs(a,b,shapePairs);
    pairs.push({a:{componentId:a.componentId,bodyId:a.bodyId,quality:a.quality},b:{componentId:b.componentId,bodyId:b.bodyId,quality:b.quality},status,reasons,shapePairs});
  }
  const geometryStatus = pairs.some(p => p.status === 'overlap') ? 'overlap' : issues.length || pairs.some(p => p.status === 'unknown') ? 'unknown' : 'clear';
  const status = connection.status === 'invalid' ? 'invalid_connection' : geometryStatus;
  return {status,connection,geometry:{status:geometryStatus,pairs,issues}};
}
