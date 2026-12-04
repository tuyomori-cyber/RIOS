import {classifyGeometryPair, collectWorldCollisionGeometry} from './collision.mjs';
import {ConnectionValidationError, validateConnections} from './connections.mjs';
import {buildBeltCollisionEnvelope} from './belt-geometry.mjs';

// 事前にカタログ、ID、部品姿勢、剛体の木構造を検証して渡す。
export function diagnoseEquipment(connections, components, defs, bodyPose) {
  let connection;
  try {
    connection = {status:'valid', ...validateConnections(connections,components,defs,bodyPose)};
  } catch (error) {
    if (!(error instanceof ConnectionValidationError)) throw error;
    connection = {status:'invalid', reason:error.message};
  }
  const {bodies,nonRigid} = collectWorldCollisionGeometry(components,defs,bodyPose);
  const issues = [];
  for (const ref of nonRigid) {
    const c=components.get(ref.componentId), def=defs.get(c.definition_id);
    if (!def.features?.some(f=>f.type==='open_belt' && (f.collision_width_mm!==undefined || f.collision_thickness_mm!==undefined))) {
      issues.push({reason:'non_rigid_geometry_unavailable',...ref}); continue;
    }
    const result=buildBeltCollisionEnvelope(c,def,connection.status==='valid'?connection:null,defs);
    if (result.body) bodies.push(result.body);
    else issues.push({reason:result.reason,...ref});
  }
  for (const body of bodies) {
    if (!body.shapes.length) issues.push({reason:'missing_geometry',componentId:body.componentId,bodyId:body.bodyId});
    for (const shape of body.shapes) if (shape.type === 'unsupported') issues.push({reason:'unsupported_geometry',componentId:shape.componentId,bodyId:shape.bodyId,geometryId:shape.geometryId});
  }
  if (bodies.length < 2) issues.push({reason:'insufficient_rigid_bodies'});
  const pairs = [];
  for (let i=0;i<bodies.length;i++) for (let j=i+1;j<bodies.length;j++) {
    const a = bodies[i], b = bodies[j], shapePairs = []; let provenOverlap=false;
    for (const x of a.shapes) for (const y of b.shapes) {
      const result=classifyGeometryPair(x,y);
      if (result==='overlap' && ((a.quality==='exact' || x.guaranteed_solid) && (b.quality==='exact' || y.guaranteed_solid))) provenOverlap=true;
      shapePairs.push({a:x.geometryId,b:y.geometryId,result});
    }
    const results = shapePairs.map(pair => pair.result);
    const exact = a.quality === 'exact' && b.quality === 'exact';
    const bounded = ['exact','outer_bound'].includes(a.quality) && ['exact','outer_bound'].includes(b.quality);
    const reasons = [];
    if (!a.shapes.length || !b.shapes.length) reasons.push('missing_geometry');
    if (results.includes('unknown')) reasons.push('unsupported_shape_pair');
    if (a.quality === 'approximate' || b.quality === 'approximate') reasons.push('approximate_geometry');
    let status = 'unknown';
    if (provenOverlap) status = 'overlap';
    else if (!reasons.length && results.every(r => r === 'separated')) status = 'separated';
    else if (!reasons.length && exact && results.includes('contact') && !results.includes('overlap')) status = 'contact';
    // 外包同士が接触・離隔のみなら、実体の内部重複がないことは証明できる。
    // 実際の表面接触までは断定できないので contact と区別する。
    else if (!reasons.length && bounded && results.every(r=>r==='contact' || r==='separated')) status = 'nonoverlap';
    else if (!reasons.length) reasons.push('outer_bound_not_separated');
    pairs.push({a:{componentId:a.componentId,bodyId:a.bodyId,quality:a.quality},b:{componentId:b.componentId,bodyId:b.bodyId,quality:b.quality},status,reasons,shapePairs});
  }
  const geometryStatus = pairs.some(p => p.status === 'overlap') ? 'overlap' : issues.length || pairs.some(p => p.status === 'unknown') ? 'unknown' : 'clear';
  const status = connection.status === 'invalid' ? 'invalid_connection' : geometryStatus;
  return {status,connection,geometry:{status:geometryStatus,pairs,issues}};
}
