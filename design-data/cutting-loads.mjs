import {assessGeneratedLoadPath,buildLoadPathGraph,loadBodyId} from './load-path-graph.mjs';
import {resolveCuttingContact} from './cutting-contact.mjs';

const vector = v => Array.isArray(v) && v.length === 3 && v.every(Number.isFinite);
const scale = (a,k) => a.map(x => x*k);
const norm = a => Math.hypot(...a);

// 初期姿勢・定義・接続を事前検証した設備に、工具に作用する荷重を明示する。
export function assessCuttingLoads({fixture,components,defs,bodyPose,tool,workpiece,point,forceOnTool,torqueOnTool,activeDrives=[],depthMm=0}) {
  if (![point,forceOnTool,torqueOnTool].every(vector)) throw Error('加工点または荷重ベクトル不正');
  const {drill,work} = resolveCuttingContact({components,defs,bodyPose,tool,workpiece,point,depthMm});
  const evaluate = (kind,load,side) => {
    const demand = norm(load);
    if (!Number.isFinite(demand)) throw Error('荷重の大きさ不正');
    if (demand === 0) return {status:'no_load',vector:[...load],demand:0};
    const direction = scale(load,1/demand);
    const graph = buildLoadPathGraph({fixture,components,defs,bodyPose,kind,direction,activeDrives});
    const source = loadBodyId(side.c.id,side.feature.body_id);
    const result = assessGeneratedLoadPath({graph,source,demand});
    // 不明な辺がある一意の候補経路では、定格超過を確定不合格としない。
    const candidates = result.status === 'unknown' && result.edges ? graph.edges.filter(e => result.edges.includes(e.id) && e.support === 'supported' && e.capacity !== null && demand > e.capacity).map(e => ({id:e.id,capacity:e.capacity,reason:e.reason})) : [];
    return {...result,vector:[...load],direction,demand,capacityExceededCandidates:candidates};
  };
  const loads = {};
  for (const [kind,load] of [['force',forceOnTool],['torque',torqueOnTool]]) {
    loads[kind] = {tool:evaluate(kind,load,drill),workpiece:evaluate(kind,scale(load,-1),work)};
  }
  return {point:[...point],tool:{componentId:drill.c.id,bodyId:drill.feature.body_id},workpiece:{componentId:work.c.id,bodyId:work.feature.body_id},loads};
}
