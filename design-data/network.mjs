// 明示された辺のみを評価する試作。設備からの辺生成は別途必要。
export function assessLoadPath({edges, source, grounds, demand}) {
  if (!Number.isFinite(demand) || demand < 0 || !Array.isArray(grounds) || !grounds.length) throw Error('反力入力不正');
  const ids = new Set();
  for (const e of edges) {
    if (!e.id || ids.has(e.id) || !e.a || !e.b || e.a === e.b || !['supported','blocked','unknown'].includes(e.support) || (e.capacity != null && (!Number.isFinite(e.capacity) || e.capacity < 0))) throw Error('反力辺不正');
    ids.add(e.id);
  }
  const paths = [], groundSet = new Set(grounds);
  function visit(node, seen, path) {
    if (paths.length > 1) return;
    if (groundSet.has(node)) { paths.push(path); return; }
    for (const edge of edges) {
      if (edge.support === 'blocked') continue;
      const other = edge.a === node ? edge.b : edge.b === node ? edge.a : null;
      if (!other || seen.has(other)) continue;
      visit(other,new Set([...seen,other]),[...path,edge]);
    }
  }
  visit(source,new Set([source]),[]);
  if (!paths.length) return {status:'no_path'};
  if (paths.length > 1) return {status:'ambiguous'};
  const path=paths[0], edgeIds=path.map(e=>e.id);
  if (path.some(e => e.support === 'unknown' || e.capacity == null)) return {status:'unknown', edges:edgeIds};
  const exceeded=path.filter(e => demand > e.capacity).map(e=>e.id);
  return {status:exceeded.length ? 'over_capacity' : 'ok', edges:edgeIds, exceeded};
}

// MVP: one complete path must carry the entire demand; parallel capacities
// are never combined. A second traversal retains potentially usable unknowns.
export function assessMvpLoadPath({edges,source,grounds,demand,bodyCapacities=[]}) {
  if(!Number.isFinite(demand)||demand<0||typeof source!=='string'||!Array.isArray(grounds)||!Array.isArray(edges)||!Array.isArray(bodyCapacities))throw Error('MVP支持経路の入力不正');
  if(!grounds.length)return {status:'unknown',reason:'ground_not_defined'};
  const ids=new Set();
  for(const e of edges){if(!e.id||ids.has(e.id)||!e.a||!e.b||e.a===e.b||!['supported','blocked','unknown'].includes(e.support)||(e.capacity!=null&&(!Number.isFinite(e.capacity)||e.capacity<0)))throw Error('MVP支持辺不正');ids.add(e.id);}
  for(const c of bodyCapacities)if(!c.node||!Number.isFinite(c.capacity)||c.capacity<0)throw Error('MVP部材定格不正');
  const limited=new Set(bodyCapacities.filter(c=>demand>c.capacity).map(c=>c.node));
  const find=allowUnknown=>{
    if(limited.has(source))return null;
    const todo=[source],previous=new Map([[source,null]]),targets=new Set(grounds);
    for(let i=0;i<todo.length;i++){
      const node=todo[i];
      if(targets.has(node)){const path=[];for(let cursor=node;previous.get(cursor);){const p=previous.get(cursor);path.push(p.id);cursor=p.node;}return path.reverse();}
      for(const e of edges){
        if(e.support==='blocked'||(e.support==='supported'&&e.capacity!=null&&e.capacity<demand))continue;
        if(!allowUnknown&&(e.support==='unknown'||e.capacity==null))continue;
        const next=e.a===node?e.b:e.b===node?e.a:null;
        if(next===null||limited.has(next)||previous.has(next))continue;
        previous.set(next,{node,id:e.id});todo.push(next);
      }
    }
    return null;
  };
  const valid=find(false);if(valid!==null)return {status:'ok',edges:valid};
  const possible=find(true);if(possible!==null)return {status:'unknown',reason:'path_capacity_or_direction_unavailable',edges:possible};
  return {status:'unavailable',reason:'no_path_with_sufficient_capacity'};
}

// 比は各端点座標における omega_b / omega_a。単一源・木のみ評価。
export function traceDrive({edges, sources}) {
  const nodes = new Set(), adjacency = new Map(), ids = new Set();
  for (const e of edges) {
    if (!e.id || ids.has(e.id) || !e.a || !e.b || e.a===e.b || !Number.isFinite(e.ratio) || e.ratio===0) throw Error('動力辺不正');
    ids.add(e.id);
    nodes.add(e.a); nodes.add(e.b);
    for (const [a,b,ratio] of [[e.a,e.b,e.ratio],[e.b,e.a,1/e.ratio]]) {
      if (!adjacency.has(a)) adjacency.set(a,[]); adjacency.get(a).push({node:b,ratio,id:e.id});
    }
  }
  for (const source of sources) { if (!source.node || !Number.isFinite(source.speed)) throw Error('動力源不正'); nodes.add(source.node); }
  const visited=new Set(), results=[];
  for (const start of nodes) {
    if (visited.has(start)) continue;
    const component=[], stack=[start]; visited.add(start); let edgeCount=0;
    while (stack.length) { const node=stack.pop(); component.push(node); for (const e of adjacency.get(node) ?? []) { edgeCount++; if (!visited.has(e.node)) { visited.add(e.node); stack.push(e.node); } } }
    const componentSources=sources.filter(s=>component.includes(s.node));
    if (componentSources.length !== 1 || edgeCount/2 !== component.length-1) { results.push({nodes:component,status:componentSources.length===0?'no_source':componentSources.length>1?'multiple_sources':'cycle'}); continue; }
    const source=componentSources[0], speeds=Object.create(null), parents=Object.create(null), todo=[source.node];
    speeds[source.node]=source.speed; parents[source.node]=null;
    while (todo.length) { const node=todo.pop(); for (const e of adjacency.get(node) ?? []) if (!(e.node in speeds)) { speeds[e.node]=speeds[node]*e.ratio; parents[e.node]={node,edge:e.id}; todo.push(e.node); } }
    results.push({nodes:component,status:'ok',speeds,parents});
  }
  return results;
}
