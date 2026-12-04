// 固定電圧のDC電源と一電源あたり複数負荷の試作。電線抵抗・過渡現象は扱わない。
const key=(a,b)=>JSON.stringify([a,b]);
const finitePositive=x=>Number.isFinite(x)&&x>0;

// sources: [{id, voltage_v, max_current_a}], devices: [{component_id, feature_id, voltage_v}],
// links: [{source_id, component_id, feature_id}], demands: [{component_id, feature_id, power_w}]
export function analyzeElectrical({sources,devices,links,demands}) {
  if (![sources,devices,links,demands].every(Array.isArray)) throw Error('電気入力不正');
  const sourceMap=new Map(),deviceMap=new Map(),assigned=new Map(),power=new Map();
  for(const s of sources) {
    if(typeof s.id!=='string'||!s.id||sourceMap.has(s.id)||!finitePositive(s.voltage_v)||!finitePositive(s.max_current_a)) throw Error('電源定義不正');
    sourceMap.set(s.id,s);
  }
  for(const d of devices) {
    const id=key(d.component_id,d.feature_id);
    if(!d.component_id||!d.feature_id||deviceMap.has(id)||!finitePositive(d.voltage_v)) throw Error('電気負荷定義不正');
    deviceMap.set(id,d);
  }
  for(const l of links) {
    const id=key(l.component_id,l.feature_id);
    if(!sourceMap.has(l.source_id)||!deviceMap.has(id)||assigned.has(id)) throw Error('電気接続不正または複数電源');
    assigned.set(id,l.source_id);
  }
  for(const d of demands) {
    const id=key(d.component_id,d.feature_id);
    if(!deviceMap.has(id)||power.has(id)||!Number.isFinite(d.power_w)||d.power_w<0) throw Error('要求電力不正');
    power.set(id,d.power_w);
  }
  const issues=[], consumers=[];
  for(const [id,d] of deviceMap) {
    const sourceId=assigned.get(id), source=sourceMap.get(sourceId);
    let status='ok';
    if(!source) status='unconnected';
    else if(Math.abs(source.voltage_v-d.voltage_v)>1e-8) status='voltage_mismatch';
    else if(!power.has(id)) status='demand_unknown';
    if(status!=='ok') issues.push({reason:status,componentId:d.component_id,featureId:d.feature_id});
    consumers.push({componentId:d.component_id,featureId:d.feature_id,sourceId:sourceId??null,status,powerW:power.get(id)??null,currentA:status==='ok'?power.get(id)/source.voltage_v:null});
  }
  const networks=[];
  for(const s of sources) {
    const members=consumers.filter(c=>c.sourceId===s.id);
    const complete=members.every(c=>c.status==='ok');
    const total=members.reduce((sum,c)=>sum+(c.currentA??0),0);
    const status=!complete?'unknown':total>s.max_current_a+1e-10?'overload':'ok';
    networks.push({sourceId:s.id,voltageV:s.voltage_v,maxCurrentA:s.max_current_a,maxPowerW:s.voltage_v*s.max_current_a,currentA:complete?total:null,status,consumers:members});
  }
  return {status:issues.length?'unknown':networks.some(n=>n.status==='overload')?'overload':'ok',issues,networks,consumers};
}

// 容量超過は電源単位でラッチ。負荷を減らしても明示的にresetするまで再給電しない。
export function createElectricalController() {
  const tripped=new Set();
  return {
    evaluate(input) {
      const result=analyzeElectrical(input);
      for(const n of result.networks) if(n.status==='overload') tripped.add(n.sourceId);
      return {...result,networks:result.networks.map(n=>({...n,tripped:tripped.has(n.sourceId),powered:n.status==='ok'&&!tripped.has(n.sourceId)}))};
    },
    reset(sourceId) { if(typeof sourceId!=='string'||!sourceId) throw Error('電源ID不正'); tripped.delete(sourceId); }
  };
}
