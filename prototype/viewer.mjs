import {prepareEquipment} from '../design-data/equipment-model.mjs';
import {makeExampleSolidCatalog} from '../design-data/equipment-solid-profile.mjs';
import {createFeedMotion} from '../design-data/equipment-motion.mjs';
import {diagnoseEquipment} from '../design-data/equipment-diagnostics.mjs';
import {collectWorldCollisionGeometry} from '../design-data/collision.mjs';
import {buildBeltCollisionEnvelope} from '../design-data/belt-geometry.mjs';
import {createEquipmentLiveTrial} from '../design-data/equipment-live-trial.mjs';

const $=selector=>document.querySelector(selector);
const svgNS='http://www.w3.org/2000/svg';
const colors={frame:'#8ea2aa',holder:'#8ea2aa',guide:'#8ea2aa',actuator:'#8ea2aa',carriage:'#4fa998',motor:'#d39b53',drive_pulley:'#d39b53',driven_pulley:'#d39b53',belt:'#d39b53',shaft:'#d39b53',bearing:'#7d9da3',chuck:'#d39b53',drill:'#4fa998',workpiece:'#778fa7'};
const labels={frame:'固定フレーム',carriage:'可動台',guide:'ガイド',actuator:'アクチュエーター',motor:'モーター',drive_pulley:'駆動プーリー',driven_pulley:'従動プーリー',shaft:'回転軸',bearing:'軸受',belt:'ベルト',chuck:'チャック',drill:'ドリル刃',holder:'固定保持具',workpiece:'加工対象'};
const json=async path=>{const response=await fetch(path);if(!response.ok)throw Error(`${path}: ${response.status}`);return response.json();};
const [base,extra,profile,materials,toolMaterials,a,b]=await Promise.all(['../design-data/component_catalog.json','../design-data/equipment-example-catalog.json','../design-data/equipment-solid-profile.json','../design-data/material_catalog.json','../design-data/tool-materials.json','../design-data/fixtures/equipment_a_draft.json','../design-data/fixtures/equipment_b_draft.json'].map(json)).catch(error=>{showError(error);throw error;});
base.definitions.push(...extra.definitions);
const catalog=makeExampleSolidCatalog(base,profile), materialIds=new Set(materials.materials.map(m=>m.id)), originals={a,b}, fixtures=structuredClone(originals);
let equipment='a', selected=null, model, motion, trial=null, timer=null;
const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0), add=(a,b)=>a.map((x,i)=>x+b[i]), scale=(a,n)=>a.map(x=>x*n);
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
function element(tag,attrs={}){const node=document.createElementNS(svgNS,tag);for(const [k,v] of Object.entries(attrs))node.setAttribute(k,v);return node;}
function showError(error){const el=$('#error');el.hidden=false;el.textContent=`表示できません: ${error.message}`;}
function hull(points){points.sort((a,b)=>a[0]-b[0]||a[1]-b[1]);const turn=(a,b,c)=>(b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0]);const half=items=>{const h=[];for(const p of items){while(h.length>=2&&turn(h.at(-2),h.at(-1),p)<=0)h.pop();h.push(p);}return h;};const lower=half(points),upper=half([...points].reverse());lower.pop();upper.pop();return lower.concat(upper);}
// 直方体の頂点と円柱外周を投影。円柱の穴は側面投影では表現しない。
function shapePoints(s,vertical){
  const project=p=>[p[0],-p[vertical]], vertices=[];
  if(s.type==='box') for(const x of [-1,1])for(const y of [-1,1])for(const z of [-1,1]) {
    const offset=add(scale(s.axes[0],x*s.half[0]),add(scale(s.axes[1],y*s.half[1]),scale(s.axes[2],z*s.half[2])));
    vertices.push(project(add(s.center,offset)));
  }
  if(s.type==='cylinder') {const axis=s.axis, ref=Math.abs(axis[0])<0.8?[1,0,0]:[0,1,0], u0=cross(axis,ref), u=scale(u0,1/Math.hypot(...u0)),v=cross(axis,u);for(const end of [-1,1])for(let i=0;i<32;i++){const t=i*Math.PI/16;vertices.push(project(add(s.center,add(scale(axis,end*s.halfLength),add(scale(u,s.outer*Math.cos(t)),scale(v,s.outer*Math.sin(t)))))));}}
  return vertices.length?hull(vertices):[];
}
function geometryAt(q){const pose=motion.poseAt(q), d=diagnoseEquipment(fixtures[equipment].connections,model.components,model.defs,pose), bodies=collectWorldCollisionGeometry(model.components,model.defs,pose).bodies;
  const belt=model.components.get('belt'), beltResult=buildBeltCollisionEnvelope(belt,model.defs.get(belt.definition_id),d.connection.status==='valid'?d.connection:null,model.defs);
  if(beltResult.body)bodies.push(beltResult.body);
  return {pose,d,bodies};
}
function bounds(vertical){const points=[];for(const q of motion.range){const {bodies}=geometryAt(q);for(const body of bodies)for(const shape of body.shapes)points.push(...shapePoints(shape,vertical));}if(!points.length)return [-200,-200,400,400];const xs=points.map(p=>p[0]),ys=points.map(p=>p[1]),minX=Math.floor((Math.min(...xs)-35)/50)*50,maxX=Math.ceil((Math.max(...xs)+35)/50)*50,minY=Math.floor((Math.min(...ys)-35)/50)*50,maxY=Math.ceil((Math.max(...ys)+35)/50)*50;return [minX,minY,maxX-minX,maxY-minY];}
let viewBounds;
function draw(svg,vertical,{bodies,pose,d}){
  svg.replaceChildren();const [x,y,w,h]=viewBounds[vertical];svg.setAttribute('viewBox',`${x} ${y} ${w} ${h}`);svg.setAttribute('preserveAspectRatio','xMidYMid meet');
  const grid=element('g',{'aria-hidden':'true'});for(let gx=Math.ceil(x/50)*50;gx<=x+w;gx+=50)grid.append(element('line',{x1:gx,y1:y,x2:gx,y2:y+h,stroke:gx===0?'#b9c9c8':'#e2ece9','stroke-width':gx===0?0.7:0.35}));for(let gy=Math.ceil(y/50)*50;gy<=y+h;gy+=50)grid.append(element('line',{x1:x,y1:gy,x2:x+w,y2:gy,stroke:gy===0?'#b9c9c8':'#e2ece9','stroke-width':gy===0?0.7:0.35}));svg.append(grid);
  for(const body of bodies)for(const shape of body.shapes){const points=shapePoints(shape,vertical);if(points.length<3)continue;const active=selected===body.componentId, muted=selected&& !active, isBelt=body.componentId==='belt';const p=element('polygon',{points:points.map(p=>p.join(',')).join(' '),fill:colors[body.componentId]??'#8c9aa0','fill-opacity':muted?0.08:active?0.55:isBelt?0.22:0.33,stroke:active?'#126f5e':colors[body.componentId]??'#8c9aa0','stroke-width':active?1.5:0.7,'stroke-opacity':muted?0.2:0.9,tabindex:'0',role:'button','aria-label':labels[body.componentId]??body.componentId});p.style.cursor='pointer';const select=()=>selectComponent(body.componentId);p.addEventListener('click',select);p.addEventListener('keydown',e=>{if(e.key==='Enter'||e.key===' '){e.preventDefault();select();}});svg.append(p);}
  // 接続点は両端が一致するため点で示す。ベルトは形状の外包を描く。
  const connGroup=element('g',{'aria-hidden':'true'});for(const conn of fixtures[equipment].connections){const end=conn.a,c=model.components.get(end.component_id),def=model.defs.get(c.definition_id),port=def.ports.find(p=>p.id===end.port_id);if(!port?.body_id)continue;const p=pose(c,port.body_id),world=add(p.position,p.orientation.map(row=>dot(row,port.position_mm)));connGroup.append(element('circle',{cx:world[0],cy:-world[vertical],r:1.5,fill:'#fff',stroke:'#627c82','stroke-width':0.55,'pointer-events':'none'}));}svg.append(connGroup);
  if(selected&&selected!=='belt'){const c=model.components.get(selected),def=model.defs.get(c.definition_id);if(def.root_body_id){const p=pose(c,def.root_body_id).position,label=element('text',{x:p[0]+5,y:-p[vertical]-7,fill:'#1a6658','font-size':9,'font-weight':'700','paint-order':'stroke',stroke:'#f7faf9','stroke-width':3,'stroke-linejoin':'round','pointer-events':'none'});label.textContent=labels[selected]??selected;svg.append(label);}}
}
function renderDetails(pose){const area=$('#selection');area.replaceChildren();if(!selected){area.innerHTML='<h3>部品を選択</h3><p>左の一覧または図の形状を選ぶと、部品の位置と接続が表示されます。</p>';return;}const c=model.components.get(selected),def=model.defs.get(c.definition_id),heading=document.createElement('h3');heading.textContent=labels[selected]??selected;area.append(heading);const list=document.createElement('dl');list.className='detail-grid';const links=fixtures[equipment].connections.filter(x=>x.a.component_id===selected||x.b.component_id===selected).map(x=>{const other=x.a.component_id===selected?x.b.component_id:x.a.component_id;return labels[other]??other;});const position=def.root_body_id?pose(c,def.root_body_id).position.map(n=>Number(n.toFixed(1))).join(' / ')+' mm':'接続先に追従';for(const [key,value] of [['部品ID',selected],['定義',def.name??def.id],['基準位置',position],['接続先',[...new Set(links)].join('、')||'なし']]){const dt=document.createElement('dt'),dd=document.createElement('dd');dt.textContent=key;dd.textContent=value;list.append(dt,dd);}area.append(list);}
function renderEditor(){
  const c=selected&&model.components.get(selected), editable=!!c&&!trial;
  $('#assembly-selection').textContent=c?`${labels[c.id]??c.id}（${c.id}）`: '図または部品一覧から部品を選択してください。';
  for(const [i,id] of ['edit-x','edit-y','edit-z'].entries()){const input=$('#'+id);input.disabled=!editable;input.value=c?c.position_mm[i]:'';}
  $('#edit-position').disabled=!editable;$('#edit-reset').disabled=!!trial;
  const area=$('#edit-connections');area.replaceChildren();
  if(!c)return;
  for(const conn of originals[equipment].connections.filter(x=>x.a.component_id===c.id||x.b.component_id===c.id)){
    const connected=fixtures[equipment].connections.some(x=>x.id===conn.id),other=conn.a.component_id===c.id?conn.b:conn.a;
    const row=document.createElement('p'),button=document.createElement('button');
    row.textContent=`${conn.id} → ${labels[other.component_id]??other.component_id} / ${other.port_id} `;
    button.textContent=connected?'接続解除':'再接続';button.disabled=!!trial;
    button.addEventListener('click',()=>editFixture(next=>{if(connected)next.connections=next.connections.filter(x=>x.id!==conn.id);else next.connections.push(structuredClone(conn));}));
    row.append(button);area.append(row);
  }
}
function editFixture(change){
  if(trial){$('#assembly-message').textContent='編集するには試運転をリセットしてください。';return;}
  const before=fixtures[equipment],next=structuredClone(before),previousSelection=selected;
  try{change(next);const candidate=prepareEquipment(catalog,next,materialIds);createFeedMotion(candidate,{componentId:'actuator',jointId:'slide'});fixtures[equipment]=next;setEquipment(equipment);selected=previousSelection;render();$('#assembly-message').textContent='編集を反映しました。この設備で試運転できます。';}
  catch(error){fixtures[equipment]=before;$('#assembly-message').textContent=`変更できません: ${error.message}`;}
}
function selectComponent(id){selected=selected===id?null:id;render();}
function render(){try{const q=Number($('#feed').value),data=geometryAt(q);$('#feed-value').innerHTML=`${Number(q.toFixed(2))} <small>mm</small>`;draw($('#view-xy'),1,data);draw($('#view-xz'),2,data);for(const button of document.querySelectorAll('.component')){button.classList.toggle('selected',button.dataset.id===selected);button.setAttribute('aria-pressed',String(button.dataset.id===selected));}const overlaps=data.d.geometry.pairs.filter(p=>p.status==='overlap'),status=$('#status');status.className='status '+(data.d.status==='overlap'?'overlap':data.d.status==='clear'?'':'unknown');status.textContent=data.d.status==='overlap'?'重複あり':data.d.status==='clear'?'重複なし':'未検証';$('#diagnostic-text').textContent=data.d.status==='clear'?'この位置では定義体積の内部重複はありません。':data.d.status==='overlap'?`この位置で ${overlaps.length} 組の重複を検出しました。`:'この位置の診断を完了できませんでした。';$('#diagnostic-detail').textContent=overlaps.map(p=>`${labels[p.a.componentId]??p.a.componentId} × ${labels[p.b.componentId]??p.b.componentId}`).join(' / ')||(data.d.connection.status==='invalid'?data.d.connection.reason:'');renderDetails(data.pose);renderEditor();}catch(error){showError(error);}}
function setEquipment(id){stopTimer();trial=null;equipment=id;selected=null;model=prepareEquipment(catalog,fixtures[id],materialIds);motion=createFeedMotion(model,{componentId:'actuator',jointId:'slide'});const feed=$('#feed');feed.min=motion.range[0];feed.max=motion.range[1];feed.step='any';feed.value=motion.range[0];$('#feed-max').textContent=`${motion.range[1]} mm`;$('#equipment-code').textContent=id.toUpperCase();$('#equipment-title').textContent=id==='a'?'工具回転・工具送り':'加工対象回転・加工対象送り';$('#equipment-description').textContent=id==='a'?'工具側の可動台が、モーターと軸を一緒に送ります。':'加工対象側の可動台が、モーターと軸を一緒に送ります。';for(const button of document.querySelectorAll('.equipment')){const active=button.dataset.equipment===id;button.classList.toggle('active',active);button.setAttribute('aria-pressed',String(active));}const list=$('#components');list.replaceChildren();for(const c of model.components.values()){const button=document.createElement('button');button.className='component';button.dataset.id=c.id;button.setAttribute('aria-pressed','false');const swatch=document.createElement('span');swatch.className='component-swatch';swatch.style.setProperty('--swatch',colors[c.id]??'#8c9aa0');const name=document.createElement('span');name.textContent=labels[c.id]??c.id;button.append(swatch,name);button.addEventListener('click',()=>selectComponent(c.id));list.append(button);}$('#component-count').textContent=`${model.components.size} 部品`;viewBounds={1:bounds(1),2:bounds(2)};refreshTrial();render();}
const stateLabels={IDLE:'待機中',RUNNING:'運転中',PAUSED:'一時停止',STALLED:'動作停止',FAULT:'故障',COMPLETED:'数値試行完了'};
const reasonLabels={TORQUE_INSUFFICIENT:'トルク不足',FEED_FORCE_INSUFFICIENT:'送り推力不足',FEED_SPEED_INSUFFICIENT:'送り速度上限超過',POWER_CAPACITY_EXCEEDED:'電源容量超過',POWER_LATCHED:'電源の故障解除が必要',SUPPORT_CAPACITY_EXCEEDED:'明示された支持経路の定格超過',SUPPORT_PATH_UNAVAILABLE:'明示された支持経路の断絶',COLLISION_DETECTED:'加工領域以外で形状の重複を検出',STROKE_LIMIT:'送りの可動範囲に到達',WORKPIECE_THICKNESS_LIMIT:'加工対象の厚さに到達',unconnected:'電源未接続',voltage_mismatch:'電圧不一致',demand_unknown:'要求電力未検証'};
const collisionReasons={swept_bounds_overlap:'区間の外包が重なる',approximate_geometry:'概略形状',cutting_geometry_approximate:'切削形状が概略',cutting_volume_unverified:'切削領域を特定できない',missing_geometry:'形状が未定義',unsupported_shape:'未対応形状',nonlinear_or_deforming_geometry:'形状・姿勢の変化',shape_topology_changed:'形状構成の変化'};
const supportLabels={unknown:'未検証',ambiguous:'複数経路',no_path:'経路なし',over_capacity:'経路上の定格超過',no_load:'荷重なし'};
function supportId(id){try{const [type,...parts]=JSON.parse(id);return `${({connection:'接続',joint:'ジョイント',belt:'ベルト'})[type]??type} ${parts.join(' / ')}`;}catch{return id;}}
function stopTimer(){if(timer!==null){clearInterval(timer.tick);clearInterval(timer.draw);timer=null;}}
function refreshTrial(){const s=trial?.snapshot(),state=s?.state??'IDLE',active=!!trial;$('#trial-state').textContent=stateLabels[state];$('#trial-state').className='status '+(state==='FAULT'||state==='STALLED'?'overlap':state==='RUNNING'?'':'unknown');
  for(const id of ['trial-feed','trial-depth','trial-policy','feed','reset'])$("#"+id).disabled=active;
  $('#trial-start').disabled=state==='RUNNING'||state==='FAULT'||state==='COMPLETED'||(state==='STALLED'&&['STROKE_LIMIT','WORKPIECE_THICKNESS_LIMIT'].includes(s?.reason));
  $('#trial-pause').disabled=state!=='RUNNING';$('#trial-step').disabled=!['IDLE','PAUSED'].includes(state);$('#trial-stop').disabled=!active||!['RUNNING','PAUSED','STALLED'].includes(state)||(state==='STALLED'&&['STROKE_LIMIT','WORKPIECE_THICKNESS_LIMIT'].includes(s?.reason));$('#trial-fault-reset').disabled=state!=='FAULT';$('#trial-reset').disabled=!active;
  const format=(id,value,digits,unit)=>{$(id).innerHTML=value===null||value===undefined?'—':`${value.toFixed(digits)} <small>${unit}</small>`;};
  format('#metric-depth',s?.depthMm??0,2,'mm');format('#metric-time',s?.timeS??0,1,'秒');format('#metric-rpm',s?.relativeRpm??0,0,'rpm');format('#metric-feed',s?.feedMmS??0,2,'mm/s');format('#metric-torque',s?.requiredTorqueNm,2,'N·m');format('#metric-force',s?.requiredForceN,0,'N');format('#metric-power',s?.requestedPowerW,1,'W');
  $('#trial-reason').textContent=s?.reason?`停止理由: ${reasonLabels[s.reason]??s.reason}`:state==='COMPLETED'?'目標深さに到達しました。設備全体の成立は未検証です。':state==='RUNNING'?'数値モデルを0.1秒刻みで計算しています。':state==='PAUSED'?'現在の深さを保持しています。':state==='IDLE'?'待機中。開始すると送り位置は初期接触位置から進みます。':'現在の深さを保持しています。';
  $('#trial-mvp').textContent=s?.supportPolicy==='mvp'?(s.mvpSupport?`MVP支持判定: ${{ok:'成立',unknown:'未判定',unavailable:'不成立'}[s.mvpSupport.status]??s.mvpSupport.status}`:'MVP支持判定: 開始待ち'):'';
  const collision=s?.collision,parts=collision?.collisions.map(pair=>[pair.a,pair.b].map(key=>{const [component,body,geometry]=JSON.parse(key);return `${labels[component]??component} / ${body} / ${geometry}`;}).join(' × ')).join('、'),unknownReasons=[...new Set(collision?.unknown.map(x=>collisionReasons[x.reason]??x.reason)??[])].join('、');$('#trial-collision').textContent=!collision?'運動区間の診断はまだありません。':collision.status==='overlap'?`直近の区間: 加工領域以外の重複 ${collision.collisions.length} 組を検出。${parts}`:collision.status==='unknown'?`直近の区間: 未確定 ${collision.unknown.length} 件（${unknownReasons}）。切削領域の候補 ${collision.cutting.length} 組。`:`直近の区間: 定義形状の重複なし。${s.collisionUnverified?' 過去の区間に未確定があります。':''}`;
  const support=s?.support;if(!support){$('#trial-support').textContent='試運転の最初のステップで要求荷重を診断します。';$('#trial-support-detail').textContent='';}else{const entries=[['工具側・力',support.loads.force.tool,'N'],['素材側・力',support.loads.force.workpiece,'N'],['工具側・トルク',support.loads.torque.tool,'N·m'],['素材側・トルク',support.loads.torque.workpiece,'N·m']];$('#trial-support').textContent=entries.map(([name,result])=>`${name}: ${supportLabels[result.status]??result.status}`).join('　/　');const candidates=entries.flatMap(([name,result,unit])=>[...(result.capacityExceededCandidates??[]),...(result.bodyCapacityExceededCandidates??[])].map(item=>`${name}: ${item.id?supportId(item.id):`${item.componentId} / ${item.bodyId}`}（定格 ${item.capacity} ${unit}）`));const exceeded=entries.flatMap(([name,result])=>(result.exceeded??[]).map(id=>`${name}: ${supportId(id)}`));$('#trial-support-detail').textContent=[exceeded.length?`定格超過: ${exceeded.join('、')}`:'',candidates.length?`定格超過の候補: ${candidates.join('、')}`:''].filter(Boolean).join(' / ');}
  const interlock=s?.supportInterlock;$('#trial-support-interlock').textContent=!interlock?'':interlock.asserted.length===0?'支持経路の完備宣言はありません。支持による停止判定は未検証です。':interlock.status==='over_capacity'?'完備を宣言した経路で定格超過を検出しました。':interlock.status==='no_path'?'完備を宣言した方向・側で支持経路がありません。':`完備を宣言した経路: ${interlock.asserted.length} 件。確定した断絶・定格超過はありません（未検証を含む場合があります）。`;
  const belt=s?.beltCapacity;$('#trial-belt').textContent=!belt?'':belt.status==='unknown'?'ベルト張力差: 未検証':`ベルト張力差（理想）: ${belt.requiredN.toFixed(1)} / ${belt.limitN.toFixed(1)} N（${belt.status==='over_limit'?'定格超過の候補':'定格内の候補'}）。張力・滑り・効率は未検証。`;
  if(s){$('#feed').value=s.positionMm;render();}else renderEditor();
}
function initTrial(){if(!trial){trial=createEquipmentLiveTrial({model,fixture:fixtures[equipment],materialCatalog:materials,toolMaterialCatalog:toolMaterials,feedMmRev:Number($('#trial-feed').value),targetDepthMm:Number($('#trial-depth').value),supportPolicy:$('#trial-policy').value});$('#feed').value=trial.snapshot().positionMm;}return trial;}
function action(fn){try{$('#error').hidden=true;fn();refreshTrial();}catch(error){stopTimer();showError(error);refreshTrial();}}
function runTimer(){stopTimer();timer={tick:setInterval(()=>{try{trial.tick();if(trial.snapshot().state!=='RUNNING'){stopTimer();refreshTrial();}}catch(error){stopTimer();showError(error);refreshTrial();}},100),draw:setInterval(()=>refreshTrial(),150)};}
$('#trial-start').addEventListener('click',()=>action(()=>{initTrial().start();if(trial.snapshot().state==='RUNNING')runTimer();}));
$('#trial-pause').addEventListener('click',()=>action(()=>{stopTimer();trial.pause();}));
$('#trial-stop').addEventListener('click',()=>action(()=>{stopTimer();trial.stop();}));
$('#trial-step').addEventListener('click',()=>action(()=>initTrial().step()));
$('#trial-fault-reset').addEventListener('click',()=>action(()=>trial.resetFault()));
$('#trial-reset').addEventListener('click',()=>action(()=>{stopTimer();trial.reset();trial=null;$('#feed').value=motion.range[0];render();}));
$('#edit-position').addEventListener('click',()=>editFixture(next=>{if(!selected)throw Error('部品を選択してください');const inputs=['edit-x','edit-y','edit-z'].map(id=>$('#'+id).value);if(inputs.some(x=>x.trim()===''||!Number.isFinite(Number(x))))throw Error('位置には数値を入力してください');next.components.find(c=>c.id===selected).position_mm=inputs.map(Number);}));
$('#edit-reset').addEventListener('click',()=>editFixture(next=>{Object.assign(next,structuredClone(originals[equipment]));}));
for(const button of document.querySelectorAll('.equipment'))button.addEventListener('click',()=>{try{setEquipment(button.dataset.equipment);}catch(error){showError(error);}});
$('#feed').addEventListener('input',render);$('#reset').addEventListener('click',()=>{$('#feed').value=motion.range[0];render();});
try{setEquipment('a');}catch(error){showError(error);}
