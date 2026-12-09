import assert from 'node:assert/strict';
import {readFile} from 'node:fs/promises';
import {prepareEquipment} from '../design-data/equipment-model.mjs';
import {makeExampleSolidCatalog} from '../design-data/equipment-solid-profile.mjs';
import {createEquipmentLiveTrial} from '../design-data/equipment-live-trial.mjs';

// ブラウザを使えない環境でも、実データを通る画面操作を検査する。
class Element {
  constructor(){this.children=[];this.dataset={};this.style={setProperty(){}};this.listeners={};this.attributes={};this.classList={toggle(){}};this.value='0';this.textContent='';this.innerHTML='';}
  setAttribute(key,value){this.attributes[key]=value;}
  append(...children){this.children.push(...children);}
  replaceChildren(...children){this.children=children;}
  addEventListener(type,fn){this.listeners[type]=fn;}
  dispatch(type){this.listeners[type]?.({key:'Enter',preventDefault(){}});}
}
const ids=['error','feed','feed-value','feed-max','equipment-code','equipment-title','equipment-description','components','component-count','view-xy','view-xz','selection','status','diagnostic-text','diagnostic-detail','reset','trial-feed','trial-depth','trial-state','trial-start','trial-pause','trial-step','trial-stop','trial-fault-reset','trial-reset','trial-reason','trial-collision','trial-support','trial-support-detail','trial-support-interlock','trial-belt','trial-policy','trial-mvp','assembly-selection','assembly-message','edit-x','edit-y','edit-z','edit-position','edit-connections','edit-reset','metric-depth','metric-time','metric-rpm','metric-feed','metric-torque','metric-force','metric-power'];
const nodes=new Map(ids.map(id=>[`#${id}`,new Element()]));
nodes.get('#trial-policy').value='legacy';nodes.get('#trial-feed').value='0.1';nodes.get('#trial-depth').value='20';
const buttons=['a','b'].map(id=>{const e=new Element();e.dataset.equipment=id;return e;});
globalThis.document={querySelector:selector=>nodes.get(selector),querySelectorAll:selector=>selector==='.equipment'?buttons:selector==='.component'?nodes.get('#components').children:[],createElement:()=>new Element(),createElementNS:()=>new Element()};
globalThis.fetch=async path=>({ok:true,json:async()=>JSON.parse(await readFile(new URL(path,new URL('./index.html',import.meta.url)),'utf8'))});
await import('./viewer.mjs');
assert.equal(nodes.get('#equipment-title').textContent,'工具回転・工具送り');
assert.equal(nodes.get('#status').textContent,'重複なし');
assert.equal(nodes.get('#component-count').textContent,'14 部品');
assert.ok(nodes.get('#view-xy').children.length>1);
assert.ok(nodes.get('#view-xz').children.length>1);
nodes.get('#feed').value='10';nodes.get('#feed').dispatch('input');
assert.equal(nodes.get('#status').textContent,'重複あり');
assert.match(nodes.get('#diagnostic-detail').textContent,/ドリル刃.*加工対象|加工対象.*ドリル刃/);
nodes.get('#components').children.find(e=>e.dataset.id==='motor').dispatch('click');
assert.equal(nodes.get('#selection').children[0].textContent,'モーター');
buttons[1].dispatch('click');
assert.equal(nodes.get('#equipment-title').textContent,'加工対象回転・加工対象送り');
assert.equal(nodes.get('#status').textContent,'重複なし');
nodes.get('#feed').value='20';nodes.get('#feed').dispatch('input');
assert.equal(nodes.get('#status').textContent,'重複あり');
nodes.get('#reset').dispatch('click');
assert.equal(nodes.get('#feed').value,0);
assert.equal(nodes.get('#status').textContent,'重複なし');
nodes.get('#trial-step').dispatch('click');assert.equal(nodes.get('#trial-state').textContent,'一時停止');assert.match(nodes.get('#metric-depth').innerHTML,/0\.10/);assert.equal(nodes.get('#feed').disabled,true);
const read=async p=>JSON.parse(await readFile(new URL(`../design-data/${p}`,import.meta.url),'utf8'));
const base=await read('component_catalog.json');base.definitions.push(...(await read('equipment-example-catalog.json')).definitions);
const catalog=makeExampleSolidCatalog(base,await read('equipment-solid-profile.json')),fixture=await read('fixtures/equipment_b_draft.json'),materialCatalog=await read('material_catalog.json'),toolMaterialCatalog=await read('tool-materials.json');
const model=prepareEquipment(catalog,fixture,new Set(materialCatalog.materials.map(m=>m.id))),direct=createEquipmentLiveTrial({model,fixture,materialCatalog,toolMaterialCatalog});direct.step();
assert.equal(Number(nodes.get('#feed').value),direct.snapshot().positionMm);assert.ok(nodes.get('#trial-collision').textContent.includes(direct.snapshot().collision.status==='unknown'?'未確定':'重複なし'));
assert.match(nodes.get('#trial-support').textContent,/工具側・力: 未検証/);assert.match(nodes.get('#trial-support').textContent,/素材側・力: 複数経路/);
assert.match(nodes.get('#trial-support-interlock').textContent,/完備宣言はありません/);
assert.match(nodes.get('#trial-belt').textContent,/ベルト張力差/);
nodes.get('#trial-start').dispatch('click');assert.equal(nodes.get('#trial-state').textContent,'運転中');nodes.get('#trial-pause').dispatch('click');assert.equal(nodes.get('#trial-state').textContent,'一時停止');
nodes.get('#trial-stop').dispatch('click');assert.equal(nodes.get('#trial-state').textContent,'待機中');assert.match(nodes.get('#metric-depth').innerHTML,/0\.10/);
nodes.get('#trial-reset').dispatch('click');assert.equal(nodes.get('#feed').disabled,false);assert.match(nodes.get('#metric-depth').innerHTML,/0\.00/);
nodes.get('#components').children.find(e=>e.dataset.id==='holder').dispatch('click');
const row=()=>nodes.get('#edit-connections').children.find(e=>e.textContent.startsWith('tool_grip'));
assert.equal(row().children[0].textContent,'接続解除');row().children[0].dispatch('click');assert.equal(row().children[0].textContent,'再接続');
nodes.get('#trial-policy').value='mvp';nodes.get('#trial-step').dispatch('click');assert.equal(nodes.get('#trial-state').textContent,'故障');assert.match(nodes.get('#trial-mvp').textContent,/不成立/);
nodes.get('#trial-reset').dispatch('click');row().children[0].dispatch('click');assert.equal(row().children[0].textContent,'接続解除');
nodes.get('#edit-x').value='1';nodes.get('#edit-y').value='0';nodes.get('#edit-z').value='-60';nodes.get('#edit-position').dispatch('click');assert.match(nodes.get('#assembly-message').textContent,/変更できません/);
nodes.get('#trial-step').dispatch('click');assert.match(nodes.get('#trial-mvp').textContent,/成立/);nodes.get('#trial-reset').dispatch('click');
const mount=()=>nodes.get('#edit-connections').children.find(e=>e.textContent.startsWith('holder_mount'));
row().children[0].dispatch('click');mount().children[0].dispatch('click');
const original=fixture.components.find(c=>c.id==='holder').position_mm;
nodes.get('#edit-x').value=String(original[0]+10);nodes.get('#edit-y').value=String(original[1]);nodes.get('#edit-z').value=String(original[2]);nodes.get('#edit-position').dispatch('click');
assert.match(nodes.get('#assembly-message').textContent,/反映/);assert.equal(Number(nodes.get('#edit-x').value),original[0]+10);
mount().children[0].dispatch('click');assert.match(nodes.get('#assembly-message').textContent,/変更できません/);
nodes.get('#edit-x').value=String(original[0]);nodes.get('#edit-y').value=String(original[1]);nodes.get('#edit-z').value=String(original[2]);nodes.get('#edit-position').dispatch('click');mount().children[0].dispatch('click');row().children[0].dispatch('click');
nodes.get('#trial-step').dispatch('click');assert.match(nodes.get('#trial-mvp').textContent,/成立/);nodes.get('#trial-reset').dispatch('click');
console.log('PASS 設備切替・両投影・送り・診断・部品選択・試運転操作');
