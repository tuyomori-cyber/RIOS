import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {prepareEquipment} from './equipment-model.mjs';
import {makeExampleSolidCatalog} from './equipment-solid-profile.mjs';
import {auditSupportContacts} from './support-contact-audit.mjs';
const read=p=>JSON.parse(readFileSync(new URL(p,import.meta.url),'utf8'));
const base=read('./component_catalog.json');base.definitions.push(...read('./equipment-example-catalog.json').definitions);
const exact=makeExampleSolidCatalog(base,read('./equipment-solid-profile.json')),ids=new Set(read('./material_catalog.json').materials.map(m=>m.id));
const includes=(entry,a,b)=>[entry.a.componentId,entry.b.componentId].includes(a)&&[entry.a.componentId,entry.b.componentId].includes(b);
for(const id of ['a','b']){
  const fixture=read(`./fixtures/equipment_${id}_draft.json`),side=id==='a'?'workpiece':'tool';
  const audit=(c=exact,f=fixture)=>auditSupportContacts({model:prepareEquipment(c,f,ids),fixture:f,kind:'force',side,demand:500});
  const result=audit();assert.equal(result.status,'unknown');assert.ok(result.contacts.some(x=>includes(x,'frame','holder')&&x.category==='modeled_connection'));
  assert.ok(result.contacts.some(x=>includes(x,'drill','workpiece')&&x.category==='cutting_contact'));
  if(id==='a')assert.ok(!result.contacts.some(x=>includes(x,'frame','workpiece')), '設備Aのフレームと加工対象は保持具外周より外側に離隔する');
  else assert.ok(result.contacts.some(x=>includes(x,'holder','drill')&&x.category==='modeled_connection'&&x.edgeIds.some(e=>e.includes('tool_grip'))));
  assert.ok(audit(base).uncertain.length>0);
  const broken=structuredClone(fixture);broken.connections=broken.connections.filter(c=>c.id!==(id==='a'?'workpiece_grip':'tool_grip'));assert.equal(audit(exact,broken).reason,'single_path_not_available');
  const rotate=[[0,0,1],[0,1,0],[-1,0,0]],mat=(m,v)=>m.map(row=>row.reduce((s,x,i)=>s+x*v[i],0)),mul=(a,b)=>a.map(row=>b[0].map((_,i)=>row.reduce((s,x,j)=>s+x*b[j][i],0)));
  const moved=structuredClone(fixture);for(const c of moved.components){c.position_mm=mat(rotate,c.position_mm).map((x,i)=>x+[30,40,50][i]);c.orientation=mul(rotate,c.orientation);}
  const transformed=audit(exact,moved);assert.deepEqual(transformed.contacts,result.contacts);assert.deepEqual(transformed.unconfirmedConnections,result.unconfirmedConnections);
  console.log(`PASS ${id.toUpperCase()}: 支持経路と接触候補、未確認接続、形状精度、把持解除、全体変換`);
}
