import {readFileSync} from 'node:fs';
import {prepareEquipment} from './equipment-model.mjs';
import {diagnoseEquipment} from './equipment-diagnostics.mjs';
import {makeExampleSolidCatalog} from './equipment-solid-profile.mjs';
const read=p=>JSON.parse(readFileSync(new URL(p,import.meta.url),'utf8'));
const base=read('./component_catalog.json'); base.definitions.push(...read('./equipment-example-catalog.json').definitions);
const catalog=makeExampleSolidCatalog(base,read('./equipment-solid-profile.json'));
const materials=new Set(read('./material_catalog.json').materials.map(m=>m.id));
for(const name of ['equipment_a_draft','equipment_b_draft']) {
  const fixture=read(`./fixtures/${name}.json`), model=prepareEquipment(catalog,fixture,materials);
  const d=diagnoseEquipment(fixture.connections,model.components,model.defs,model.bodyPose);
  const overlap=d.geometry.pairs.filter(p=>p.status==='overlap'), unknown=d.geometry.pairs.filter(p=>p.status==='unknown');
  console.log(`${name}: connection=${d.connection.status}, static=${d.status}, overlap=${overlap.length}, unknown=${unknown.length}, issues=${JSON.stringify(d.geometry.issues)}`);
  for(const p of overlap) console.log(`  重複: ${p.a.componentId}/${p.a.bodyId} / ${p.b.componentId}/${p.b.bodyId}`);
  for(const p of unknown) console.log(`  未確定: ${p.a.componentId}/${p.a.bodyId} / ${p.b.componentId}/${p.b.bodyId}: ${p.reasons.join(',')}`);
}
