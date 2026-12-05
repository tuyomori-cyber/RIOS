import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {prepareEquipment} from './equipment-model.mjs';
import {diagnoseEquipment} from './equipment-diagnostics.mjs';
import {resolveCuttingContact} from './cutting-contact.mjs';
import {rigidGroups} from './rigid-groups.mjs';
import {bodyKey} from './identifiers.mjs';
import {analyzeParallelJoints} from './parallel-joints.mjs';
import {analyzeBeltDrive} from './drive-network.mjs';
import {classifyGeometryPair,collectWorldCollisionGeometry} from './collision.mjs';

const read=p=>JSON.parse(readFileSync(new URL(p,import.meta.url),'utf8'));
const catalog=read('./component_catalog.json');
catalog.definitions.push(...read('./equipment-example-catalog.json').definitions);
const materialIds=new Set(read('./material_catalog.json').materials.map(m=>m.id));
for (const name of ['equipment_a_draft','equipment_b_draft']) {
  const fixture=read(`./fixtures/${name}.json`), model=prepareEquipment(catalog,fixture,materialIds);
  const diagnostic=diagnoseEquipment(fixture.connections,model.components,model.defs,model.bodyPose);
  assert.equal(diagnostic.connection.status,'valid');
  assert.equal(diagnostic.status,'unknown');
  const contact=resolveCuttingContact({...model,tool:{componentId:'drill',featureId:'cutting'},workpiece:{componentId:'workpiece',featureId:'workpiece'},point:fixture.draft_notes.contact_point_mm});
  assert.deepEqual(contact.point,fixture.draft_notes.contact_point_mm);
  const {find}=rigidGroups(model), group=(c,b)=>find(bodyKey(c,b));
  assert.equal(group('frame','body'),group('holder','body'));
  assert.equal(group('carriage','body'),group('motor','housing'));
  assert.equal(group('carriage','body'),group('bearing','housing'));
  assert.notEqual(group('frame','body'),group('carriage','body'));
  assert.equal(group('chuck','body'),group(fixture.draft_notes.rotating_component,'body'));
  const slide=analyzeParallelJoints(model).find(g=>g.type==='prismatic');
  assert.equal(slide.status,'ok'); assert.equal(slide.members.length,2);
  const guide=model.components.get('guide'), actuator=model.components.get('actuator');
  for (const c of [guide,actuator]) {
    const j=model.defs.get(c.definition_id).joints.find(j=>j.type==='prismatic');
    const axis=model.bodyPose(c,j.parent_body_id).orientation.map(row=>row.reduce((s,x,i)=>s+x*j.axis[i],0));
    assert.deepEqual(axis,fixture.draft_notes.feed_direction_world);
    assert.ok(j.limits_mm[1]-(j.initial_displacement??0)>=20);
  }
  const drive=analyzeBeltDrive(model,[{componentId:'motor',featureId:'drive',speed:1200}]);
  assert.equal(drive.status,'kinematic_only'); assert.equal(drive.edges.length,1); assert.equal(drive.edges[0].ratio,0.5);
  const beltNetwork=drive.networks.find(n=>n.nodes.length===2);
  assert.equal(beltNetwork.status,'ok'); assert.equal(Math.abs(beltNetwork.speeds[drive.edges[0].a]),1200); assert.equal(Math.abs(beltNetwork.speeds[drive.edges[0].b]),600);
  const reasons={}; for(const issue of diagnostic.geometry.issues) reasons[issue.reason]=(reasons[issue.reason]??0)+1;
  const pairReasons={}; for(const pair of diagnostic.geometry.pairs) for(const reason of pair.reasons) pairReasons[reason]=(pairReasons[reason]??0)+1;
  const candidates=diagnostic.geometry.pairs.filter(p=>p.shapePairs.some(s=>s.result==='overlap'));
  assert.equal(candidates.length,0);
  console.log(`${name}: 接続 valid、接触点 ${contact.point}、並列送り ${slide.status}、ベルト ${drive.status}、静的診断 ${diagnostic.status}`);
  console.log(`  未検証: ${JSON.stringify(reasons)}; 剛体組の未検証理由: ${JSON.stringify(pairReasons)}; 仮形状の重複候補: ${candidates.length} 剛体組`);
  for(const p of candidates) console.log(`  候補: ${p.a.componentId}/${p.a.bodyId} / ${p.b.componentId}/${p.b.bodyId}`);
  // 構造材は分離した飾りではなく、各形状が1つの接触グラフとしてつながる。
  const geometry=collectWorldCollisionGeometry(model.components,model.defs,model.bodyPose).bodies;
  const frameShapes=geometry.find(b=>b.componentId==='frame' && b.bodyId==='body').shapes;
  const holderShapes=geometry.find(b=>b.componentId==='holder' && b.bodyId==='body').shapes;
  const mountingFace=frameShapes.find(s=>s.geometryId==='holder_a_standoff'),pad=holderShapes.find(s=>s.geometryId==='mount_pad');
  assert.equal(classifyGeometryPair(mountingFace,pad),'contact');
  assert.deepEqual(pad.half,[10,2.5,5]);assert.deepEqual(mountingFace.half,[10,7.5,5]);
  const design=fixture.draft_notes.holder_mount_design,capacity=fixture.connections.find(c=>c.id==='holder_mount').load_capacity;
  assert.equal(design.method,'ideal_bonded_face');assert.deepEqual(design.face_mm,[20,10]);
  assert.equal(capacity.axial_force_n,design.face_mm[0]*design.face_mm[1]*design.game_shear_limit_n_per_mm2);
  assert.equal(capacity.axial_torque_nm,design.game_axial_torque_limit_nm);
  for(const id of ['frame','carriage']) {
    const shapes=geometry.find(b=>b.componentId===id && b.bodyId==='body').shapes, seen=new Set([0]), todo=[0];
    while(todo.length) { const i=todo.pop(); for(let j=0;j<shapes.length;j++) if(!seen.has(j) && classifyGeometryPair(shapes[i],shapes[j])!=='separated') { seen.add(j); todo.push(j); } }
    assert.equal(seen.size,shapes.length,`${name}/${id}: 連結していない構造材`);
  }
  // 主要な構造取付点は、両側の定義体積の表面にある。
  const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0), minus=(a,b)=>a.map((x,i)=>x-b[i]);
  const onSurface=(shape,p)=>{
    const d=minus(p,shape.center), eps=1e-7;
    if(shape.type==='box') { const v=shape.axes.map(a=>Math.abs(dot(d,a))); return v.every((x,i)=>x<=shape.half[i]+eps) && v.some((x,i)=>Math.abs(x-shape.half[i])<=eps); }
    if(shape.type==='cylinder') { const z=dot(d,shape.axis), r=Math.hypot(...d.map((x,i)=>x-z*shape.axis[i])); return Math.abs(z)<=shape.halfLength+eps && r>=shape.inner-eps && r<=shape.outer+eps && (Math.abs(Math.abs(z)-shape.halfLength)<=eps || Math.abs(r-shape.outer)<=eps || (shape.inner>0 && Math.abs(r-shape.inner)<=eps)); }
    return false;
  };
  for(const id of ['guide_base','actuator_base','guide_slide','actuator_slide','motor_mount','bearing_mount','holder_mount']) {
    const conn=fixture.connections.find(c=>c.id===id);
    for(const end of [conn.a,conn.b]) {
      const c=model.components.get(end.component_id), port=model.defs.get(c.definition_id).ports.find(p=>p.id===end.port_id), pose=model.bodyPose(c,port.body_id);
      const point=pose.orientation.map((row,i)=>pose.position[i]+dot(row,port.position_mm));
      const body=geometry.find(b=>b.componentId===c.id && b.bodyId===port.body_id);
      assert.ok(body.shapes.some(s=>onSurface(s,point)),`${name}/${id}/${c.id}: 取付点が形状表面外`);
    }
  }
  const broken=structuredClone(fixture); broken.connections.find(c=>c.id==='holder_mount').b.port_id='missing';
  assert.throws(()=>prepareEquipment(catalog,broken,materialIds));
  const missingFrame=structuredClone(catalog); delete missingFrame.definitions.find(d=>d.id==='EX-ACT-01').ports.find(p=>p.id==='base_mount').orientation_on_body;
  const missingModel=prepareEquipment(missingFrame,fixture,materialIds);
  assert.equal(analyzeParallelJoints(missingModel).find(g=>g.type==='prismatic').status,'unknown');
  assert.equal(analyzeBeltDrive(missingModel,[{componentId:'motor',featureId:'drive',speed:1200}]).status,'unknown');
  const wrongFrame=structuredClone(catalog); wrongFrame.definitions.find(d=>d.id==='EX-ACT-01').ports.find(p=>p.id==='base_mount').orientation_on_body=[[1,0,0],[0,1,0],[0,0,1]];
  assert.throws(()=>prepareEquipment(wrongFrame,fixture,materialIds),/姿勢/);
  const rotate=[[0,-1,0],[1,0,0],[0,0,1]], mat=(m,v)=>m.map(row=>row.reduce((s,x,i)=>s+x*v[i],0));
  const mul=(a,b)=>a.map(row=>b[0].map((_,i)=>row.reduce((s,x,j)=>s+x*b[j][i],0)));
  const moved=structuredClone(fixture);
  for(const c of moved.components) { c.position_mm=mat(rotate,c.position_mm).map((x,i)=>x+[30,40,50][i]); c.orientation=mul(rotate,c.orientation); }
  const movedModel=prepareEquipment(catalog,moved,materialIds);
  const movedContact=resolveCuttingContact({...movedModel,tool:{componentId:'drill',featureId:'cutting'},workpiece:{componentId:'workpiece',featureId:'workpiece'}});
  assert.deepEqual(movedContact.point,mat(rotate,contact.point).map((x,i)=>x+[30,40,50][i]));
  const movedDiagnostic=diagnoseEquipment(moved.connections,movedModel.components,movedModel.defs,movedModel.bodyPose);
  assert.deepEqual(movedDiagnostic.geometry,diagnostic.geometry);
}
