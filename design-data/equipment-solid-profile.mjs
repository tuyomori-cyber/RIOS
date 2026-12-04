// 明示指定された設備例に限り、既存形状の和集合をゲーム内の定義体積として採用する。
// 通常カタログの近似精度は変更しない。ベルト外包はここには含めない。
export function makeExampleSolidCatalog(catalog,profile) {
  const out=structuredClone(catalog), ids=new Set(profile.exact_definition_ids);
  if (ids.size!==profile.exact_definition_ids.length) throw Error('形状プロファイルID重複');
  for (const id of ids) {
    const def=out.definitions.find(d=>d.id===id);
    if (!def || !def.bodies.length) throw Error(`形状プロファイル定義不正: ${id}`);
    for (const body of def.bodies) {
      if (!def.geometry.some(g=>g.body_id===body.id && g.purpose.includes('collision'))) throw Error(`形状未定義: ${id}/${body.id}`);
      body.collision_quality='exact';
    }
  }
  return out;
}
