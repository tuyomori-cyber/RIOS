import {bodyKey} from './identifiers.mjs';

// 接続はprepareEquipmentが既に検証したものを受け取る。
export function rigidGroups(model) {
  const parent = new Map();
  for (const c of model.components.values()) for (const b of model.defs.get(c.definition_id).bodies) {
    const k = bodyKey(c.id,b.id); parent.set(k,k);
  }
  const find = id => {
    if (!parent.has(id)) throw Error(`剛体参照不正: ${id}`);
    if (parent.get(id) !== id) parent.set(id,find(parent.get(id)));
    return parent.get(id);
  };
  for (const [a,b] of model.connection.fixedPairs) {
    const x=find(bodyKey(a.componentId,a.bodyId)), y=find(bodyKey(b.componentId,b.bodyId));
    if (x !== y) parent.set(x,y);
  }
  return {find,groups:new Set([...parent.keys()].map(find))};
}
