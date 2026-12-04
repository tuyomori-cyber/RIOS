// 構成要素を文字列連結せず、組として符号化する。表示用のパスとは別物。
export const compositeId = (...parts) => JSON.stringify(parts);
export const portKey = (componentId,portId) => compositeId(componentId,portId);
export const bodyKey = (componentId,bodyId) => compositeId(componentId,bodyId);
export const unorderedPairKey = (a,b) => compositeId(...[a,b].sort());
