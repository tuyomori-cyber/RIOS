import {createHash,randomUUID} from 'node:crypto';
import {mkdir,readFile,writeFile} from 'node:fs/promises';
import {join} from 'node:path';
import {createServer} from 'node:http';
import {prepareEquipment} from './equipment-model.mjs';
import {createEquipmentLiveTrial} from './equipment-live-trial.mjs';
import {auditSupportContacts} from './support-contact-audit.mjs';

// A revision captures all input catalogs, not just a mutable fixture identifier.
// Sessions remain in memory; stored results are immutable observations, not a
// checkpoint from which an interrupted simulation can be resumed.
export async function createEquipmentApi({storageDir,catalog,materialCatalog,toolMaterialCatalog,examples={}}) {
  if(typeof storageDir!=='string'||!storageDir)throw Error('保存先が必要です');
  const root=join(storageDir,'rios-records-v1');await mkdir(root,{recursive:true});
  const sessions=new Map();
  const pathFor=(type,id)=>{if(!/^[a-f0-9]{64}$/.test(id))throw Error('ID不正');return join(root,`${type}-${id}.json`);};
  const digest=data=>createHash('sha256').update(JSON.stringify(data)).digest('hex');
  async function store(type,data){const id=digest(data),path=pathFor(type,id),content=JSON.stringify(data);try{await writeFile(path,content,{flag:'wx'});}catch(e){if(e.code!=='EEXIST')throw e;if(await readFile(path,'utf8')!==content)throw Error('保存済みデータの整合性不正');}return id;}
  async function load(type,id){const data=JSON.parse(await readFile(pathFor(type,id),'utf8'));if(digest(data)!==id)throw Error('保存済みデータの整合性不正');return data;}
  async function createRevision(fixture){
    const data=structuredClone({version:1,fixture,catalog,materialCatalog,toolMaterialCatalog});
    prepareEquipment(data.catalog,data.fixture,new Set(data.materialCatalog.materials.map(m=>m.id)));
    return {revisionId:await store('revision',data)};
  }
  async function createTrial(revisionId,options={}){
    if(!options||typeof options!=='object'||Array.isArray(options)||Object.keys(options).some(k=>!['feedMmRev','targetDepthMm','tickSeconds','supportPolicy'].includes(k)))throw Error('試運転条件不正');
    const revision=await load('revision',revisionId),model=prepareEquipment(revision.catalog,revision.fixture,new Set(revision.materialCatalog.materials.map(m=>m.id)));
    const trial=createEquipmentLiveTrial({model,fixture:revision.fixture,materialCatalog:revision.materialCatalog,toolMaterialCatalog:revision.toolMaterialCatalog,...options});
    const trialId=randomUUID();sessions.set(trialId,{trial,revisionId,options:structuredClone(options)});return {trialId,revisionId,snapshot:trial.snapshot()};
  }
  const session=id=>{const item=sessions.get(id);if(!item)throw Error('試運転がありません');return item;};
  function getTrial(id){const s=session(id);return {trialId:id,revisionId:s.revisionId,snapshot:s.trial.snapshot()};}
  function action(id,name){const s=session(id);if(!['start','pause','stop','tick','step','reset','resetFault'].includes(name))throw Error('操作不正');s.trial[name]();return getTrial(id);}
  async function saveResult(id){const s=session(id),data={version:1,revisionId:s.revisionId,options:s.options,snapshot:s.trial.snapshot()};return {resultId:await store('result',data),...data};}
  async function supportContacts(revisionId,{kind,side,demand}){const revision=await load('revision',revisionId),model=prepareEquipment(revision.catalog,revision.fixture,new Set(revision.materialCatalog.materials.map(m=>m.id)));return auditSupportContacts({model,fixture:revision.fixture,kind,side,demand});}
  return {createRevision,getRevision:id=>load('revision',id),createTrial,getTrial,action,saveResult,getResult:id=>load('result',id),supportContacts,getExample:id=>{if(!Object.hasOwn(examples,id))throw Error('設備例がありません');return structuredClone(examples[id]);}};
}

// Bind explicitly to IPv4 loopback and reject cross-origin browser requests.
export function createEquipmentHttpServer(api){
  return createServer(async(req,res)=>{
    const send=(status,value)=>{res.writeHead(status,{'content-type':'application/json; charset=utf-8','cache-control':'no-store','x-content-type-options':'nosniff'});res.end(JSON.stringify(value));};
    try{
      const address=req.socket.localAddress,port=req.socket.localPort;
      if(address!=='127.0.0.1'||!['127.0.0.1','localhost'].includes((req.headers.host??'').split(':')[0]))return send(403,{error:'loopback_required'});
      const origin=req.headers.origin;if(origin&&!['http://127.0.0.1:'+port,'http://localhost:'+port].includes(origin))return send(403,{error:'origin_rejected'});
      const url=new URL(req.url,'http://127.0.0.1'),parts=url.pathname.split('/').filter(Boolean);
      if(req.method==='GET'&&(url.pathname==='/'||url.pathname==='/api-ui.mjs'||url.pathname==='/prototype/'||/^\/prototype\/[a-z0-9-]+\.(?:mjs|css)$/.test(url.pathname)||/^\/design-data\/(?:[a-z0-9_-]+\.(?:mjs|json)|fixtures\/equipment_[ab]_draft\.json)$/.test(url.pathname))){
        const path=url.pathname==='/'?'prototype/api.html':url.pathname==='/api-ui.mjs'?'prototype/api-ui.mjs':url.pathname==='/prototype/'?'prototype/index.html':url.pathname.slice(1);
        const file=new URL('../'+path,import.meta.url),type=path.endsWith('.html')?'text/html':path.endsWith('.css')?'text/css':path.endsWith('.json')?'application/json':'text/javascript';
        const content=await readFile(file);
        res.writeHead(200,{'content-type':type+'; charset=utf-8','cache-control':'no-store','x-content-type-options':'nosniff','content-security-policy':"default-src 'self'; style-src 'self' 'unsafe-inline'; connect-src 'self'; base-uri 'none'; frame-ancestors 'none'"});return res.end(content);
      }
      let body={};if(req.method==='POST'){
        if(!/^application\/json(?:\s*;|$)/i.test(req.headers['content-type']??''))return send(415,{error:'json_required'});
        let text='';for await(const chunk of req){text+=chunk;if(Buffer.byteLength(text)>1024*1024)return send(413,{error:'request_too_large'});}body=JSON.parse(text||'{}');
      }
      if(parts[0]!=='api')return send(404,{error:'not_found'});
      if(req.method==='GET'&&parts.length===3&&parts[1]==='examples')return send(200,api.getExample(parts[2]));
      if(req.method==='POST'&&parts.length===2&&parts[1]==='revisions')return send(201,await api.createRevision(body.fixture));
      if(req.method==='GET'&&parts.length===3&&parts[1]==='revisions')return send(200,await api.getRevision(parts[2]));
      if(req.method==='GET'&&parts.length===4&&parts[1]==='revisions'&&parts[3]==='support-contacts')return send(200,await api.supportContacts(parts[2],{kind:url.searchParams.get('kind'),side:url.searchParams.get('side'),demand:Number(url.searchParams.get('demand'))}));
      if(req.method==='POST'&&parts.length===2&&parts[1]==='trials')return send(201,await api.createTrial(body.revisionId,body.options));
      if(req.method==='GET'&&parts.length===3&&parts[1]==='trials')return send(200,api.getTrial(parts[2]));
      if(req.method==='POST'&&parts.length===4&&parts[1]==='trials'&&parts[3]==='actions')return send(200,api.action(parts[2],body.action));
      if(req.method==='POST'&&parts.length===4&&parts[1]==='trials'&&parts[3]==='results')return send(201,await api.saveResult(parts[2]));
      if(req.method==='GET'&&parts.length===3&&parts[1]==='results')return send(200,await api.getResult(parts[2]));
      return send(404,{error:'not_found'});
    }catch(e){return send(e.code==='ENOENT'?404:400,{error:e.message});}
  });
}
