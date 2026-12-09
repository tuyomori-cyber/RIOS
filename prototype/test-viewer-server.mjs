import assert from 'node:assert/strict';
import {EventEmitter} from 'node:events';
import {createEquipmentHttpServer} from '../design-data/equipment-api.mjs';

const server=createEquipmentHttpServer({});
async function get(path){
  const req=new EventEmitter();Object.assign(req,{method:'GET',url:path,headers:{host:'127.0.0.1:1234'},socket:{localAddress:'127.0.0.1',localPort:1234}});
  return new Promise((resolve,reject)=>{const res={writeHead(status,headers){this.status=status;this.headers=headers;},end(body){resolve({status:this.status,headers:this.headers,body:String(body)});}};try{server.emit('request',req,res);}catch(e){reject(e);}});
}
for(const [path,type] of [['/prototype/','text/html'],['/prototype/viewer.mjs','text/javascript'],['/prototype/style.css','text/css'],['/design-data/equipment-model.mjs','text/javascript'],['/design-data/fixtures/equipment_a_draft.json','application/json']]){
 const response=await get(path);assert.equal(response.status,200,path);assert.ok(response.headers['content-type'].startsWith(type),path);assert.ok(response.body.length>0,path);
}
assert.equal((await get('/design-data/equipment-api.mjs.bak')).status,404);
assert.equal((await get('/prototype/missing.mjs')).status,404);
console.log('PASS ビューアと依存ファイルのHTTP応答');
