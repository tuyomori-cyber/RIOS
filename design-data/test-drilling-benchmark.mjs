import assert from 'node:assert/strict';
import {createDrillingBenchmark} from './drilling-benchmark.mjs';

const base={diameterMm:10,feedMmRev:0.1,targetDepthMm:20,torqueCoefficient:0.4,forceCoefficient:500,driveDiameterMm:50,drivenDiameterMm:100,stallTorqueNm:10,noLoadRpm:1500,maxFeedForceN:2000,maxFeedSpeedMmS:10,motorEfficiency:0.9,actuatorEfficiency:0.8,powerCapacityW:100000};
const near=(a,b)=>assert.ok(Math.abs(a-b)<1e-7,`${a} != ${b}`);
function run(change={}) { const s=createDrillingBenchmark({...base,...change}); s.start(); let r; do {r=s.tick(0.1)} while(r.state==='RUNNING'); return {s,r}; }
let {s,r}=run(); assert.equal(r.state,'COMPLETED'); near(r.toolRpm,600); near(r.timeS,20); near(r.depthMm,20);
({s,r}=run({diameterMm:30})); assert.equal(r.state,'STALLED'); assert.equal(r.reason,'TORQUE_INSUFFICIENT'); near(r.depthMm,0); near(r.toolRpm,0);
({r}=run({diameterMm:30,drivenDiameterMm:200})); assert.equal(r.state,'COMPLETED'); near(r.toolRpm,37.5); near(r.timeS,320);
({r}=run({diameterMm:30,stallTorqueNm:30})); assert.equal(r.state,'COMPLETED'); near(r.toolRpm,300); near(r.timeS,40);
({s,r}=run({powerCapacityW:1})); assert.equal(r.state,'FAULT'); assert.equal(r.reason,'POWER_CAPACITY_EXCEEDED'); assert.equal(r.energyJ,0); s.start(); assert.equal(s.tick(0.1).state,'FAULT');
({r}=run({maxFeedForceN:100})); assert.equal(r.reason,'FEED_FORCE_INSUFFICIENT');
s=createDrillingBenchmark(base); s.start(); s.tick(1); s.pause(); near(s.snapshot().depthMm,1); s.start(); s.tick(1); near(s.snapshot().depthMm,2); s.reset(); near(s.snapshot().depthMm,0);
assert.throws(()=>createDrillingBenchmark({...base,motorEfficiency:2}),/効率不正/);
console.log('PASS 試運転数値契約: 4シナリオ、電源・送り不足、一時停止・復帰・リセット');
