// 数値契約の試作。設備・接続・電気系統・干渉を検証するものではない。
export function createDrillingBenchmark(p) {
  const keys=['diameterMm','feedMmRev','targetDepthMm','torqueCoefficient','forceCoefficient','driveDiameterMm','drivenDiameterMm','stallTorqueNm','noLoadRpm','maxFeedForceN','maxFeedSpeedMmS','motorEfficiency','actuatorEfficiency','powerCapacityW'];
  for (const k of keys) if (!Number.isFinite(p[k]) || p[k]<=0) throw Error(`数値条件不正: ${k}`);
  if (p.motorEfficiency>1 || p.actuatorEfficiency>1) throw Error('効率不正');
  const params={...p};
  let state='IDLE', depth=0, time=0, energy=0, reason=null;
  const snapshot=()=>({state,depthMm:depth,timeS:time,energyJ:energy,reason});
  function reset() { state='IDLE'; depth=0; time=0; energy=0; reason=null; return snapshot(); }
  function start() {
    if (!['IDLE','STALLED','FAULT'].includes(state)) throw Error('開始できない状態');
    state='RUNNING'; reason=null; return snapshot();
  }
  function pause() { if (state!=='RUNNING') throw Error('一時停止できない状態'); state='IDLE'; return snapshot(); }
  function inspect() {
    const torque=params.torqueCoefficient*params.diameterMm**2*params.feedMmRev;
    const force=params.forceCoefficient*params.diameterMm*params.feedMmRev;
    const ratio=params.driveDiameterMm/params.drivenDiameterMm;
    const motorTorque=torque*ratio;
    const motorRpm=params.noLoadRpm*Math.max(0,1-motorTorque/params.stallTorqueNm);
    const toolRpm=motorRpm*ratio, speed=toolRpm*params.feedMmRev/60;
    const motorPowerW=motorTorque*2*Math.PI*motorRpm/60/params.motorEfficiency, feedPowerW=force*speed/1000/params.actuatorEfficiency;
    return {torque,force,motorTorque,motorRpm,toolRpm,speed,motorPowerW,feedPowerW,requestedPower:motorPowerW+feedPowerW};
  }
  function tick(dt) {
    if (state!=='RUNNING' || !Number.isFinite(dt) || dt<=0) throw Error('tick不正');
    const {torque,force,motorTorque,motorRpm,toolRpm,speed,requestedPower}=inspect();
    // 供給超過は停止後のゼロ消費ではなく、停止前に要求される動作点で判定する。
    if (requestedPower>params.powerCapacityW) { state='FAULT'; reason='POWER_CAPACITY_EXCEEDED'; }
    else if (motorTorque>=params.stallTorqueNm) { state='STALLED'; reason='TORQUE_INSUFFICIENT'; }
    else if (force>params.maxFeedForceN) { state='STALLED'; reason='FEED_FORCE_INSUFFICIENT'; }
    else if (speed>params.maxFeedSpeedMmS) { state='STALLED'; reason='FEED_SPEED_INSUFFICIENT'; }
    else {
      const elapsed=Math.min(dt,(params.targetDepthMm-depth)/speed);
      depth=Math.min(params.targetDepthMm,depth+speed*elapsed); time+=elapsed; energy+=requestedPower*elapsed;
      if (depth>=params.targetDepthMm-1e-10) { depth=params.targetDepthMm; state='COMPLETED'; }
    }
    return {...snapshot(),requiredTorqueNm:torque,requiredForceN:force,motorRpm:state==='STALLED'||state==='FAULT'?0:motorRpm,toolRpm:state==='STALLED'||state==='FAULT'?0:toolRpm,requestedPowerW:requestedPower};
  }
  return {snapshot,start,pause,reset,tick,inspect};
}
