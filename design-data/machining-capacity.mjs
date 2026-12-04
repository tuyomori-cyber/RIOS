// 固定送り、理想伝達、線形モーター上限の条件付き予測。試運転の実績ではない。
export function evaluateMachiningCapacity(p,checkPower=()=>({status:'unknown',reason:'power_unverified'})) {
  const positive=['targetRpm','feedMmRev','motorNoLoadRpm','motorStallTorqueNm','speedRatio','maxFeedForceN','maxFeedSpeedMmS','torqueCoefficient','forceCoefficient','toolMaterialFactor','motorEfficiency','actuatorEfficiency','minDiameterMm','maxDiameterMm','diameterStepMm'];
  for(const k of positive) if(!Number.isFinite(p[k])||p[k]<=0) throw Error(`能力入力不正: ${k}`);
  if(p.motorEfficiency>1||p.actuatorEfficiency>1||p.minDiameterMm>p.maxDiameterMm) throw Error('能力条件不正');
  const count=Math.floor((p.maxDiameterMm-p.minDiameterMm)/p.diameterStepMm+1e-9)+1;
  if(count>100000) throw Error('探索件数超過');
  const motorRpm=p.targetRpm/p.speedRatio;
  const availableMotorTorque=p.motorStallTorqueNm*Math.max(0,1-motorRpm/p.motorNoLoadRpm);
  const speed=p.targetRpm*p.feedMmRev/60;
  const cases=[];
  for(let i=0;i<count;i++) {
    const diameter=p.minDiameterMm+i*p.diameterStepMm;
    const torque=p.torqueCoefficient*p.toolMaterialFactor*diameter**2*p.feedMmRev;
    const force=p.forceCoefficient*p.toolMaterialFactor*diameter*p.feedMmRev;
    const motorTorque=torque*p.speedRatio;
    const motorPowerW=motorTorque*2*Math.PI*motorRpm/60/p.motorEfficiency;
    const feedPowerW=force*speed/1000/p.actuatorEfficiency;
    const reasons=[];
    if(motorRpm>=p.motorNoLoadRpm || motorTorque>availableMotorTorque+1e-10) reasons.push('motor_torque_or_speed');
    if(force>p.maxFeedForceN+1e-10) reasons.push('feed_force');
    if(speed>p.maxFeedSpeedMmS+1e-10) reasons.push('feed_speed');
    const supply=checkPower({motorPowerW,feedPowerW,diameterMm:diameter});
    if(!supply || !['ok','overload','unknown'].includes(supply.status)) throw Error('電源判定不正');
    if(supply.status==='overload') reasons.push('power_capacity');
    const status=reasons.length?'infeasible':supply.status==='unknown'?'unknown':'feasible';
    cases.push({diameterMm:diameter,status,reasons,requiredTorqueNm:torque,requiredForceN:force,motorPowerW,feedPowerW,powerStatus:supply.status});
  }
  // 未知の条件を飛ばして最大を確定しない。範囲全体を検査する。
  const feasible=cases.filter(c=>c.status==='feasible'), unknown=cases.filter(c=>c.status==='unknown');
  const best=feasible.at(-1)??null;
  const status=unknown.some(c=>!best||c.diameterMm>best.diameterMm)?'unknown':best?(best===cases.at(-1)?'range_exhausted':'conditional'):'infeasible';
  return {status,maxDiameterMm:status==='conditional'?best.diameterMm:null,feasibleThroughMm:best?.diameterMm??null,limitingCase:best?cases[cases.indexOf(best)+1]??null:cases[0],targetRpm:p.targetRpm,motorRpm,availableMotorTorqueNm:availableMotorTorque,cases};
}
