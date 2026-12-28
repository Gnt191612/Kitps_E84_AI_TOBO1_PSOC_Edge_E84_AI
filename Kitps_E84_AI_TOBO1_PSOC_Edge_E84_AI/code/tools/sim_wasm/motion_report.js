'use strict';
const {runTrials, presetParams} = require('../sim_3d/world.js');
const {modes} = require('../sim_3d/ubec.js');
const firmware = new WebAssembly.Module(Buffer.from(require('../sim_3d/firmware_wasm.js').base64, 'base64'));
const cases = [['orbit',20,0.8], ['orbit',25,0.8], ['orbit',20,0.9], ['orbit',20,1], ['intrude',20,0.8], ['twoPeople',20,0.8]];
const rows = ['场景,线阻mΩ,启动A,策略,种子,A最低V,A峰值A,A低压ms,A限流ms,等待次数,最长等待ms,超时放行,首次锁定ms,在场ms,跟踪ms,在场人毫秒,跟踪人毫秒,失跟,发起接力,完成接力,最长空窗ms,退化项,保护动作'];

function regress(m, b) {
  const bad = [];
  if (b.lockAt !== null && (m.lockAt === null || m.lockMs > b.lockMs)) bad.push('锁定');
  if (m.trackedMs * b.presentMs < b.trackedMs * m.presentMs) bad.push('覆盖');
  if (m.personTrackedMs * b.personMs < b.personTrackedMs * m.personMs) bad.push('人时');
  if (m.lost > b.lost) bad.push('失跟');
  if (m.handover < b.handover || m.hoStart - m.handover > b.hoStart - b.handover) bad.push('接力');
  if (m.maxGap > b.maxGap) bad.push('空窗');
  return bad.join('/');
}

async function main() {
  const extended = process.argv.includes('--h7-extended');
  const stress = extended || process.argv.includes('--stress');
  const h7 = extended || process.argv.includes('--h7');
  const seed = extended ? 21 : stress ? 11 : 1;
  const scenarios = stress ? ['orbit','intrude','twoPeople'].map(scene => [scene,25,1]) : cases;
  for (const [scene,lineA,servoSurgeA] of scenarios) {
    let base;
    const profiles = modes.map((name,mode) => [mode,name,20]);
    profiles.push([3,'联合短坡',5]);
    for (const [motionMode, name, rampMs] of profiles) {
      if (h7 ? ![0,5].includes(motionMode) : motionMode === 5 || (stress && ![0,1,4].includes(motionMode))) continue;
      const params = {...presetParams('typical'),lineA,servoSurgeA,motionMode,rampMs};
      const {trials} = await runTrials({module:firmware, params, n:extended ? 20 : 10, seed, scene});
      if (!motionMode) base = trials;
      let worse = 0;
      trials.forEach((m,i) => {
        const a = m.rails[0], q = m.motion, bad = regress(m,base[i]);
        if (!m.personMs || m.seed !== i+seed || !Number.isFinite(a.min)) throw Error('场景或种子异常');
        if (bad) worse++;
        rows.push([scene,lineA,servoSurgeA,name,m.seed,a.min,a.peak,a.lowMs,a.limitMs,q.delayed,q.maxWait,q.forced,
          m.lockMs,m.presentMs,m.trackedMs,m.personMs,m.personTrackedMs,m.lost,m.hoStart,m.handover,m.maxGap,bad,
          m.busTrip || m.axisTrips || m.rails.some(g => g.trip)].join(','));
      });
      console.log(scene,lineA,servoSurgeA,name,'最低端压',Math.min(...trials.map(m=>m.rails[0].min)).toFixed(4),'退化轮数',worse);
    }
  }
  const file = extended ? 'h7_motion_extended.csv' :
    (h7 ? 'h7_' : '') + (stress ? 'motion_stress.csv' : 'motion_trials.csv');
  if (process.argv.includes('--csv')) require('fs').writeFileSync(require('path').join(__dirname,file), '\uFEFF'+rows.join('\n')+'\n');
}
main().catch(e => { console.error(e); process.exitCode = 1; });
