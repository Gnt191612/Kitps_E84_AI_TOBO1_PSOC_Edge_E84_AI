#!/usr/bin/env node
// 舵机供电估算：真实 H7 固件决定每只舵机什么时候转，按模型算电流、压降和对跟踪的影响。
// 用法：node power_report.js        电流模型是按标称值估的，换成实测值后结论才可靠
'use strict';
const path = require('path');
const fw = require(path.join(__dirname, '..', 'sim_3d', 'firmware_wasm.js'));
const { budget, presetParams, runTrials, SCENES, POWER_PATHS } = require(path.join(__dirname, '..', 'sim_3d', 'world.js'));

async function checkGroups(module, scenes, n) {
  const { World } = require('../sim_3d/world.js');
  const { groups } = require('../sim_3d/ubec.js');
  const rows = [];
  for (const scene of scenes) {
    const peaks = [0, 0], mins = [5, 5], temps = [0, 0];
    let input = 0, limited = 0, low = 0;
    let peakTotal = 0;
    for (let seed = 1; seed <= n; seed++) {
      const w = new World({ module, params: presetParams('typical'), seed, keepLog: false, powerPath: 'dual' });
      await w.loadScene(scene);
      const duration = SCENES[scene].dur || 60000;
      for (let tick = 0; tick < (w.metrics.bgAt === null ? 120000 : w.metrics.bgAt + duration); tick++) {
        w.step();
        const currents = w.power.rails.map(g => g.a);
        const total = currents[0] + currents[1];
        if (!Number.isFinite(total) || Math.abs(total - w.power.a) > 1e-6) throw Error('七轴分组不守恒');
        peakTotal = Math.max(peakTotal, total);
        currents.forEach((v, i) => { peaks[i] = Math.max(peaks[i], v); });
      }
      if (w.metrics.bgAt === null) throw Error('背景学习超时');
      input = Math.max(input, w.power.peakInput);
      w.power.rails.forEach((g,i) => {
        mins[i] = Math.min(mins[i], g.min);
        temps[i] = Math.max(temps[i], g.maxTemp);
        limited += g.limitMs;
        low += g.lowMs;
      });
    }
    rows.push({ 场景: scene, A组峰值: peaks[0].toFixed(3), B组峰值: peaks[1].toFixed(3), 同时总峰值: peakTotal.toFixed(3),
      母线峰值A: input.toFixed(3), A最低V: mins[0].toFixed(3), B最低V: mins[1].toFixed(3),
      A最高温: temps[0].toFixed(1), B最高温: temps[1].toFixed(1), 两组累计限流ms: limited, 两组累计低压ms: low });
  }
  console.log('双 UBEC 动态模型（峰值电流单位 A，温度单位 ℃，非实测）');
  console.table(rows);
  for (const surge of [0.8, 1, 1.3]) {
    const loads = groups.map(g => g.length * surge);
    console.log('每轴启动 A', surge, '各组 A', loads.map(a => +a.toFixed(2)), '留30%余量后各组满足5A', loads.map(a => a * 1.3 <= 5),
      '19V输入预算 A', (5 * (loads[0] + loads[1]) * 1.3 / 0.85 / 19).toFixed(2));
  }
}

async function main() {
  const mod = await WebAssembly.compile(Buffer.from(fw.base64, 'base64'));
  const scenes = ['intrude', 'twoPeople', 'orbit'];
  const n = 10;

  console.log('[历史单路供电对照，双 UBEC 结果见末表]');
  const need = [];
  for (const scene of scenes) {
    const p = presetParams('typical');
    const probe = await runTrials({ module: mod, params: Object.assign({}, p, { powerLimitA: 50 }), scene, n, powerPath: 'bb' });
    const r = await runTrials({ module: mod, params: Object.assign({}, p, { powerLimitA: 50 }), scene, n, powerPath: 'drv' });
    r.overA1 = probe.ratedMs;   // 面包板额定就是 1 A
    need.push({ 场景: SCENES[scene].label, 平均A: +(r.sumA / r.powerMs).toFixed(2), 峰值A: +r.peakA.toFixed(2), 含余量输入W: +budget(p, r.peakA).reserveW.toFixed(1), '面包板超过1A的时间': (r.overA1 / r.powerMs * 100).toFixed(1) + '%' });
  }
  console.table(need);
  const p = presetParams('typical');
  console.table([60,100].flatMap(w => [20,50,150].map(r => {
    const start = budget(p,7*p.servoSurgeA,w,r,20);
    const full = budget({...p,boardA:3},10,w,r,20);
    return {输入W:w,公共毫欧:r,七轴端压V:start.endV.toFixed(3),启动达标:!start.over && start.endV>=4.8,
      双路13A含余量W:full.reserveW.toFixed(2),双路容量足够:!full.over,掉至5V应关断:budget(p,5.6,w,r,5).off};
  })));

  console.log('[不同供电方式下的后果（' + n + ' 次平均）]');
  for (const scene of scenes) {
    const rows = [];
    for (const pathName of ['drv', 'bb']) {
      for (const limit of [1, 1.5, 2, 3, 5, 8]) {
        const p = presetParams('typical');
        p.powerLimitA = limit;
        const r = await runTrials({ module: mod, params: p, scene, n, powerPath: pathName });
        rows.push({
          供电: POWER_PATHS[pathName].label,
          电源A: limit,
          最低电压V: +r.minV.toFixed(2),
          超电源能力: (r.overMs / r.powerMs * 100).toFixed(1) + '%',
          超路径额定: (r.ratedMs / r.powerMs * 100).toFixed(1) + '%',
          欠压停转: (r.stallMs / r.powerMs * 100).toFixed(1) + '%',
          跟踪覆盖: r.coverage === null ? '-' : (r.coverage * 100).toFixed(0) + '%',
          锁定中位ms: r.lockP50,
          跟丢: Math.round(r.lost / n),
          接力: (r.hoOk / n).toFixed(1),
        });
      }
    }
    console.log(SCENES[scene].label);
    console.table(rows);
  }
  await checkGroups(mod, scenes, n);
}
main().catch((e) => { console.error(e); process.exit(1); });
