/* 实验台：几何检查、固件对照与灰度帧注入。 */
(function (root) {
  'use strict';
  function decode(text) {
    return new WebAssembly.Module(Uint8Array.from(atob(text), c => c.charCodeAt(0)));
  }

  // 每块板的帧和算法状态独立。输入为确定性纹理，匹配、丢失和搜索由 C 固件判断。
  function camera(module) {
    const c = new WebAssembly.Instance(module).exports;
    const frame = () => new Uint8Array(c.memory.buffer, c.pixels(), 160 * 120);
    let started = false, missing = false;
    return { frame, process(t, x, y, visible, reset, target, contrast) {
      // C 算法首次分配工作区时内存可能扩容。
      const pixels = frame();
      pixels.fill(38);
      if (reset) started = missing = false;
      if (visible) {
        const left = Math.round(x) - 24, top = Math.round(y) - 21;
        for (let j = 0; j < 42; j++) for (let i = 0; i < 48; i++) {
          const u = left + i, v = top + j;
          if (u >= 0 && v >= 0 && u < 160 && v < 120) {
            const pattern = ((i * 71 + j * 53 + i * j * 19 + target * 31) & 255);
            pixels[v * 160 + u] = 38 + Math.round(pattern * 0.8 * contrast);
          }
        }
        if (!started) { c.seed(Math.round(x), Math.round(y)); started = true; }
      }
      if (!started) return null;
      missing = !c.process(t, missing ? 24 : 0);
      return missing ? null : { x: c.px(), y: c.py() };
    } };
  }

  // 侧视图分离轴检查。坐标原点为俯仰轴，单位 mm，向前/向上为正。
  function interference(plate, deg) {
    const a = deg * Math.PI / 180, c = Math.cos(a), s = Math.sin(a);
    const x = c * plate.forward - s * plate.up, y = s * plate.forward + c * plate.up;
    for (const [name, u, v, w, h] of plate.blocks) {
      const dx = x - u, dy = y - v;
      if ([[1,0],[0,1],[c,s],[-s,c]].every(([p,q]) =>
        2 * Math.abs(dx*p + dy*q) <= w*Math.abs(p) + h*Math.abs(q) +
        plate.depth*Math.abs(c*p + s*q) + plate.height*Math.abs(c*q - s*p))) return name;
    }
    return '';
  }

  function pitchScan(plate) {
    return [-1, 1].map(sign => {
      for (let i = 0; i <= 60; i++) {
        const hit = interference(plate, sign * i);
        if (hit) return { angle: sign * i, hit };
      }
      return null;
    });
  }

  function snapshot(w) {
    return [w.e84 ? w.e84.id : 0, ...w.boards.map(b => b.lost ? -b.id : b.id)];
  }
  function record(w) {
    const rows = w.schedule, prev = rows[rows.length - 1], ids = snapshot(w);
    if (!prev || ids.some((v, i) => v !== prev.ids[i])) rows.push({ at: w.t, ids });
    while (rows.length > 1 && rows[1].at <= w.t - 30000) rows.shift();
  }

  async function compare(api, normal, noAim, n, blackout, progress) {
    const rows = [], csv = ['场景,种子,可用跟踪板,预测瞄准,首次锁定ms,人在场ms,相机覆盖ms,接力触发,接力完成,遮挡ms,解除至同编号复锁ms,84E任务占用ms,背景后时长ms'];
    for (const scene of ['orbit', 'occlude']) {
      for (const single of [true, false]) for (const predict of [false, true]) {
        let covered = 0, present = 0, completed = 0, attempts = 0, recovered = 0, locked = 0;
        for (let seed = 1; seed <= n; seed++) {
          const w = new api.World({ module: predict ? normal : noAim, seed, keepLog: false });
          if (single) w.setFault('espTx1', true);
          await w.loadScene(scene);
          while (w.metrics.bgAt === null && w.t < 120000) w.step();
          if (w.metrics.bgAt === null) throw Error('背景学习超时');
          const start = w.t, m = w.metrics;
          if (scene === 'occlude') w.blackout = blackout;
          w.advance(50000);
          covered += m.trackedMs; present += m.presentMs;
          if (m.lockAt !== null) locked++;
          const elapsed = w.recoveredAt == null ? null : w.recoveredAt - w.maskEnd;
          if (scene === 'orbit') { attempts += 2; completed += Math.min(2, m.handover); }
          else if (w.maskEnd && w.maskEnd <= w.t) {
            attempts++;
            if (elapsed !== null && elapsed <= 3000) recovered++;
          }
          csv.push([scene, seed, single ? 'A' : 'AB', +predict, m.lockMs, m.presentMs, m.trackedMs,
            m.hoStart, m.handover, w.blackout || 0, elapsed, w.busy84, w.t - start].join(','));
          if (progress) progress(rows.length*n + seed, 8*n);
          await new Promise(resolve => setTimeout(resolve, 0));
        }
        rows.push({scene, single, predict, locked, coverage: present ? covered / present : null,
          attempts, success: scene === 'orbit' ? completed : recovered});
      }
    }
    return { rows, csv: csv.join('\r\n') };
  }
  const lab = { decode, camera, interference, pitchScan, record, compare };
  if (typeof module !== 'undefined') module.exports = lab;
  else root.SimLab = lab;
})(this);
