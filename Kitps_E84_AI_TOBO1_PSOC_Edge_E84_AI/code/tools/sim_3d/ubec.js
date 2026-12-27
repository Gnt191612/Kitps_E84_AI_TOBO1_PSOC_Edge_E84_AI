// 双稳压器的毫秒级平均模型。保护、线阻、热参数与响应均为仿真假设，不能作为选件或上电依据。
(function (root) {
  'use strict';
  const channels = ['SR', 'SAP', 'SAT', 'SBP', 'SBT', 'SEP', 'SET'];
  const groups = [[1, 2, 3, 4], [0, 5, 6]];
  const names = ['A', 'B'];
  const params = {};
  function param(key, label, unit, v, min, max, step, why) {
    params[key] = { label, unit, v, min, max, step, why: why || '仅用于模型灵敏度分析，待实测' };
  }
  param('sourceV', '适配器输出', 'V', 19, 0, 20, 0.5);
  param('sourceA', 'F0 总输入锁断', 'A', 4.74, 0.1, 4.74, 0.01, '默认取电源额定值，不代表熔断值');
  param('inputR', '19 V 公共往返', 'mΩ', 50, 0, 500, 5);
  param('axisR', '单轴往返', 'mΩ', 50, 0, 500, 5);
  param('stepR', '瞬态输出阻抗', 'mΩ', 40, 0, 200, 5);
  param('axisLimit', '单轴过流锁断', 'A', 1.6, 0.1, 3, 0.05);
  param('ambient', '环境温度', '℃', 25, 0, 60, 1);
  param('thermalR', '等效热阻', '℃/W', 15, 1, 60, 1);
  param('tempLimit', '过温锁断', '℃', 80, 40, 110, 1);
  const modes = ['原控制', '仅错峰', '仅加减速', '错峰＋加减速', '错峰＋短停保护', 'H7 固件错峰（试验）'];
  param('motionMode', 'A 组协同控制', '', 0, 0, modes.length - 1, 1);
  param('startGap', '最小启动间隔', 'ms', 20, 20, 60, 20);
  param('guardV', '启动预测下限', 'V', 4.85, 4.8, 4.95, 0.01);
  param('rampMs', '加至满速时间', 'ms', 20, 5, 80, 5);
  names.forEach(n => {
    param('limit' + n, n + ' 组输出限流', 'A', 5, 0.1, 5, 0.1);
    param('fuse' + n, 'F' + n + ' 输入锁断', 'A', 2, 0.1, 4.7, 0.1);
    param('eff' + n, n + ' 组转换效率', '%', 85, 60, 98, 1);
    param('line' + n, n + ' 组公共往返', 'mΩ', 20, 0, 500, 5);
    param('tau' + n, n + ' 组调节时间常数', 'ms', 4, 1, 30, 1);
  });
  function create(p) {
    return {
      inputV: p.sourceV, inputA: 0, peakInput: 0, trip: '', each: {}, volts: {}, axes: {},
      motion: { gap: 0, queue: 0, delayed: 0, maxWait: 0, forced: 0 },
      rails: groups.map((ids, i) => ({
        name: names[i], ids, v: 5, a: 0, peak: 0, min: 5, end: 5, temp: p.ambient, maxTemp: p.ambient,
        trip: '', status: '', input: 0, limited: false, lowMs: 0, limitMs: 0
      }))
    };
  }
  function reset(pw) {
    pw.trip = '';
    pw.axes = {};
    for (const g of pw.rails) g.trip = '';
  }
  // 只调度 A 组静止后的新启动。优先等待最久的轴，同龄优先有任务的云台。
  // 排队期间持续读取最新指令，不回放已经过期的目标位置。
  function schedule(w, g, limits) {
    const p = w.params, pw = w.power, m = pw.motion;
    const protect = p.motionMode === 4;
    const enabled = protect || p.motionMode === 1 || p.motionMode === 3;
    const resumes = protect ? [] : null;
    m.queue = 0;
    if (m.gap > 0) m.gap--;
    let first = null, rank = -1, load = 0;
    for (const i of g.ids) {
      const k = channels[i], s = w.servos[k];
      if (!s) continue;
      if (!enabled || g.disabled || g.trip || pw.trip || pw.axes[k] || w.servoCut(k) || w.flags['short' + k]) {
        s.wait = 0;
        continue;
      }
      const jam = w.flags['jam' + k];
      const moving = Math.abs(s.cmd - s.pos) > 0.01 || Math.abs(s.velocity || 0) > 1e-8;
      // 短停后仍可能处于启动电流窗口。只分开有压降风险的恢复动作，不打断连续运动。
      if (protect && !jam && moving && s.idle > 0 && s.idle < limits.IDLE_MS && s.surge) {
        resumes.push(s);
        load += p.servoHoldA;
        continue;
      }
      if (jam || !moving || s.idle < limits.IDLE_MS) {
        s.wait = 0;
        load += jam || (moving && s.surge) ? p.servoSurgeA : moving ? p.servoMoveA : p.servoHoldA;
        continue;
      }
      s.wait = (s.wait || 0) + 1;
      const score = 2 * s.wait + (w.boards[i <= 2 ? 0 : 1].id ? 1 : 0);
      if (score > rank) { rank = score; first = s; }
      m.queue++;
      load += p.servoHoldA;
    }
    if (!first && !resumes?.length) return;
    const extra = p.servoSurgeA - p.servoHoldA;
    function fits(next) {
      const drop = next * p.lineA + p.servoSurgeA * p.axisR + Math.max(0, next - g.a) * p.stepR;
      return g.v - drop / 1000 >= p.guardV && next * 1.3 <= p.limitA;
    }
    if (resumes) {
      resumes.sort((a,b) => (b.wait || 0) - (a.wait || 0));
      for (const s of resumes) {
        if (fits(load + extra)) {
          s.wait = 0;
          load += extra;
        } else {
          s.wait = (s.wait || 0) + 1;
          m.queue++;
        }
      }
    }
    const ready = fits(load + extra);
    // 预测余量是软约束，超时放行仍经过真实的仿真保护，不跳过限流或锁断。
    if (first && !m.gap && (ready || first.wait > 120)) {
      if (!ready) m.forced++;
      m.gap = p.startGap;
      m.queue--;
      first.wait = 0;
    }
    for (const i of g.ids) {
      const s = w.servos[channels[i]];
      if (s && s.wait) {
        if (s.wait === 1) m.delayed++;
        m.maxWait = Math.max(m.maxWait, s.wait);
      }
    }
  }

  // 每毫秒的角位移。按剩余制动距离限速，换向时先减速；不假定缓启动能减小电流。
  function ramp(s, d, speed, p, tilt) {
    const a = p.servoSpeed * 0.001 / p.rampMs;
    const stop = Math.sqrt(2 * a * Math.abs(d) + a * a / 4) - a / 2;
    const target = Math.sign(d) * Math.min(speed, stop);
    const prev = s.velocity || 0;
    const v = prev + Math.max(-a, Math.min(a, target - prev));
    s.velocity = Math.max(-speed, Math.min(speed, v));
    s.pos = Math.max(0, Math.min(tilt ? 180 : 270, s.pos + s.velocity));
    if (Math.abs(s.cmd - s.pos) <= 0.01 && Math.abs(s.velocity) <= a) {
      s.pos = s.cmd;
      s.velocity = 0;
    }
  }
  // 各轴以本毫秒的等效电导表示。支线串联、轴间并联，公共电阻仅计一次。
  function prepare(w, g, limits) {
    const p = w.params, pw = w.power, n = g.name, flags = w.flags;
    const r = p.axisR / 1000;
    g.disabled = flags.busOff || flags['off' + n] || p.sourceV < 6;
    if (!pw.trip && !g.disabled && flags['ov' + n]) g.trip = '输出过压';
    if (g.temp >= p.tempLimit) g.trip = '过温';
    if (n === 'A') schedule(w, g, limits);
    g.conductance = 0;
    for (const i of g.ids) {
      const k = channels[i], s = w.servos[k];
      pw.each[k] = 0;
      if (!pw.trip && !g.disabled && !g.trip && flags['short' + k] && !flags['wire' + k]) pw.axes[k] = '短路锁断';
      if (!s || w.servoCut(k) || pw.axes[k]) continue;
      const moving = (!s.wait && (Math.abs(s.cmd - s.pos) > 0.01 || s.velocity)) || flags['jam' + k];
      if (moving && s.idle >= limits.IDLE_MS) s.surge = limits.SURGE_MS;
      const demand = !moving ? p.servoHoldA :
        (s.surge || flags['jam' + k] || pw.volts[k] <= limits.MIN_V ? p.servoSurgeA : p.servoMoveA);
      const y = demand / (5 + r * demand);
      pw.each[k] = y;
      g.conductance += y;
    }
    g.load = g.conductance / (1 + g.conductance * p['line' + n] / 1000);
    g.eff = p['eff' + n] / 100;
    g.limit = p['limit' + n];
  }
  // 一阶电压反馈，限流时目标电压受负载电导约束。输入、输出保护先于本步机械位移结算。
  function regulate(w, g, bus) {
    const p = w.params, n = g.name;
    g.limited = g.load * 5 > g.limit;
    const target = Math.min(5, bus - 1, g.limited ? g.limit / g.load : 5);
    // 负载阶跃先引起瞬态压降，反馈按各路时间常数使电压回到设定点。
    const transient = (g.load * g.v - g.a) * p.stepR / 1000;
    g.next = Math.max(0, target + (g.v - transient - target) * Math.exp(-1 / p['tau' + n]));
    g.next = Math.min(g.next, bus - 1, g.limited ? target : 5);
    g.input = g.next * g.next * g.load / (bus * g.eff);
    if (g.input > p['fuse' + n]) g.trip = 'F' + n + ' 输入过流';
  }
  function step(w, limits) {
    const p = w.params, pw = w.power, m = w.metrics, rails = pw.rails;
    const source = w.flags.busOff ? 0 : p.sourceV;
    let bus = source;
    for (const g of rails) prepare(w, g, limits);
    // 两路共用适配器及输入线。求解输入功率与公共压降的固定点。
    for (let pass = 0; pass < 5; pass++) {
      let sum = 0;
      for (const g of rails) {
        g.input = 0;
        if (pw.trip || g.disabled || g.trip || bus < 6) continue;
        regulate(w, g, bus);
        if (!g.trip) sum += g.input;
      }
      const next = Math.max(0, source - sum * p.inputR / 1000);
      if (bus < 6 || Math.abs(next - bus) < 1e-6) break;
      bus = next;
    }
    pw.inputA = rails[0].input + rails[1].input;
    if (pw.inputA > p.sourceA) pw.trip = 'F0 总路过流';
    pw.inputV = pw.trip ? 0 : bus;
    pw.a = pw.inputA = 0;
    pw.v = 5;
    let over = !!pw.trip;
    for (const g of rails) {
      const n = g.name;
      const stop = pw.trip || g.trip || (w.flags.busOff ? '总路断开' :
        w.flags['off' + n] ? '支路断开' : bus < 6 ? '输入欠压' : '');
      if (stop) { g.input = g.next = 0; g.limited = false; }
      g.v = g.next;
      const lineV = g.v / (1 + g.conductance * p['line' + n] / 1000);
      g.end = lineV;
      g.a = 0;
      for (const i of g.ids) {
        const k = channels[i], s = w.servos[k];
        let a = pw.each[k] * lineV;
        if (a > p.axisLimit) pw.axes[k] = '过流锁断';
        if (pw.axes[k]) a = 0;
        const v = pw.axes[k] || w.flags['wire' + k] ? 0 : lineV - a * p.axisR / 1000;
        pw.volts[k] = v;
        pw.each[k] = a;
        g.a += a;
        if (!s || w.servoCut(k) || pw.axes[k] || !v) {
          if (s) { s.idle = limits.IDLE_MS; s.velocity = 0; s.wait = 0; }
          continue;
        }
        g.end = Math.min(g.end, v);
        const d = s.cmd - s.pos;
        if (s.wait || (Math.abs(d) <= 0.01 && !s.velocity && !w.flags['jam' + k])) { s.idle++; continue; }
        s.idle = 0;
        if (s.surge) s.surge--;
        const f = Math.max(0, Math.min(1, (v - limits.MIN_V) / (limits.FULL_V - limits.MIN_V)));
        if (w.flags['jam' + k]) s.velocity = 0;
        else if (n === 'A' && (p.motionMode & 2)) ramp(s, d, p.servoSpeed * 0.001 * f, p, k.endsWith('T'));
        else {
          s.velocity = 0;
          s.pos += Math.sign(d) * Math.min(Math.abs(d), p.servoSpeed * 0.001 * f);
        }
      }
      g.input = bus > 0 ? g.a * g.v / (g.eff * bus) : 0;
      pw.inputA += g.input;
      const loss = g.a * g.v * (1 / g.eff - 1);
      g.temp += (p.ambient + loss * p.thermalR - g.temp) * (1 - Math.exp(-1 / 30000));
      g.maxTemp = Math.max(g.maxTemp, g.temp);
      g.peak = Math.max(g.peak, g.a);
      g.min = Math.min(g.min, g.end);
      if (g.end < 4.8) g.lowMs++;
      if (g.limited) g.limitMs++;
      g.status = stop || (g.limited ? '限流' : g.end < 4.8 ? '低于筛选线' : '稳压');
      over = over || g.limited || !!g.trip;
      pw.a += g.a;
      pw.v = Math.min(pw.v, g.end);
    }
    pw.peakInput = Math.max(pw.peakInput, pw.inputA);
    pw.f = Math.max(0, Math.min(1, (pw.v - limits.MIN_V) / (limits.FULL_V - limits.MIN_V)));
    m.peakInput = pw.peakInput;
    m.powerMs++; m.sumA += pw.a;
    m.peakA = Math.max(m.peakA, pw.a);
    m.minV = Math.min(m.minV, pw.v);
    if (over) m.overMs++;
    if (rails[0].limited || rails[1].limited) m.ratedMs++;
    if (pw.v < 4.8) m.lowMs++;
    if (!pw.f) m.stallMs++;
  }
  const api = { channels, groups, params, modes, create, reset, step };
  if (typeof module !== 'undefined' && module.exports) module.exports = api; else root.SimUBEC = api;
})(this);
