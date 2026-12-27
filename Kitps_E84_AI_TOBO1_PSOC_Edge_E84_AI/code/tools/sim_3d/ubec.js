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
  // 各轴以本毫秒的等效电导表示。支线串联、轴间并联，公共电阻仅计一次。
  function prepare(w, g, limits) {
    const p = w.params, pw = w.power, n = g.name, flags = w.flags;
    const r = p.axisR / 1000;
    g.disabled = flags.busOff || flags['off' + n] || p.sourceV < 6;
    if (!pw.trip && !g.disabled && flags['ov' + n]) g.trip = '输出过压';
    if (g.temp >= p.tempLimit) g.trip = '过温';
    g.conductance = 0;
    for (const i of g.ids) {
      const k = channels[i], s = w.servos[k];
      pw.each[k] = 0;
      if (!pw.trip && !g.disabled && !g.trip && flags['short' + k] && !flags['wire' + k]) pw.axes[k] = '短路锁断';
      if (!s || w.servoCut(k) || pw.axes[k]) continue;
      const moving = Math.abs(s.cmd - s.pos) > 0.01 || flags['jam' + k];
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
          if (s) s.idle = limits.IDLE_MS;
          continue;
        }
        g.end = Math.min(g.end, v);
        const d = s.cmd - s.pos;
        if (Math.abs(d) <= 0.01 && !w.flags['jam' + k]) { s.idle++; continue; }
        s.idle = 0;
        if (s.surge) s.surge--;
        const f = Math.max(0, Math.min(1, (v - limits.MIN_V) / (limits.FULL_V - limits.MIN_V)));
        if (!w.flags['jam' + k]) s.pos += Math.sign(d) * Math.min(Math.abs(d), p.servoSpeed * 0.001 * f);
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
  const api = { channels, groups, params, create, reset, step };
  if (typeof module !== 'undefined' && module.exports) module.exports = api; else root.SimUBEC = api;
})(this);
