/*
 * 全部板间连线。依据 code/WIRING.md 和各固件的引脚定义。
 * 改接线时先改 WIRING.md，再改这里；tools/check_sim_wiring.py 会检查两边是否一致。
 *
 * from/to 的格式是“部件.引脚”。BB.G、BB.V 表示面包板负轨、舵机电源正轨，每次用到时自动分配一个孔。
 */
window.SIM_NETS = (function () {
  var C = { tx: '#2f7fe0', rx: '#25a55f', gnd: '#23262b', v33: '#e0453a', v18: '#f0a030', v5: '#d8212a', trig: '#f08020', echo: '#e8c020', sig: '#ef8a1e', srv: '#d82a2a', brown: '#6d3f22', usb: '#2b2d31' };
  var n = [];
  // only：只在这种接法下存在（'pc' = 临时接电脑调试）
  function add(group, title, from, to, color, note, opt) { n.push({ id: 'n' + n.length, group: group, title: title, from: from, to: to, color: color, note: note || '', drvTo: opt && opt.drvTo, drvFrom: opt && opt.drvFrom, only: opt && opt.only }); }

  // H7 ↔ 84E（必须经过 1.8 V ↔ 3.3 V 电平转换）
  add('uart84', 'H7→84E 命令（3.3 V 侧）', 'H7.PB6', 'LS.HV1', C.tx, 'USART1 TX，115200 8N1');
  add('uart84', 'H7→84E 命令（1.8 V 侧）', 'LS.LV1', 'E.J5_2', C.tx, 'J5 第 2 针 = P9_3 = SCB1 RX');
  add('uart84', '84E→H7 结果（1.8 V 侧）', 'E.J5_3', 'LS.LV2', C.rx, 'J5 第 3 针 = P9_2 = SCB1 TX');
  add('uart84', '84E→H7 结果（3.3 V 侧）', 'LS.HV2', 'H7.PB7', C.rx, 'USART1 RX');
  add('uart84', '电平转换 3.3 V 供电', 'H7.3V3A', 'LS.HV', C.v33, '来自 H7 板 3.3 V');
  add('uart84', '电平转换 1.8 V 基准', 'E.J5_1', 'LS.LV', C.v18, 'J5 第 1 针 = VDD_1V8');
  add('uart84', '电平转换共地', 'LS.GND', 'BB.G', C.gnd);
  add('uart84', '84E 共地', 'E.J5_6', 'BB.G', C.gnd, 'J5 第 6 针 = GND');

  // H7 ↔ ESP32
  add('uartA', 'H7→ESP32-A 命令', 'H7.PD5', 'A.G2', C.tx, 'USART2 TX → ESP32 UART1 RX');
  add('uartA', 'ESP32-A→H7 结果', 'A.G1', 'H7.PD6', C.rx, 'ESP32 UART1 TX → USART2 RX');
  add('uartA', 'ESP32-A 共地', 'A.GND', 'BB.G', C.gnd);
  add('uartA', 'ESP32-A 角色脚', 'A.G14', 'A.3V3', C.v33, 'GPIO14 接 3.3 V 表示 A 板');
  add('uartB', 'H7→ESP32-B 命令', 'H7.PD8', 'B.G2', C.tx, 'USART3 TX → ESP32 UART1 RX');
  add('uartB', 'ESP32-B→H7 结果', 'B.G1', 'H7.PD9', C.rx, 'ESP32 UART1 TX → USART3 RX');
  add('uartB', 'ESP32-B 共地', 'B.GND', 'BB.G', C.gnd);
  add('uartB', 'ESP32-B 角色脚', 'B.G14', 'BB.G', C.gnd, 'GPIO14 接 GND 表示 B 板（也可悬空）');

  // 雷达
  add('radar', '雷达触发', 'H7.PC0', 'R.TRIG', C.trig, 'GPIO 推挽输出');
  add('radar', '雷达回波（分压前，5 V）', 'R.ECHO', 'BB.DIV_IN', C.echo, '经 2.2 kΩ 到分压点');
  add('radar', '雷达回波（分压后）', 'BB.DIV_OUT', 'H7.PC6', C.echo, 'TIM3_CH1 输入捕获，分压点约 3.0 V');
  add('radar', '雷达供电', 'H7.5VA', 'R.VCC', C.v5, '5 V');
  add('radar', '雷达共地', 'R.GND', 'BB.G', C.gnd);

  // 调试串口
  // 整机不接电脑，这几根线只在调试时临时接，默认不画
  add('debug', '调试串口 H7 发送', 'H7.PC10', 'TTL.RXD', C.tx, 'UART4 TX，921600，日志和 $E 事件', { only: 'pc' });
  add('debug', '调试串口 H7 接收', 'TTL.TXD', 'H7.PC11', C.rx, 'UART4 RX，STOP/START/STATUS/RELEARN', { only: 'pc' });
  add('debug', '调试串口共地', 'TTL.GND', 'H7.GNDA', C.gnd, '', { only: 'pc' });

  // 舵机驱动板 PCA9685：H7 只用两根 I2C 线控制它，7 只舵机插头直接插在驱动板上
  add('i2c', '驱动板 SCL', 'H7.PB8', 'PCA.SCL', C.trig, 'I2C1_SCL，100 kHz。上拉用驱动板自带的 10 kΩ');
  add('i2c', '驱动板 SDA', 'H7.PB9', 'PCA.SDA', C.echo, 'I2C1_SDA，驱动板地址 0x40');
  add('i2c', '驱动板逻辑供电', 'H7.3V3B', 'PCA.VCC', C.v33, '只给芯片供电，3.3 V。不要接到 V+');
  add('i2c', '驱动板共地', 'PCA.GND', 'BB.G', C.gnd, '和 H7 共地，舵机信号以它为基准');
  [['SR', '雷达水平舵机', 0], ['SAP', 'ESP32-A 水平舵机', 1], ['SAT', 'ESP32-A 俯仰舵机', 2],
   ['SBP', 'ESP32-B 水平舵机', 3], ['SBT', 'ESP32-B 俯仰舵机', 4], ['SEP', '84E 水平舵机', 5], ['SET', '84E 俯仰舵机', 6]].forEach(function (s) {
    add('servoSig', s[1] + ' 信号', s[0] + '.S', 'PCA.S' + s[2], C.sig, '驱动板通道 ' + s[2] + '，50 Hz，脉宽须逐只标定。插头黄线对 PWM 排针');
    add('servoPwr', s[1] + ' 电源', s[0] + '.V', 'PCA.V' + s[2], C.srv, '插头红线，电来自驱动板 V+');
    add('servoPwr', s[1] + ' 地', s[0] + '.N', 'PCA.G' + s[2], C.brown, '插头棕线');
  });

  // 舵机电源：独立充电宝 → USB 转端子线 → 驱动板 V+ 绿色端子。不经升压板
  add('power', '舵机电源正极', 'CHG.S', 'PCA.VP', C.v5, '舵机专用充电宝的 5V⎓3A 口，USB 转端子线红线。不接升压板');
  add('power', '舵机电源负极', 'CHG.S', 'PCA.VN', C.gnd, 'USB 转端子线黑线。驱动板内部 V+ 的地和 GND 相通，所以和 H7 共地');
  add('power', 'H7 共地', 'H7.GNDB', 'BB.G', C.gnd);

  // 开发板都用 USB 线供电，杜邦线只传信号和共地
  add('usb', 'H7 USB 供电', 'H7.USB', 'BANK2.H7', C.usb, '充电宝 + 充电线。烧录时改接电脑。GND 经面包板和其他板共地');
  add('usb', 'ESP32-A USB 供电', 'A.USB', 'BANK.A', C.usb, '充电线插 OTG 口。烧录或看 ESP32 日志时改插 TTL 口。GND 杜邦线必须接到 H7，否则串口不通');
  add('usb', 'ESP32-B USB 供电', 'B.USB', 'BANK.B', C.usb, '充电线插 OTG 口。烧录或看 ESP32 日志时改插 TTL 口。GND 杜邦线必须接到 H7，否则串口不通');
  add('usb', '84E USB 供电', 'E.USB', 'BANK2.E', C.usb, '充电宝 + 充电线。$I 和 $C84 日志走 KitProg3 口，要看日志或烧录时接电脑');
  add('usb', 'USB-TTL 接电脑', 'TTL.USB', 'HUB.TTL', C.usb, '只用于调试时看日志和发命令', { only: 'pc' });
  return n;
})();

window.SIM_GROUPS = {
  uart84: 'H7 ↔ 84E', uartA: 'H7 ↔ ESP32-A', uartB: 'H7 ↔ ESP32-B', radar: '雷达',
  i2c: 'H7 ↔ 舵机驱动板', servoSig: '舵机信号', servoPwr: '舵机供电', power: '舵机电源与共地', usb: 'USB 供电'
};
