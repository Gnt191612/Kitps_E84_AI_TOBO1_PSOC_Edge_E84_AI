#!/usr/bin/env python3
"""检查 3D 工具的连线表（sim_3d/nets.js）是否与 WIRING.md 一致。

用法：python check_sim_wiring.py
逐对检查 H7 引脚和对端，发现不一致时返回非零。
"""

import ast
import os
import re
import sys

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8")

here = os.path.dirname(os.path.abspath(__file__))
nets = open(os.path.join(here, "sim_3d", "nets.js"), encoding="utf-8").read()
wiring = open(os.path.join(here, "..", "WIRING.md"), encoding="utf-8").read()

# WIRING.md 中写明的连接：H7 引脚 → (nets.js 里的对端, WIRING.md 里应出现的关键字)
EXPECT = {
    "PB6": ("LS.HV1", "PB6 (USART1_TX)"),
    "PB7": ("LS.HV2", "PB7 (USART1_RX)"),
    "PD5": ("A.G2", "PD5 (USART2 TX)"),
    "PD6": ("A.G1", "PD6 (USART2 RX)"),
    "PD8": ("B.G2", "PD8 (USART3 TX)"),
    "PD9": ("B.G1", "PD9 (USART3 RX)"),
    "PC0": ("R.TRIG", "PC0"),
    "PC6": ("BB.DIV_OUT", "PC6"),
    "PC10": ("TTL.RXD", "PC10 (UART4_TX)"),
    "PC11": ("TTL.TXD", "PC11 (UART4_RX)"),
    "PB8": ("PCA.SCL", "PB8 (I2C1_SCL)"),
    "PB9": ("PCA.SDA", "PB9 (I2C1_SDA)"),
}

pairs = re.findall(r"add\('\w+', '[^']*', '([\w.+-]+)', '([\w.+-]+)'", nets)
inputs = [(src + sign, dst + '.IN' + sign)
          for src, dst in [('PSU.OUT', 'BUS'), ('BUS.A', 'UA'), ('BUS.B', 'UB')] for sign in '+-']
inputs.append(('UB.REF', 'BB.G'))
power = [pair for pair in pairs if any(pin.startswith(('PSU.', 'BUS.', 'UA.', 'UB.', 'PD.', 'DIST.', 'USB4.IN')) for pin in pair)]
if sorted(power) != sorted(inputs):
    raise SystemExit('双 UBEC 总路、分组输入或参考地缺线、重复、跨接或极性错误')
for board in ('A', 'B', 'E', 'H7'):
    if pairs.count((board + '.USB', 'USB4.' + board)) != 1:
        raise SystemExit('独立 USB 供电错误：' + board)
servo = re.findall(r"\['(S\w+)', '[^']*', '(H7\.\w+)', '", nets)
links = {frozenset(p) for p in pairs} | {frozenset((s + ".S", h)) for s, h in servo}

errors = []
for pin, (other, key) in EXPECT.items():
    if frozenset(("H7." + pin, other)) not in links:
        errors.append("nets.js 缺少连接 H7.%s - %s" % (pin, other))
    if key not in wiring:
        errors.append("WIRING.md 里找不到 “%s”" % key)
if any(pin in ("PCA.VP", "PCA.VN", "PCA.VH") for pair in pairs for pin in pair):
    errors.append("PCA9685 电源端子和 V+ 必须留空")
for key in ("UB.REF", "UA.IN+", "UB.IN+", "PCA.GND", "PCA.VCC"):
    if key not in nets:
        errors.append("nets.js 没有舵机驱动板的连接 %s" % key)
# 舵机通道号要和 servo_out.h 一致
order = re.findall(r"\['(S\w+)', '[^']*', (\d)\]", nets)
want = [("SR", "0"), ("SAP", "1"), ("SAT", "2"), ("SBP", "3"), ("SBT", "4"), ("SEP", "5"), ("SET", "6")]
if order != want:
    errors.append("nets.js 的舵机通道顺序和 servo_out.h 不一致：%s" % order)
model = open(os.path.join(here, "sim_3d", "ubec.js"), encoding="utf-8").read()
channels = ast.literal_eval(re.search(r"const channels\s*=\s*(\[.*?\]);", model, re.S)[1])
groups = ast.literal_eval(re.search(r"const groups\s*=\s*(\[.*?\]);", model, re.S)[1])
if channels != [name for name, _ in want] or groups != [[1, 2, 3, 4], [0, 5, 6]]:
    errors.append("双 UBEC 通道分组错误")
else:
    for name, group in zip("AB", groups):
        pins = "CH" + "/".join(map(str, group))
        rows = [line for line in wiring.splitlines() if line.startswith(("| " + name + " | UBEC-", "| UBEC-" + name + " |"))]
        if len(rows) != 2 or any("UBEC-" + name not in row or re.findall(r"CH[0-9/]+", row) != [pins] for row in rows):
            errors.append("装配表、速查表和电流报告分组不一致：UBEC-%s 应为 %s" % (name, pins))
for key, why in (("P9_3", "J5 接收"), ("P9_2", "J5 发送"), ("VDD_1V8", "J5 第 1 针"),
                 ("驱动板 V+", "舵机电源输入"), ("PCA9685", "舵机驱动板"), ("TXS0102", "电平转换模块")):
    if key not in wiring:
        errors.append("WIRING.md 没有写明 %s（%s）" % (key, why))

if errors:
    print("\n".join(errors))
    sys.exit(1)
print("检查通过：%d 项 H7 连接、四板 USB、双 UBEC 总路和分路、参考地及七轴通道" % len(EXPECT))
