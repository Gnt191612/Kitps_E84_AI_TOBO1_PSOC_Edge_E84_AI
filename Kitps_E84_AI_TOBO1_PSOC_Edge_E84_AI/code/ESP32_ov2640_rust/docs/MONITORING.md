# 电脑实时监控（Sprint 0 原型）

本目录提供一条**只用于开发调试**的可视化链路：

```text
OV2640 -> 160x120 RGB565 -> 灰度/跟踪
                              ├─ 80x60 预览（5 fps）┐
                              └─ 58 B 跟踪元数据（25 Hz）┤
                                                       UART0 / GPIO43
                                                       USB-UART 口
                                                       PC monitor.py
                                                       Tkinter + Pillow
```

H7 的 UART1（GPIO1/2、AA55 协议）完全不参与监控，也不改变字节格式。监控是
**best-effort**：PC 或 USB 转串口跟不上时直接丢预览，绝不阻塞跟踪任务。

![monitor demo](monitor-demo.png)

上图是 `--demo` 数据生成的界面示意：红色是三个 ROI，绿色是滤波后的结果，
青色是未滤波的模板匹配中心。

## 为什么选 UART0

| 方案 | 结论 |
|---|---|
| UART0 + 板载 USB-UART | **采用**。独立于 H7 UART1，921600 足够 80x60@5fps；PC 只需 pyserial |
| USB Serial/JTAG CDC | 和 probe-rs/RTT 共用 USB，调试时容易抢占；留作后续可选 |
| RTT 自定义通道 | 需要自己写 probe-rs 主机端，跨平台调试成本高 |
| WiFi/WebSocket | 需要引入 WiFi 栈，且当前固件是 no_std；适合后续远程监控，不是 MVP |
| 读 RAM/暂停 CPU | 会干扰实时跟踪，不能做连续预览 |

## 数据预算

- 预览：`80×60` 灰度 = 4,800 B；每 5 个处理帧发一次（普通场景约 5 fps）
- 跟踪：固定 58 B；每个处理帧发一次（25 Hz）
- 合计约 **25.5 KB/s**；921600 8N1 约 92 KB/s，占用约 28%
- 帧组装、跟踪、H7 UART 均不等待监控发送；一槽 channel，满则丢

## 线上格式

```text
A5 5A | version=1 | type | len_lo len_hi | seq_lo seq_hi | payload | crc16_lo crc16_hi
```

- CRC-16/CCITT-FALSE，覆盖 `version..payload`（不含两个 magic）
- `type=1` 图像：`w=80, h=60, format=0(gray8), reserved=0, 4800 bytes`
- `type=2` 跟踪：58 B
  `state u8, target_id u8, lost u8, roi_count u8, x_px i16, y_px i16,`
  `x_mm f32, y_mm f32, pan f32, tilt f32, raw_x i16, raw_y i16,`
  `proc_us u32, fps_x10 u16, roi[3] {x,y,w,h i16}`，小端
- 坐标是 160×120 原始像素；PC 按显示缩放叠加 ROI/十字

## 使用

### 1. 接线

把 ESP32-S3-CAM 的 **USB-UART 口**（不是原生 USB/JTAG 口）接到电脑。该口对应
UART0 的 GPIO43(TX)/GPIO44(RX)，板上已有 USB 转串口芯片；H7 的 UART1 不动。

### 2. 构建并烧录

```bash
source ~/export-esp.sh
cargo run --release --features 'telemetry self-test'
```

- `self-test` 会开彩条并注入 TRACK，方便无 H7 演示；
- 只看真实画面可只用 `--features telemetry`，由 H7 或 self-test 触发跟踪；
- 生产固件不要带 `telemetry`，监控功能不参与默认构建。

### 3. 电脑端

```bash
python3 -m pip install -r tools/monitor/requirements.txt
python3 tools/monitor/monitor.py --port /dev/ttyUSB0
# Windows: --port COM5
```

无硬件时可直接看 UI 和协议：

```bash
python3 tools/monitor/monitor.py --demo
python3 tools/monitor/monitor.py --self-test
python3 tools/monitor/monitor.py --replay capture.bin
```

`--record capture.bin` 会保存原始字节流，之后可离线回放；窗口里按 `s` 保存
带叠加层的 PNG，按 `q` 退出。

## Idle 预览模式（无 H7 看真实相机）

默认 `telemetry` 只在跟踪状态发预览；加 `idle-preview` feature 后，Idle 状态
也会每 5 个相机帧转换一次灰度并发送：

```bash
cargo run --release --features idle-preview
```

- 不打开彩条、不注入 TRACK，适合没有 H7 时看真实镜头；
- 发送 `state=0` 的状态包，PC 会清空 ROI/结果叠加，只显示 `IDLE preview`；
- 一旦 H7 发 `TRACK`，自动切回跟踪预览，不需要重新烧录；
- `idle-preview` 隐含 `telemetry`，生产构建仍然不开启。

实机 CH340 测试（8 s）：

```text
images=40 tracks=40 crc_errors=0 bad_frames=0
track state=0 x=-1 y=-1 rois=0
```

## 更高画质：`preview-hires`

默认预览是 80×60，适合 5 fps；如果更在意清晰度而不是帧率，加上
`preview-hires` 发送完整的 **160×120 灰度**帧：

```bash
cargo run --release --features 'idle-preview preview-hires'
```

- 921600 下约 **2.5 fps**（每 10 个处理帧一张），19.2 KB/帧；
- 4 倍像素，PC 端用双线性放大，文字/轮廓明显好于 80×60；
- 仍走 UART0，不改变 H7 UART1；带宽占用更高，track 包在发图期间可能被丢；
- 可和 `telemetry`/`idle-preview` 组合；生产构建仍不开启。

如果以后需要 160×120 彩色或多路视频，优先考虑 USB Serial/JTAG CDC 或 WiFi，
而不是继续提高 UART 波特率；当前 CH340 + 921600 的稳定区间更适合灰度调试。

## USB Serial/JTAG CDC（推荐高画质）

原生 USB CDC 带宽远高于 CH340 UART，适合 160×120 甚至后续彩色：

```bash
# 原生 USB 看画面；CH340/TTL 仍可保持连接用于烧录
cargo run --release --features 'idle-preview preview-hires telemetry-usb'

# 电脑端：USB CDC 的 baud 参数被忽略，填 921600 只是沿用默认值
python3 tools/monitor/monitor.py --port /dev/ttyACM0
```

- `telemetry-usb` 隐含 `telemetry`，选择 `USB_DEVICE` 作为发送端；
- 配合 `preview-hires` 时 `IMAGE_EVERY=2`，160×120 约 **12.5 fps**
  （240 KB/s）；
- 不配 `preview-hires` 时是 80×60、12.5 fps；
- UART0 的降级发送代码仍保留，不选 `telemetry-usb` 就回到 CH340；
- USB CDC 与 probe-rs/RTT 共用原生 USB：**烧录/抓 RTT 时用 CH340 TTL 或先关
  monitor**；当前测试中 probe-rs 仍能识别 JTAG，但不要同时让 monitor 占用 CDC。

实机 CH340 烧录 + 原生 USB 读取，10 s：

```text
images=125 tracks=125 crc_errors=0 bad_frames=0
image: 160x120, ~12.5 fps
```

对比：

| 传输 | 分辨率 | 帧率 | 备注 |
|---|---|---:|---|
| UART0 80×60 | 80×60 | ~5 fps | 最低带宽 |
| UART0 hi-res | 160×120 | ~2.5 fps | 921600 上限附近 |
| USB CDC hi-res | 160×120 | **~12.5 fps** | 推荐调试画质 |
| USB CDC 彩色 | 160×120 RGB565 | 待实现 | 下一步，约 384 KB/s @10 fps |

下一步若还嫌糊，优先做 USB CDC 的 **RGB565 彩色**或 **320×240**，而不是继续
提高 UART 波特率。

## 彩色 USB CDC + 默认 TRACK 预览

`preview-color` 把 160×120 RGB565 彩色帧分成 8 个 4,800 B 分片，通过 USB CDC
发送；PC 端用 numpy 解码后拼接，避免 38.4 KB 大包压垮跟踪任务栈。

```bash
# 真实相机；3 秒后自动注入 TRACK，全图选择高梯度区域
cargo run --release --features 'idle-preview preview-color preview-track'

# 彩条 + TRACK，保证有可跟踪纹理
cargo run --release --features 'idle-preview preview-color preview-track self-test'

python3 tools/monitor/monitor.py --port /dev/ttyACM0
```

- 帧率约 **8 fps**，彩色 160×120；每帧 8 个分片；
- camera RGB565 是**高字节在前**，PC 用 `>u2` 解码；
- `preview-track` 使用 `param2=0`，tracker 做全图 ROI 扫描；对着空白墙面
  仍可能 `LOST`，这是目标没有纹理，不是预览问题；彩条模式可以稳定看到跟踪；
- 需要 `numpy`（`tools/monitor/requirements.txt` 已包含）；
- 旧版 monitor 不认识 `format=2` 的彩色分片（也没有 numpy 解码），需用本仓库脚本。

实机验证：

```text
彩色真实相机: 98 帧 / 292 个跟踪包, 160x120, CRC 0
彩条 + track: 24 帧 / 68 个跟踪包, state=TRACK 66 次
```

### P1 ROI-only 灰度

`roi-gray` 只转换三个 ROI 周围 48×48 的搜索带，建模型/重捕获时自动回退
全图。真实纹理场景 8 s A/B：

```text
P0 full: p50=4674us p95=4742us, 202 track packets, CRC 0
P1 roi-gray: p50=2369us p95=2512us, 202 track packets, CRC 0
```

p50 -49%、p95 -47%；默认构建不启用，命令见 README。

### P2 ZNCC 匹配

`zncc` feature 用零均值归一化互相关替代 SAD，模板/候选窗口先减均值，因此
整体亮度偏移不会改变匹配分数。当前实现是 P2 的第一个增量：

- 16×16 模板，粗搜 step-2 + ±1 精修；
- 接受阈值 `TRACK_ZNCC_MIN = 0.60`；
- 尚未实现 BPC 的部分相关上界，所以单候选成本高于 SAD；
- host 测试覆盖“整体 +40 亮度偏移仍能匹配”；
- 由于当前摄像头硬件有条纹，尚未做硬件 A/B。

命令：

```bash
cargo run --release --features 'idle-preview preview-color preview-track roi-gray zncc'
```

## 敏捷开发方式

### Sprint 0（本原型，已完成代码/可离线演示）

- 用户故事：作为开发者，我不接 H7 也能看到相机预览、ROI、跟踪结果和状态。
- 交付：固件 `telemetry` feature、UART0 协议、PC 监控 UI、`--demo/--self-test/--replay`。
- 验收：`cargo build --release --features 'telemetry self-test'` 通过；
  `monitor.py --self-test` 通过；无硬件时 `--demo` 可展示。

### Sprint 1（上板联调，1 周）

- 接 USB-UART，验证 5 fps 预览 + 25 Hz 元数据、CRC 错误率、滚动 30 分钟。
- 验收：跟踪帧率不因监控下降；端到端延迟 < 200 ms；CRC 错误 < 0.1%；
  `--record` 文件可回放且与实时画面一致。

### Sprint 2（可复现与指标，1 周）

- 增加记录文件头/时间戳、丢包统计、延迟直方图；把 parser 测试加入 CI。
- 验收：任意一次异常可用 `--record` + `--replay` 复现；CI 覆盖协议解析。

### Sprint 3（可选）

- 多目标/双板切换视图、远程 WebSocket 监控；仍保持 UART1 协议不变。
- 只有在 Sprint 1/2 的验收通过后才考虑，不在 MVP 中引入 WiFi。

### 开发节奏

- 每个 Sprint 只改一个垂直切片（协议 → 固件 → UI → 测试），保持 feature flag；
- PR 小而可回滚；每个 PR 附 `--demo` 或 `--replay` 的截图/录屏；
- 每日站会看三个数：预览 fps、元数据 Hz、CRC/丢包；
- 代码评审先看协议兼容性，再看 UI。

## 常见问题

- **`tracks` 在涨、`images` 一直是 0，窗口全黑**：旧固件只有 1 个 channel 槽位，
  且每帧先发 track，后面的 image `try_send` 永远失败。更新到包含
  `fix(monitor): stop dropping every image packet` 的版本，并重启监控程序。
- **有 `images` 但画面全黑**：镜头盖、曝光/彩条未开，或目标场景太暗；先用
  `--features 'telemetry self-test'` 的彩条确认链路。
- **CRC 错误/花屏**：确认两端都是 921600 8N1、共地；CH340 在高波特率下不稳定时
  把固件 `BAUD` 和 PC `--baud` 一起降到 460800。

## 当前限制

- 预览是 80×60 灰度、约 5 fps，不是全分辨率视频；用于调参/验收足够，不用于演示视频录制。
- 需要板载 USB-UART 口和电脑的串口权限（Linux 把用户加入 `dialout`/`uucp`）。
- 已用 CH340 `/dev/ttyUSB0` 做 12 s smoke：**21 images + 101 tracks，CRC 0**；
  Sprint 1 的 30 分钟稳定性/延迟验收尚未执行。
- 监控包可能被丢弃；丢包不会影响 H7 结果和跟踪状态。
