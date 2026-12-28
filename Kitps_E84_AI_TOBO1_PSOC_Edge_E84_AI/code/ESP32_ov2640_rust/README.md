# KIT_PSE84_AI ESP32-S3 视觉跟踪固件（Rust / no_std）

这是主仓库 `code/ESP32_ov2640`（ESP-IDF + C + FreeRTOS）的 ESP32-S3 部分
Rust 重写，位于 `code/ESP32_ov2640_rust`。C 固件保留为参考实现，尚未删除。
硬件不变：

- GOOUUU ESP32-S3-CAM N16R8（ESP32-S3，16 MB Flash，8 MB PSRAM，OV2640）
- 与 STM32H743 主控通过 UART1 相连，115200 8N1
- ESP32 只做视觉计算并把 PID 控制量回传给 H7；舵机由 H7 统一输出 PWM

固件完全 `no_std`，使用 `esp-hal 1.2`、`esp-rtos`/Embassy executor 和本地
vendored 的 `esp32s3-cam-async`（已适配 esp-hal 1.2，见
[`vendor/esp32s3-cam-async/VENDORED.md`](vendor/esp32s3-cam-async/VENDORED.md)）。

## 快速开始

环境：Espressif Xtensa Rust 工具链（`rust-toolchain.toml` 使用 `esp` channel）、
`probe-rs`。首次安装时用 `espup install --targets esp32s3 --toolchain-version 1.97.0.0`
与 GitHub Actions 保持一致。每次新终端先加载工具链环境：

```bash
source ~/export-esp.sh
```

### 编译 / 烧录 / 运行（生产固件）

```bash
cargo build --release
cargo run --release          # .cargo/config.toml 使用 probe-rs 烧录并启动
```

日志通过 USB JTAG 的 RTT 输出，`probe-rs run` 会自动显示；`DEFMT_LOG`
默认是 `info`。

### 无 H7 的硬件自检

相机、颜色转换、ROI/模板跟踪、PID、UART 结果编码可以在没有 H7 的情况下跑通：

```bash
cargo run --release --features self-test
```

该模式在启动 3 秒后向命令队列注入一条 `TRACK`（目标 1，画面中心），并打开
OV2640 的彩条测试图案（显式切换到 sensor bank 后写 `COM7`），因此不依赖镜头前
是否有纹理。日志应出现：

```text
self-test: OV2640 colour bar enabled
self-test: injected TRACK target 1 at frame centre
track state idle -> tracking (target 1)
frames=... fps=... state=tracking ... lost=false
```

彩条是重复图案，模板可能在竖直方向缓慢漂移，但 `state` 应保持 `tracking`。
生产构建不会打开彩条。

### 电脑实时预览（开发调试）

启用 `telemetry` feature 后，固件通过 UART0（板载 USB-UART 口，GPIO43）以
921600 8N1 发送 80×60 灰度预览（约 5 fps）和逐帧跟踪元数据；H7 的 UART1
链路不受影响。电脑端用 Tkinter 显示画面、ROI、结果和状态：

```bash
python3 -m pip install -r tools/monitor/requirements.txt
python3 tools/monitor/monitor.py --port /dev/ttyUSB0   # Windows: COMx

# 无硬件先看 UI/协议
python3 tools/monitor/monitor.py --demo
```

固件侧：

```bash
# 无 H7：Idle 状态也持续预览真实相机（80x60，约 5 fps）
cargo run --release --features idle-preview

# 更高画质：160x120 全灰度，约 2.5 fps
cargo run --release --features 'idle-preview preview-hires'

# USB Serial/JTAG CDC：160x120，约 12.5 fps（推荐）
cargo run --release --features 'idle-preview preview-hires telemetry-usb'

# 彩色 + 默认 TRACK（真实相机，3 秒后全图找纹理）
cargo run --release --features 'idle-preview preview-color preview-track'

# 彩条 + TRACK（保证能看到跟踪效果）
cargo run --release --features 'idle-preview preview-color preview-track self-test'

# P1 ROI-only 灰度（真实场景 p95 约 -47%）
cargo run --release --features 'idle-preview preview-color preview-track roi-gray'

# P2 ZNCC 匹配（抗亮度偏移，原型）
cargo run --release --features 'idle-preview preview-color preview-track roi-gray zncc'

# 有自检：3 秒后注入 TRACK 并打开彩条
cargo run --release --features 'idle-preview self-test'
```

`idle-preview` 隐含 `telemetry`；Idle 时发送 `state=0` 状态包，PC 会隐藏 ROI/
结果叠加，只显示相机画面。监控是 best-effort：预览被丢弃不会阻塞跟踪。协议、
带宽预算和敏捷 Sprint 计划见 [`docs/MONITORING.md`](docs/MONITORING.md)。

### 主机测试

```bash
cargo test-host
```

`test-host` 是 `.cargo/config.toml` 里的别名：`-p kipts-tracker-core` +
`x86_64-unknown-linux-gnu` + 禁用 Xtensa 的 `build-std`。测试包括：

- AA55 帧解析/重同步、命令与结果字段逐字节布局；
- 合成的 160×120 弱纹理/强纹理/小目标、静止抖动、遮挡后复锁；
- 卡尔曼、均值滤波、PID 限幅。

当前结果：20 个单元测试 + 5 个跟踪测试全部通过；合成画面模板匹配误差
约 1.75 px，小目标约 3.43 px，静止目标标准差 < 0.5 px。

## 硬件接线

引脚与 GOOUUU ESP32-S3-CAM 丝印一致（也是 Espressif `BOARD_ESP32S3_GOOUUU`）：

| 信号 | GPIO | 说明 |
|---|---:|---|
| H7 UART1 TX | 1 | ESP32 → H7 USART RX |
| H7 UART1 RX | 2 | ESP32 ← H7 USART TX |
| 角色检测 | 14 | 高 = A 板，低/悬空 = B 板；内部下拉 |
| OV2640 XCLK | 15 | LCD_CAM MCLK，20 MHz |
| OV2640 SIOD | 4 | SCCB SDA，100 kHz |
| OV2640 SIOC | 5 | SCCB SCL |
| OV2640 VSYNC | 6 | 帧同步 |
| OV2640 HREF | 7 | 行有效 |
| OV2640 PCLK | 13 | 像素时钟 |
| OV2640 D0 | 11 | 低 4 位不是 GPIO 顺序 |
| OV2640 D1 | 9 | |
| OV2640 D2 | 8 | |
| OV2640 D3 | 10 | |
| OV2640 D4 | 12 | |
| OV2640 D5 | 18 | |
| OV2640 D6 | 17 | |
| OV2640 D7 | 16 | |

GND 必须与 H7 共地。GPIO43/44 是板载 USB 串口，GPIO19/20 是原生 USB，均不用于
OV2640 或 H7 UART。

## 协议（与 H7/C 固件逐字节兼容）

```text
AA 55 LEN TYPE PAYLOAD... XOR
LEN   = 1 + payload.len()       (TYPE 也算 1 字节)
XOR   = TYPE ^ payload[0] ^ ... (不包含 LEN)
```

| 方向 | TYPE | 负载 | 字段 |
|---|---:|---:|---|
| H7 → ESP32 命令 | `0x02` | 10 B | `cmd u8, target_id u8, param1 i32 LE, param2 i32 LE` |
| ESP32 → H7 结果 | `0x02` | 18 B | `target_id u8, x_mm i32, y_mm i32, pan i32, tilt i32, lost u8` |
| H7 → ESP32 文本 | `0x03` | 0–63 B | 外部控制关闭时忽略 |
| ESP32 → H7 浏览器转发 | `0x04` | ≥2 B | 外部控制关闭时不发送 |

命令码：`0x10 TRACK`、`0x11 ASSIST_POS`、`0x12 RELOCK`、`0x13 RELEASE`、
`0x14 UPLOAD_DATA`。

`TRACK/ASSIST_POS` 的 `param1` 是相对云台指向的角度（整度），`param2` 是距离
（cm）。固件按原 C 代码换算为预测像素：

```text
FOV_H = 50°, px_per_deg = 160 / 50 = 3.2, center = (80, 60)
|angle| < 25° 且 dist > 0 时 seed = (80 + angle * 3.2, 60)
否则 seed 为空 => 全图建模
```

结果中的 `x_mm/y_mm` 是像素 × 1.875 的“伪毫米”，与 H7 `config_mount.h`
的 `ESP32_PIXEL_TO_MM_X/Y` 一致；`pan/tilt` 是 PID 输出（限幅 ±400）。

## 架构

```text
tracker-core/                  纯逻辑，no_std，可在 PC 上测试
├── protocol.rs                AA55 帧、命令/结果、角度→像素
├── vision.rs                  RGB565→灰度、Sobel、3×2 ROI 选择、SAD 搜索
├── tracker.rs                 三 ROI 模板跟踪 + 丢失/复锁状态机
├── filter.rs                  5 点均值 + 4 状态卡尔曼
└── control.rs                 双轴 PID

src/                           固件（依赖 esp-hal / esp-rtos / cam-async）
├── main.rs                   时钟、esp-rtos、UART、LCD_CAM、任务启动
├── board.rs                  GOOUUU 引脚表与 GPIO14 角色检测
├── camera.rs                 OV2640 SCCB 初始化 + 连续 VSYNC DMA 流
├── uart_link.rs              UART1 异步接收、帧解析、命令队列
├── tracking.rs               帧组装 → 灰度 → Tracker → PID → 结果帧
└── self_test.rs              --features self-test 时注入 TRACK、开彩条
```

运行方式：

1. `uart_link::rx_task` 持续 `read_async`，解析出命令后放入容量 8 的
   `embassy_sync::Channel`；队列满时丢弃并计数。
2. `tracking::tracking_task` 拥有相机、Tracker、PID 和 UART TX。它每收到一个
   DMA chunk 就检查一次命令，然后组装帧；VSYNC EOF 后把缺失的 64 字节 AFIFO
   尾巴补 0，再处理。
3. 状态非 `Idle` 时，每帧发送 18 字节结果。`Idle` 时仍然消费/丢弃相机帧，
   保持 VSYNC 对齐。

### 为什么用连续流而不是一帧一停

一帧一停（每次 `cam_reset` + 有限 `DmaRxBuf`）能保证 38,400 字节完整帧，但
每帧要等下一次 VSYNC，实测只有约 10 fps。连续 VSYNC 流式采集实测 25.0 fps；
代价是 AFIFO 尾部 64 字节（最后半行）丢失，固件补 0，跟踪区域在画面中心，
不影响 ROI 模板。

### 相机尺寸/内存

- 传感器输出：RGB565 QQVGA 160×120，38,400 B/帧
- 静态 `.bss`：约 143 KiB（RGB 38.4K + 灰度 19.2K + 梯度 19.2K + DMA ring 32K +
  chunk 32K + 任务池）；esp-rtos 主栈约 176 KiB，静态 RAM 合计约 320 KiB，仍在
  512 KiB 内部 SRAM 以内
- 不使用 PSRAM；所有大缓冲在 `.bss`，由 `ConstStaticCell` 取得 `&'static mut`
- 普通场景实测 25 fps；彩条自检模式约 8 fps（测试图案的时序/帧率较低）
- 跟踪中处理约 11–15 ms/帧；首次建模约 7–15 ms；Idle/Lost 状态约 3 ms/帧

## 性能对比

在相同的 90 帧合成序列上做了 C/Rust 主机微基准（同一输入、相同最终位置），
并记录了板上 Rust 的实测数据。核心结论：

- 模板匹配内核 C 更快（无边界检查、GCC `-O2` 很强）；
- 灰度转换 Rust 更快（`-Os` 下约 2.4×）；
- 在固件实际的 `-Os`/`opt-level=s` 档位，整帧（灰度+跟踪）Rust 约快 1.33×；
- 板上 Rust 普通场景 25 fps，`opt-level=3` 相对 `s` 约快 10–15%。

完整表格、测试方法、板上数据和复现步骤见
[`docs/PERFORMANCE.md`](docs/PERFORMANCE.md)。合并到主仓库的分阶段方案见
[`docs/INTEGRATION.md`](docs/INTEGRATION.md)。

## 与 C 固件的差异

保留：

- 协议字节布局、命令码、结果字段、XOR 范围；
- 角度/距离→像素种子、FOV 常数；
- 三高梯度 ROI（3×2 网格、16×16、步长 4、阈值 10、最多 3 个）；
- SAD 模板匹配、离群剔除、模板 `(3T+new)/4` 更新；
- 丢失 5 帧判定、16/32/64 px 逐级复锁、PID 参数与限幅；
- GPIO14 角色检测、UART1 引脚。

主动调整：

- 丢失/复锁成功后立即更新结果与 PID（C 会晚一帧）；`Idle` 下的 `RELOCK`
  被忽略，避免无模型时漂到 `Lost`；
- 相机初始化失败时，`TRACK` 命令仍回一个 `lost=1` 的结果，H7 不必等超时；
- 相机 DMA 连续运行，VSYNC 尾部补 0；
- 无动态内存分配（C 每帧 `malloc` 梯度图，Rust 用静态 workspace）。

未移植（原 C 中未启用或未使用）：

- `ENABLE_EXTERNAL_CONTROL=0` 的 WiFi/WebSocket/`network_manager.c`；
- `assist_pos.c`、`PWM`/`GPIO` 舵机驱动（ESP32 不控制舵机）；
- `relock.c` 的独立全图搜索（tracker 使用模板复锁）；
- `Preprocess_Equalize/Scale/Binarize`、`Gradient_Track` 等死代码；
- `EXP_TRACK_FULL_FRAME` 全图单模板对比实验（生产路径为三 ROI）。

## 验证状态

已完成：

- 主机：协议/算法测试全部通过；
- 硬件：OV2640 初始化、普通场景连续 25 fps 采集、彩条下跟踪保持
  `tracking`（约 8 fps）、结果帧编码与 UART TX 运行、GPIO14 角色检测、
  RTT 日志；
- `cargo build --release` 与 `--features self-test` 均通过。

尚未完成：

- 与真实 H7 的 UART 联调（当前只连接了 ESP32-S3-CAM；协议与 UART 引脚已按
  原工程核对，主机测试覆盖帧格式）；
- 真实人物/场景的跟踪精度、丢帧率和复锁率（需要上板整定）；
- 外部 WiFi/WebSocket 控制（原工程也未启用）。

## 参考

- 主仓库根目录：`../../../`（从本目录向上三层）
- ESP32 C 固件：`../ESP32_ov2640`
- 接线：`../WIRING.md`
- C 测试：`../tests/test_esp32_tracker.c`、`test_protocol.c`
- `esp32s3-cam-async`：<https://github.com/cbruiz/esp32s3-cam-async>
