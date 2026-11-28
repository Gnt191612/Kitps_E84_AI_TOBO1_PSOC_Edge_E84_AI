# C → Rust 对照与移植记录

本文记录主仓库 `code/ESP32_ov2640` 的每个源文件在 Rust 工程中的去向，便于继续维护
或和原固件对照。

## 模块对照

| C 文件 | Rust 位置 | 说明 |
|---|---|---|
| `Core/main.c`、`Core/system.c` | `src/main.rs`、`src/tracking.rs` | 初始化、调度、每帧处理 |
| `Communication/frame.c` | `tracker-core/src/protocol.rs` | 帧编码/解码、XOR |
| `Communication/protocol.c` | `tracker-core/src/protocol.rs`、`src/uart_link.rs` | 解析状态机、命令分发 |
| `Drivers/uart/uart.c` | `src/uart_link.rs` | UART1 异步接收/发送 |
| `Drivers/ov2640/camera_io.c`、`ov2640.c` | `src/camera.rs` + vendored `esp32s3-cam-async` | SCCB + OV2640 寄存器表 |
| `Vision/capture.c` | `src/camera.rs` | DMA 帧组装 |
| `Vision/preprocess.c` | `tracker-core/src/vision.rs` | RGB565→灰度 |
| `Vision/feature.c` | `tracker-core/src/vision.rs` | Sobel `|gx|+|gy|` |
| `Vision/roi/roi_select.c` | `tracker-core/src/vision.rs` | 3×2 网格 + top-3 |
| `algorithm/track_algorithm.c` | `tracker-core/src/tracker.rs` | 建模、SAD、复锁 |
| `algorithm/filter.c` | `tracker-core/src/filter.rs` | 均值 + 卡尔曼 |
| `tracking/tracker.c` | `tracker-core/src/tracker.rs` | 状态机 |
| `tracking/closed_loop.c` | `tracker-core/src/control.rs` | PID |
| `data_logger/logger.c` | `defmt` + RTT | 日志 |
| `algorithm/predict.c` | 未移植 | C 中更新但从未使用 |
| `tracking/relock.c` | 未移植 | C 中仅 `Relock_Init` 被调用 |
| `tracking/assist_pos.c` | 未移植 | C 中无调用者 |
| `Drivers/pwm`、`Drivers/gpio` | 未移植 | ESP32 不控制舵机；GPIO14 角色检测已内联 |
| `Communication/network_manager.c` | 未移植 | `ENABLE_EXTERNAL_CONTROL=0` 死代码 |
| `data_logger/error_rate.c`、`performance.c` | 未移植 | 仅用于旧实验输出 |

## 行为对照

- 协议常量、字段偏移、XOR 范围完全一致；见 `tracker-core/src/protocol.rs` 的
  单元测试（含逐字节期望）。
- `angle_dist_to_px` 的 50° FOV、3.2 px/deg、±25° 边界一致。
- ROI 选择：`rx/ry/rw/rh` 裁剪、`cell_w = rw/3`、`cell_h = rh/2`、最小 16、
  步长 4、阈值 10、重叠 `<16` 判定、降序插入 top-3，均按 C 复刻。
- 模板匹配：搜索半径 8；半径 >16 时先步长 2 再 ±1 精搜；MAD 上限 22；
  中位位移、离群阈值 4、模板 `(3T+new)/4` 更新，均一致。
- 丢失：连续 5 帧失败 → `Lost`；自动复锁半径 16/32/64；`RELOCK` 命令进入
  `Relocking`，3 次失败 → `Lost`。
- PID：Kp=2.5、Ki=0.05、Kd=0.5，积分 ±200，输出 ±400，中心 150/112.5。
- 卡尔曼：Q=10、R=4、P 初值 100I、dt 限制 0.033–0.5 s。

## 有意修正

1. 复锁成功立即写结果和 PID，不再等到下一帧；H7 不会看到一帧“lost=0 但坐标
   仍是旧值”。
2. `Idle` 状态收到 `RELOCK` 直接忽略，避免 C 中无模型时进入 `Relocking` →
   `Lost` 的无效状态。
3. 无相机时对 `TRACK` 回复 `lost=1`，避免 H7 等到 1.5 s 超时。
4. 去掉每帧 `malloc(w*h)` 的梯度图，改为 `&'static mut` 静态 workspace。
5. 相机 DMA 连续运行，避免每帧重新 `cam_reset` 导致 10 fps；VSYNC 尾部
   64 B 补 0。

## 未覆盖的实验开关

`EXP_TRACK_FULL_FRAME=1` 用 32×32 单模板全图搜索，是原论文的对比实验，不是
生产路径。Rust 版本目前只实现三 ROI 生产路径；如果要恢复该实验，可以在
`tracker.rs` 增加 `TrackMode`，复用 `search_patch` 与 `vision` 的公共函数。
