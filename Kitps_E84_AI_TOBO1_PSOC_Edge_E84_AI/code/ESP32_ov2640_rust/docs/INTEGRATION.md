# 合并到主仓库的方案

本目录是 `code/ESP32_ov2640` 的 Rust `no_std` 移植。目标不是另起一个产品，而是
在**不破坏现有 C 固件和 H7/PSE84 协议**的前提下，把 Rust 固件作为 ESP32-S3 的
下一代实现并入主仓库，最终成为默认构建，同时保留 C 版本作为参考和回滚路径。

## 目录约定

```text
code/ESP32_ov2640/          C 固件（保留，当前仍可构建/烧录）
code/ESP32_ov2640_rust/     Rust 固件（本目录，新默认候选）
code/tests/                 C/H7 主机测试（不改协议）
code/WIRING.md              接线（Rust 沿用同一引脚）
.github/workflows/          Rust 专用 CI（按路径过滤）
```

- Rust 固件是独立 Cargo workspace，不嵌入 ESP-IDF/CMake，避免两套构建系统互相
  扫描源码。
- `Cargo.lock`、`vendor/esp32s3-cam-async` 必须提交；`target/` 不入库。
- 原来的 C 固件不删除、不改协议；两块板仍烧同一份固件，由 GPIO14 区分 A/B。

## 分阶段合并

### Phase 0：本 PR（opt-in，不改默认）

- 新增 `code/ESP32_ov2640_rust`，保留 C 目录不动；
- 增加 Rust CI（`cargo build --release`、host tests、fmt、clippy）；
- 根 README 增加“Rust 版（可选）”入口；
- 评审重点：协议字节布局、跟踪算法等价性、许可证/归属、构建可复现性。

验收：CI 绿；`cargo test-host` 20+5 通过；`cargo build --release` 通过；不影响
C 构建和现有 H7/PSE84 代码。

### Phase 1：H7 实物联调与行为对齐

- 连接 H7 USART2/USART3（TX/RX 交叉、共地），用现有 H7 固件发
  `TRACK/ASSIST_POS/RELOCK/RELEASE`，核对 AA55 命令与 18 字节结果；
- 两套 ESP32 分别验证 GPIO14=A/B、角色日志、H7 路由；
- 同一场景下对比 C/Rust 的 `$T` 日志（C 固件已有 avg_us/max_us）和丢帧/复锁；
- 增加一个可重复的 H7 回路测试：固定目标、遮挡 10 帧、偏移 12 px 复锁。

验收：连续 30 分钟跟踪无异常复位；命令响应 < 100 ms；结果坐标与 C 版本在
±2 px 内；丢失/复锁状态机一致；UART 校验错误计数不增长。

### Phase 2：构建/文档接入（仍不切默认）

- 根 README 的 ESP32 构建章节增加 Rust 命令；
- `code/build_all.ps1`/`.bat` 增加 `-Rust` 可选参数（默认仍走 ESP-IDF C）；
- `code/WIRING.md` 只补一句“Rust 固件使用相同引脚”，不改接线；
- 保留 C 的 `idf.py` 构建说明，避免老用户迷路。

验收：新克隆按 README 能构建 C 和 Rust 两种固件；CI 只跑受影响的一方。

### Phase 3：切换默认并保留回滚

- 根 README、`code/DEMO.md`、`文件架构图.txt` 将 ESP32 默认固件指向 Rust；
- C 目录标记为“reference/legacy”，仍可构建；
- 发布说明写明：Rust 固件需要 `esp` toolchain + `probe-rs`，C 固件需要 ESP-IDF；
- 至少保留一个发布周期的 C 回滚路径。

验收：整机联调通过（H7 + 两套 ESP32 + PSE84 + 雷达 + 舵机）；Rust 固件 25 fps、
CPU 余量、flash/RAM 均在预算内；回滚文档经过一次实际演练。

### Phase 4：清理（可选，至少两个发布周期后）

- 将 C 的 OV2640/跟踪代码归档到 `code/ESP32_ov2640/legacy` 或只保留 tag；
- 删除重复的 C 构建文档；
- 在此之前不删除 C 代码，避免失去行为对照和回滚能力。

## 风险与对策

| 风险 | 对策 |
|---|---|
| Rust 工具链安装失败 | README 给出 `espup`/`probe-rs` 步骤；CI 固定 `esp-rs/xtensa-toolchain@v1.5` |
| vendored crate 与 esp-hal 升级冲突 | 保留 `VENDORED.md`，升级时先跑 host tests + 板上 self-test |
| H7 时序/字节序不一致 | 逐字节协议测试 + 实物 30 分钟联调；不通过不切默认 |
| flash/RAM 增长 | 当前 app 143 KB、`.bss` 146 KB + 栈 180 KB；仍在 4 MB/512 KB 预算内 |
| 两套固件行为漂移 | Phase 1 用同一场景对比 `$T`、坐标、丢失/复锁；差异记录在 issue |
| 许可证/归属 | 保留 vendored crate 的 MIT/Apache 文件；主仓库原 C 代码归属不变，新增文件沿用项目许可证 |

## 分支与提交

- 本 PR：`feat/esp32s3-rust-port`，draft，关联 issue #2，不自动关闭；
- Phase 1 另开 PR（H7 联调记录/小修复）；
- Phase 2/3 各自独立 PR，避免一个 PR 同时改代码、默认构建和全仓库文档；
- 每个 PR 保持 `cargo test-host`、`cargo build --release`、`cargo fmt --check` 通过。
