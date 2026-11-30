# C 与 Rust 实现的性能对比

本文只比较 **ESP32 跟踪算法核心**，不把 WiFi/WebSocket、日志、UART 和相机驱动
混进算法数字。所有数字都是可复现的本机 x86-64 微基准；板上数字单独列出。

## 结论（TL;DR）

- **模板匹配内核：C 更快**。C 用裸指针遍历，没有边界检查；Rust 使用安全索引、
  `Result`/`Option`，在 `-Os` 下 LLVM 的内联也不如 GCC 激进。
- **灰度转换：Rust 更快**，尤其是 `-Os` 下。Rust 的 `chunks_exact` / 迭代器
  写法比 C 的逐像素移位循环更容易被优化。
- **整帧（灰度 + 跟踪）在“固件实际优化档位”下基本相当，Rust 略快**：
  C `-Os` 约 102.6 µs/帧，Rust `opt-level=s` 约 77.3 µs/帧（本机）。
- **优化档位的影响大于语言差异**：C 改 `-O2` 后跟踪内核从 48.6 µs 降到
  5.2 µs；Rust 从 `-Os` 改 `-O3` 后跟踪内核从 55.2 µs 降到 42.8 µs（关闭
  主机 SIMD 的对比）。因此不能简单说“C 比 Rust 快”或反过来。
- 板上 Rust 已经达到 **25 fps**；`opt-level=3` 相对 `s` 只有约 **10–15%**
  的处理时间收益，帧率仍由相机决定。

## 测试方法

- CPU：AMD Ryzen 7 8845H，`taskset -c 0` 固定单核。
- C：GCC 16.2.1；Rust：rustc 1.97.0-nightly（LLVM）。
- 输入：同一份 90 帧 160×120 灰度序列（36×80 移动纹理目标、弱纹理背景、
  每帧传感器噪声），C 端生成后写入文件，Rust 端读取同一文件。
- 两端校验和一致：`426977477`；最终目标位置一致：`x=107.97, y=62.99`；
  90/90 帧保持 `TRACKING`。这说明比较的是同一算法、同一输入。
- C 的 `Tracker_Process` 每次会把 19,200 字节帧复制到 `tracker->frame_buf`；
  Rust 直接借用帧。**这个复制计入 C 的时间**，所以 C 的内核优势是在更不利的
  条件下取得的。
- 每项重复 400 次（灰度 20,000 次），取多次运行的稳定值；表中单位 µs/帧。

## 结果（x86-64，µs/帧）

| 阶段 | C `-Os`（ESP-IDF 实际档位） | Rust `opt-level=s` | C `-O2` | Rust `opt-level=3`（关闭主机 SIMD） |
|---|---:|---:|---:|---:|
| 灰度 160×120 | 54.0 | **22.1** | 22.6 | 26.1 |
| 跟踪稳态 | **48.6** | 55.2 | **5.2** | 42.8 |
| 跟踪首帧（建模） | 40.4 | **35.1** | 37.4 | **30.1** |
| 整帧稳态（灰度+跟踪） | 102.6 | **77.3** | **27.8** | 68.9 |
| 整帧首帧 | 94.4 | **57.2** | 60.0 | **56.2** |

补充：

- C `-O3` 的跟踪内核反而约 29.4 µs，比 `-O2` 慢；GCC 的自动向量化/展开在这个
  带提前退出的 SAD 循环上并不总是有利。表中因此给出 `-O2` 和 `-Os` 两档。
- Rust `opt-level=3` **不关闭 SIMD** 时，本机灰度可到约 1.7 µs、跟踪约 13.3 µs；
  这是 x86 AVX/SSE 自动向量化的结果，**Xtensa 没有对应 SIMD**，不能外推。
  上表使用 `-C llvm-args=-vectorize-loops=false -C llvm-args=-vectorize-slp=false`
  关闭向量化，更接近 ESP32-S3 的标量代码生成。
- 在 `-Os` 档位，Rust 整帧比 C 快约 **1.33×**，但跟踪内核 C 比 Rust 快约
  **1.14×**；Rust 的优势主要来自灰度转换。
- 在 C `-O2` 档位，C 整帧比 Rust `-O3` 标量快约 **2.5×**；这再次说明编译
  选项的影响大于语言本身。

## 板上结果

Rust 固件（GOOUUU ESP32-S3-CAM，OV2640 RGB565 QQVGA）：

| 配置 | 跟踪稳态 `proc_avg` | 首帧 | 彩条模式帧率 |
|---|---:|---:|---:|
| `opt-level=s` | 10.1–12.5 ms | 8.2 ms | 8.3 fps |
| `opt-level=3` | 9.2–9.3 ms | 6.9 ms | 8.3 fps |

- `proc_avg` 包含 RGB565→灰度 + 跟踪；普通场景帧率 **25.0 fps**，处理时间远小于
  40 ms 帧周期，因此当前 `opt-level=s` 已经满足实时性。
- `opt-level=3` 在板上约快 10–15%，代价是 `.text` 从 103 KB 增至 131 KB
  （flash image 143 KB → 171 KB，仍远小于 4 MB app 分区）。如果追求余量，可以
  在 `Cargo.toml` 中把 `[profile.release] opt-level` 改为 `3`。
- 彩条模式只有 8.3 fps，是 OV2640 测试图案/驱动在该模式下的帧率限制，不是
  CPU 瓶颈；普通场景仍是 25 fps。

**C 板上数字尚未采集**：当前环境没有可用的 H7 UART 对端，ESP-IDF 工具链也缺少
组件；C 固件本身已有 `$T,mode=...,frames=...,avg_us=...,max_us=...` 每秒日志，
接上 H7 或把 C 固件改成自动 TRACK 后即可用同一口径对比。没有板上 C 数据前，
不应把本机 x86 的倍率直接套到 Xtensa。

## P0 搜索/滤波优化（板上合成纹理 A/B）

为了在没有物理高对比目标时验证稳态跟踪路径，使用一个仅用于本地基准的
`bench-pattern` 构建：在灰度转换后覆盖为静态全屏高对比纹理，然后通过 RTT
读取 `frames` / `state` / `proc_avg` / `proc_max`。两组固件使用同一相机、
同一 160×120 配置、同一 25 fps 采集；RTT 在启动后 10 s 截取。

| 固件 | 状态 | 帧数 | FPS | `proc_avg` | `proc_max` |
|---|---|---:|---:|---:|---:|
| 基线（a7fed40） | TRACKING | 31 | 22.9 | 6664 µs | 8173 µs |
| P0 | TRACKING | 31 | 24.4 | **4749 µs** | **5164 µs** |

- `proc_avg` 降低约 **29%**，`proc_max` 降低约 **37%**，FPS 提高约 **6%**；
- 这是合成纹理微基准，主要用于验证搜索窗/early-exit 路径；真实低纹理场景
  两组都仍会 LOST，不能把这个数字直接等同于真实场景精度；
- P0 包含：预测中心 + 自适应半径、正常跟踪 step-2 粗搜/±1 精修、`best==0`
  提前退出、模板每 2 帧更新、MeanFilter running sum、RGB565 大端修正；
- 彩条测试图案在当前传感器/驱动组合下没有生效（图像仍是真实场景），因此
  没有用彩条做 A/B；合成纹理只覆盖跟踪计时，不代表画质。

## Flash / RAM

| | C 固件 | Rust 固件 |
|---|---:|---:|
| app image | 283 KB | 143 KB（`opt=s`）/ 171 KB（`opt=3`，含 self-test） |
| `.text` | — | 103 KB / 131 KB |
| 静态 RAM | 使用 PSRAM + 堆 | `.bss` 146 KB + esp-rtos 主栈 180 KB |
| 动态分配 | 每帧 `malloc` 梯度图、PSRAM RGB 缓冲 | 无堆分配，全部静态 |

C 的 283 KB 包含 esp32-camera、WiFi/mDNS/WebSocket 等组件（即使
`ENABLE_EXTERNAL_CONTROL=0` 仍参与链接）；Rust 只链接实际用到的代码。因此
**体积对比不是纯语言对比**，但能说明 Rust 固件的 flash 占用明显更低。

## 为什么会有这些差异

1. **C 的 SAD 内层循环**：`const uint8_t *` 指针 + 手工下标，无边界检查；
   GCC 在 `-O2` 下能把它压到约 5 µs/帧。
2. **Rust 的 SAD 内层循环**：安全切片 + 迭代器仍有边界检查/别名约束；
   LLVM 在 `-Os` 下不展开、不内联，导致约 55 µs/帧。用 `get_unchecked` 可以
   接近 C，但会引入 `unsafe`，当前优先保留安全性和可维护性。
3. **灰度**：Rust 的 `chunks_exact(2)` + `u16::from_le_bytes` 在 `-Os` 下仍能
   生成紧凑的移位/打包代码，明显快于 C 的逐字节循环。
4. **建模/ROI**：Rust 的迭代器和固定数组在首帧反而更快（30–35 µs vs 37–40 µs）。
5. **帧复制**：C 每次 `Tracker_Process` 复制 19.2 KB；Rust 不复制，部分抵消了
   内核的劣势。

## 复现

见 [`tools/bench/README.md`](../tools/bench/README.md)。C 端
`tools/bench/c_tracker_bench.c` 生成帧文件，Rust 端
`tracker-core/examples/host_bench.rs` 读取同一文件；两端都会打印校验和与最终
位置，便于确认输入一致。
