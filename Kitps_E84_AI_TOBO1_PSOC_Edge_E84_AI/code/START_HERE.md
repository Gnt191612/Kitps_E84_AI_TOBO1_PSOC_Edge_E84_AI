# 第一次接手：从雷达发现到双机接力

先用仿真看一次完整流程，再选一个模块改。系统要解决的是：目标离开一台相机的视野后，如何重新找到它并交给另一台相机。仿真让队员不在同一地点也能复现问题；它不能证明样机已通过验收。

## 先选入口

| 你现在有什么 | 下载或打开 | 第一次要做的事 |
|---|---|---|
| 只有电脑 | [离线仿真包](https://github.com/Gnt191612/Kitps_E84_AI_TOBO1_PSOC_Edge_E84_AI/releases/download/team-2026.12.27-r2/Sim3D-Portable.zip) | 全部解压，用 Edge 或 Chrome 打开 sim_3d.html，不需要开发板、训练数据或编译器 |
| 要改代码 | 按下方命令克隆 | 先跑接线和回归测试，再改一处，比较同一场景 |
| 有样机 | [四板固件包](https://github.com/Gnt191612/Kitps_E84_AI_TOBO1_PSOC_Edge_E84_AI/releases/download/team-2026.12.27-r2/Firmware-20261227-r2.zip) 和 [接线表](WIRING.md) | 先核对板型、供电、跳线和镜像；不要直接七轴带载启动 |

## 第一轮仿真

1. 打开“实时仿真”，选“绕装置一圈”。先保持“原控制”。观察背景学习、雷达候选、84E 识别、ESP32 锁定和接力，等场景跑完。没有外接设备也可以运行。
2. 在“仿真 → 双 UBEC · 实时供电”观察 A 组最低端压、峰值电流和队列。A 组是两台 ESP32 的四根跟踪轴，B 组是雷达和 84E 的三根轴，七路脉冲均由 H7 经 PCA9685 输出。
3. 切到“H7 固件错峰（试验）”重跑。上电命令应出现排队，随后消退。“错峰＋短停保护”是可见模拟电压和位置的模型，不等于实机算法。浏览器若记住了旧参数，请先选典型预设。
4. 换到“两人闯入”，同时观察两台跟踪板的目标。仅看“至少跟住一人”的覆盖率可能漏掉第二人，比较 [按人统计的实验数据](tools/sim_wasm/h7_motion_trials.csv)。

## 取得源码

在短路径下使用 Git 克隆，避免 Windows 工具链路径过长。GitHub 的 Source code ZIP 不包含相机子模块内容。以下命令在 PowerShell 中执行：

```powershell
git clone --depth 1 --recurse-submodules https://github.com/Gnt191612/Kitps_E84_AI_TOBO1_PSOC_Edge_E84_AI.git tracker
cd tracker
git submodule status
cd Kitps_E84_AI_TOBO1_PSOC_Edge_E84_AI\code
```

相机驱动应显示 `202df95` 开头的版本。已有仓库若前面是减号，先在仓库根目录执行 `git submodule update --init --recursive`。要复现本次发布，可在克隆命令中加 `--branch team-2026.12.27-r2`。后续命令均从本文件所在的 code 目录执行。

## 无硬件验收

准备 Python 3、Node.js 和 GCC（Windows 可用 MinGW）。以下步骤不需要安装各板 SDK，也不需要下载照片。

```powershell
python -B -X utf8 tools/check_sim_wiring.py
python -B tools/sim_wasm/build_firmware.py --check
python -B tools/sim_wasm/build_lab.py --check
powershell -NoProfile -ExecutionPolicy Bypass -File tests/run_tests.ps1
node tools/sim_wasm/test_live_sim.js
```

本版预期：接线校验通过，两个固件一致性检查退出码为 0，C 测试末行 `ALL TESTS PASSED`，三维测试通过 510 项。Linux/macOS 将 PowerShell 测试行换成 `sh tests/run_tests.sh`。缺少 Python 命令时按本机环境使用 python3。

改 H7 后若内嵌固件不一致，按 [仿真构建说明](tools/sim_wasm/README.md) 配置 wasi-sdk，依次运行 `python -B tools/sim_wasm/build_firmware.py` 和 `python -B tools/sim_wasm/build_lab.py`，不要手改生成的 JS。只查看结果用 [主实验](tools/sim_wasm/h7_motion_trials.csv) 和 [压力测试](tools/sim_wasm/h7_motion_stress.csv)；按 [复现命令](FIRMWARE.md#复现) 重新生成时会覆盖这两份 CSV。

## 代码分工

| 问题 | 从这里读 | 改完检查 |
|---|---|---|
| 雷达漏检、静物误报 | [雷达处理](STM32H7/Radar/radar_process.c) | 空房间、正常走路闯入 |
| 84E 识别和回传 | [CM55 通信](../Workspace/PSOC_Edge_Machine_Learning_DEEPCRAFT_Deploy_Vision/proj_cm55/source/h7_link.c)、[模型说明](../Workspace/PSOC_Edge_Machine_Learning_DEEPCRAFT_Deploy_Vision/model_human/README.md) | 请求与目标编号匹配、超时释放，实物还要验证 OV7675 出图 |
| 跟踪和复锁 | [跟踪器](ESP32_ov2640/tracking/tracker.c)、[闭环](ESP32_ov2640/tracking/closed_loop.c) | 两人闯入、遮挡、复锁时间 |
| 任务冲突、接力、归位 | [H7 调度器](STM32H7/Core/scheduler.c)、[云台](STM32H7/Drivers/gimbal.c) | 84E 空闲保持、ESP32 释放归位、停止后归位 |
| 掉压和动作延迟 | [脉宽输出](STM32H7/Drivers/servo_out.c)、[供电模型](tools/sim_3d/ubec.js) | 同种子比较端压、等待、失跟和接力，不只比较平均值 |

## 实机交接

按[实物验收清单](ACCEPTANCE.md)分板、分轴登记。改造选型、已构建和实测通过是三种不同状态。

按 [构建说明](../../README.md#构建) 分板编译，不把旧的 build_all 脚本当作三平台完整构建。固件包解压后在 firmware 目录按 SHA256SUMS.txt 检查文件。H7 选择 H7-default 或 H7-guard 之一，ESP32 两板使用相同固件、由 GPIO14 区分；84E 使用官方多核工程，Flash Loader 需自行从官方 BSP 获取。详见 [固件选择](FIRMWARE.md)。

先核对 [云台试装记录](../../云台试装核对.md) 和 [接线表](WIRING.md)，通过前置检查后再按 [演示手册第一节](DEMO.md) 分板检查。记录相机画面是否正常、识别结果、实际轴方向、端压和复位日志。软件 STOP 不是断电。未完成供电和机械端点验收时不要做整机带载测试。

主实验单人种子 3、压力绕行种子 17 已纳入回归。请用 R2 版仿真和固件；另有扩展种子 23、34 用于检查微调间隔和端压。将改动放在自己的分支，PR 写清基准提交、场景、种子、参数、预期和实际结果，区分模拟与实测。**禁止上传训练照片，包括截图、压缩包及转换后的像素数据。** 只分享脱敏日志和数值指标。提交前用 `git diff --cached --name-only` 检查文件清单。
