# 四板固件说明（2026-12-27）

本次配套版本为 [team-2026.12.27-r2](https://github.com/Gnt191612/Kitps_E84_AI_TOBO1_PSOC_Edge_E84_AI/releases/tag/team-2026.12.27-r2)。H7 两版和三维仿真均已重建。ESP32、84E 沿用上一版镜像。旧标签 `team-2026.12.27` 不含本次修复。

本次为构建与仿真验证，未烧录、未完成实机上电验收。请先核对仓库的 WIRING.md、供电以及各轴标定。不要使用历史目录中的同名镜像混搭。

| 位置 | 本次交付目录 | 说明 |
|---|---|---|
| H7 主控 | H7-default | 默认原控制，STM32H7_RadarMaster.hex；未启用 A 组排队 |
| H7 对照试验 | H7-guard | 与默认版二选一，非量产或安全保护版本 |
| 两块 ESP32-S3 N16R8 + OV2640 | ESP32 | 共用 C 固件，GPIO14 区分角色。按 flash_args 配套使用引导程序、分区表和应用，勿将应用镜像当完整镜像 |
| KIT_PSE84_AI + OV7675 | E84 | 官方 CM33 安全核、非安全核及 CM55 合并的 app_combined.hex，CAM_DVP；烧录器仍需匹配的 Flash Loader。不可烧录 PSE84E_Project |

工具链：Arm GNU 13.2.1、ESP-IDF 5.3.2、ModusToolbox 3.8。ESP32 修正 UART 组件依赖，未改变通信协议、模型及 A/B 角色；未切换可选 Rust 工程或升级第三方 SDK。

## 2026-12-28 源码交接复核

基于 `db2b7b2` 和本轮 ESP32 默认配置修正，使用 Windows 独立检出目录与已安装的 SDK，不复用原工程 build 目录。以下是复现条件，不是新发布包，也不代表空白电脑已验证联网安装或四板已烧录。

- H7：Arm GNU 14.2.1、CMake 3.20.5、Ninja。默认版和错峰版分目录构建，分别核对缓存中 `SERVO_A_GUARD` 为 OFF 和 ON。若编译器探测报临时文件无权限，先检查工具链及临时目录，勿将配置失败归因于业务代码。
- 两块 ESP32：ESP-IDF 5.3.2，共用 C 固件。相机子模块从本机 Git 库检出锁定版本 `202df95`。首次 `set-target esp32s3` 会重建配置，核对 WebSocket 支持、大应用分区及体积优化与仓库配置一致。编译支持 WebSocket 不代表启用局域网操控端。
- 84E：ModusToolbox 3.8，短路径映射 Workspace。19 个共享库从本机官方依赖仓库按发布标签重新检出，再执行 `make getlibs` 与 `make build`。若工具报告 `missing config value GIT_CONFIG_VALUE_0`，在未注入临时 Git 参数的独立 modus-shell 中重试。核对三个子工程的 HEX 和合并镜像，烧录前另按[根目录说明](../../README.md#kit_pse84_ai)取得官方 Flash Loader。

## H7 实验边界

在 STM32H7 目录使用独立构建目录：`cmake -S . -B build-guard -G Ninja -DSERVO_A_GUARD=ON`，随后 `cmake --build build-guard`。默认版使用另一目录并设为 OFF。工具链路径按仓库 README 设置。

仅 PCA9685 的 CH1 至 CH4 排队。同轴保留最新目标，支持撤回。有积压时优先等待最久的通道；若原队列为空且当下能写入，触发接力的同一次跟踪回调优先写接手板水平轴。雷达和 84E 不参与。

首次写入及驱动重连补发保持 20 ms 间隔。其余情况，上一条成功写入为微调（水平不超过 2 个计数、俯仰不超过 3 个）时允许 5 ms 后再写；否则按本轴距上次写入是否满 50 ms 分别等待 20 ms 或 10 ms。微调档依据模型估计，不是对启动电流的测量。

这是指令时间估计，不读取电流、端压或轴位置。PCA9685 的实际 PWM 边沿、舵机启动电流和软件写入时刻并不等价。模型首次收到脉冲时假设轴已在目标位置，不能用这组数据证明上电归中负载安全。STOP 仍为软件归位，不是硬件断电。

## 复现

在 tools/sim_wasm 目录执行：

```sh
python build_firmware.py --check
node test_live_sim.js
node motion_report.js --h7 --csv
node motion_report.js --h7 --stress --csv
node motion_report.js --h7-extended --csv
```

[主实验](tools/sim_wasm/h7_motion_trials.csv) 60 组、[压力实验](tools/sim_wasm/h7_motion_stress.csv) 30 组和[扩展实验](tools/sim_wasm/h7_motion_extended.csv) 60 组，分别对比默认与试验策略。扩展实验用 25 mΩ、1 A、种子 21 至 40，其中 23、34 用于调整和回归。150 组均未触发跟踪退化判据；试验策略最低端压 4.8612 V，最长排队 62 ms。原 90 组最低端压 4.8646 V，较旧试验版下降约 1.65 mV，仍高于 4.85 V 筛选目标。

| 旧版退化场景 | 失跟次数（旧 → 新） | 跟踪时长 ms（旧 → 新） | 新版最低端压 |
|---|---:|---:|---:|
| 单人种子 3 | 12 → 11 | 54883 → 54923 | 4.9027 V |
| 压力绕行种子 17 | 7 → 5 | 44603 → 44683 | 4.8646 V |

两轮的失跟次数和跟踪时长均恢复至默认控制水平，不代表完全没有失跟。浏览器选择“H7 固件错峰（试验）”，该模式下模型的间隔、预测下限、加减速滑块不调整固件参数。
