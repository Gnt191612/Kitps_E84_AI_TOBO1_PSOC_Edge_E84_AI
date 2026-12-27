# 四板固件说明（2026-12-27）

本次为构建与仿真验证，未烧录、未完成实机上电验收。请先核对仓库的 WIRING.md、供电以及各轴标定。不要使用历史目录中的同名镜像混搭。

| 位置 | 本次交付目录 | 说明 |
|---|---|---|
| H7 主控 | H7-default | 默认原控制，STM32H7_RadarMaster.hex；未启用 A 组排队 |
| H7 对照试验 | H7-guard | 与默认版二选一，非量产或安全保护版本 |
| 两块 ESP32-S3 N16R8 + OV2640 | ESP32 | 共用 C 固件，GPIO14 区分角色。按 flash_args 配套使用引导程序、分区表和应用，勿将应用镜像当完整镜像 |
| KIT_PSE84_AI + OV7675 | E84 | 官方 CM33 安全核、非安全核及 CM55 合并的 app_combined.hex，CAM_DVP；烧录器仍需匹配的 Flash Loader。不可烧录 PSE84E_Project |

工具链：Arm GNU 13.2.1、ESP-IDF 5.3.2、ModusToolbox 3.8。ESP32 修正 UART 组件依赖，未改变通信协议、模型及 A/B 角色；未切换可选 Rust 工程或升级第三方 SDK。

## H7 实验边界

在 STM32H7 目录使用独立构建目录：`cmake -S . -B build-guard -G Ninja -DSERVO_A_GUARD=ON`，随后 `cmake --build build-guard`。默认版使用另一目录并设为 OFF。工具链路径按仓库 README 设置。

仅 PCA9685 的 CH1 至 CH4 排队。相同通道保留最新目标，撤回时取消；优先等待最久的通道。启动、断线重发或距本轴上次成功写入满 50 ms 时，要求距离上一次 A 组成功写入至少 20 ms，否则至少 10 ms。雷达和 84E 不参与。等待期间不把未写出的云台指令当成已经到位。

这是指令时间估计，不读取电流、端压或轴位置。PCA9685 的实际 PWM 边沿、舵机启动电流和软件写入时刻并不等价。模型首次收到脉冲时假设轴已在目标位置，不能用这组数据证明上电归中负载安全。STOP 仍为软件归位，不是硬件断电。

## 复现

在 tools/sim_wasm 目录执行：

```sh
python build_firmware.py --check
node test_live_sim.js
node motion_report.js --h7 --csv
node motion_report.js --h7 --stress --csv
```

主实验 60 组、压力实验 30 组，每组对比默认与试验策略。试验策略最低端压约 4.866 V，最长观测排队 72 ms。主实验单人种子 3、压力绕行种子 17 相对默认版出现跟踪退化，未通过严格无退化要求。数据见 h7_motion_trials.csv 和 h7_motion_stress.csv。浏览器选择“H7 固件错峰（试验）”，该模式下模型的间隔、预测下限、加减速滑块不调整固件参数。
