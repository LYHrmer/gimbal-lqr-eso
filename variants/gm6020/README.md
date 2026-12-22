# GM6020 · 电流控制版本

[项目首页](../../README.md) · [参数辨识](#参数辨识入口) · [文档导航](../../docs/README.md) · [DM4310 版本](../dm4310/README.md)

本版将公共 C 内核的力矩输出换算为 GM6020 电流命令。Yaw、Pitch 各用独立实例；手瞄和自瞄在上层生成参考后接入同一控制器。

研究命令延迟时，可在主机仿真中选择 [yaw_delay_simulation_config.h](yaw_delay_simulation_config.h) 的 `gm6020_yaw_delay_simulation_config()`。它只调整 Yaw 的反馈、积分和 ESO 参数。[频域和非线性对照](../../docs/yaw_frequency_response.md)保留了 500 Hz 反馈、长延迟和低惯量测试。默认 Yaw 与 Pitch 配置未变。

| 项目 | 本版约定 |
| --- | --- |
| 命令通道 | 官方 v1.4 手册中的转矩电流控制，`I = τ / Kt` |
| 协议前提 | 电机固件 `≥1.0.11.2`，通过 RoboMaster Assistant `≥2.7` 开启电流环 |
| 电流组帧 | 电机 1–4：`0x1FE`；电机 5–7：`0x2FE` |
| 静态库 | `build/libgimbal_gm6020.a` |

适配器要求上层显式确认实物已开启电流模式，写入确认标志本身不会配置电机。传统 `0x1FF/0x2FF` 是电压帧；本库不自动降级到电压模式，也不直接把 N·m 缩放为电压指令。

## 需要移植哪些文件

可使用目标 STM32 工具链编译的静态库，也可按所需功能将以下 C 文件与头文件加入原工程；电脑端构建的库不能直接链接到固件。

| 功能 | 源码 | 接口 |
| --- | --- | --- |
| 实时控制内核，必选 | [yaw_controller.c](../../src/yaw_controller.c) | [yaw_controller.h](../../include/yaw_controller.h) |
| 电流协议适配，必选 | [gm6020.c](../../src/gm6020.c) | [gm6020.h](../../include/gm6020.h) |
| Pitch 重力与关节边界，可选 | [gimbal_controller.c](../../src/gimbal_controller.c) | [gimbal_controller.h](../../include/gimbal_controller.h) |
| 最近等价圈方向参考，可选 | [gimbal_coordinates.c](../../src/gimbal_coordinates.c) | [gimbal_coordinates.h](../../include/gimbal_coordinates.h) |

已有 STM32 任务与 CAN 驱动可继续使用；[Yaw/Pitch 周期薄层](../../examples/stm32/gimbal_periodic.c) 提供回调对接示例。构建与周期接口见 [STM32 接入说明](../../docs/stm32_integration.md)。

## 接入顺序

1. **确认驱动配置。** 核对固件、电流模式、CAN ID、转矩常数与应用限额，并由上层管理使能、失能和通信看门狗。
2. **准备每轴输入。** 将反馈编码器 0–8191 与 rpm 转换为连续输出轴 rad / rad·s⁻¹，传入源数据年龄和一致参考；Pitch 另需机械关节姿态与重力倾角。
3. **计算并转换力矩。** 仅在上层允许驱动且周期状态为 `YAW_OK` 或 `YAW_WARMUP` 时，逐轴调用 `gm6020_torque_to_word()`，成功后将有效电流命令交给该组 CAN 帧的统一所有者。
4. **集中发送完整组帧。** 收集同组全部电机命令后调用 `gm6020_pack_current_group()`；5–7 组的第四槽位显式保留为零。单轴周期不能清零其他电机槽位后独自发送。
5. **处理停止与恢复。** 故障进入上层停止/失能流程，原因消除后显式复位；协议适配器不自动发送帧或使能电机。

电流命令 `±16384` 对应 `±3 A`，官方转矩常数参考为 `0.741 N·m/A`。**协议范围不等于允许连续工作电流。** 实际转矩电流反馈先保留原始整数，确认本固件的反馈比例后再换算，不能直接套用命令比例。完整协议、版本与单位说明见 [GM6020 接入说明](../../docs/gm6020_integration.md)。

## 参数辨识入口

按 [GM6020 辨识步骤](../../docs/gm6020_identification.md) 先解决电流标度，再建立每轴模型：

1. **确认模式与两套比例。** 核对实物电流模式、命令比例和转矩常数；反馈 `current_raw` 的 A/count 比例须单独确认，不能用命令比例代替。
2. **记录原码和完整发送过程。** 保存编码器、rpm、电流原码、温度，以及完整组帧、控制器实际采用参考和各自时间。未校准时保留 `current_raw`，不生成“实测电流/力矩”；发送受理仅支持命令代理模型。
3. **逐轴拟合并独立验证。** 在稳定受限外环中先做双向多速度，再做小幅动态实验；Pitch 另分离重力与机械零位。标度未知时报告有效模型，候选参数须用独立运行和闭环对照验证。

专项页说明已有接口及待实现的采集/拟合环节。在线 RLS 仍是默认关闭的旁路实验，不自动采用参数或修改控制增益。

## 仿真配置与结果

| 轴 | JSON 参数来源 | 生成的 C 参数示例 |
| --- | --- | --- |
| Yaw | [gm6020_current.json](../../profiles/gm6020_current.json) | [simulation_config.h](simulation_config.h) |
| Pitch | [gm6020_current_pitch.json](../../profiles/gm6020_current_pitch.json) | [pitch_simulation_config.h](pitch_simulation_config.h) |

**两份配置都标为 `simulation_only`。** `gm6020_simulation_config()` 及 Pitch 参数仅用于所声明的仿真负载；上机需重新辨识惯量、阻尼与延迟。仿真单独设置 1.62 A / 1.2 N·m 上限，不构成真实散热条件下的连续运行保证。

| 验证组 | 对照方式 | 平均配对位置 RMSE 变化 |
| --- | --- | --- |
| Yaw：2 Hz、±5° | 新版慢积分配置，对原 Ki=0 基准 | 降低 **33.68%**，5/5 改善 |
| Yaw：相同工况，额外对照 | 新版，对相同积分参数的原版 | **增加 4.00%**，未证明内核精度优势 |
| Pitch：中心 +20°、1 Hz、±5° | 新版重力开启，对同 Ki 原版 | 降低 **2.94%**，4/5 改善 |

**Yaw 主收益包含积分配置变化。** 当前采用慢积分 `Ki=2Kp`、积分上限 0.2 N·m、回算速率 2 s⁻¹，并关闭速度误差滤波；33.68% 不能归因于新内核本身，详见 [Yaw 验收报告](../../docs/validation_report.md)。

**Pitch 总验收仍为 `false`。** 上表为预定留出组；开发组只有 1/3 改善，未通过预定门槛。CI 完整重跑实验并保留该失败，CI 通过不等于所有分组性能通过。长延迟、高重力等退化也保留在 [Pitch 完整验证](../../docs/pitch_validation.md) 中，尚无本项目的电机实测。

## Pitch 与多轴使用

Pitch 的重力角与机械编码器零点需要分别标定；重力前馈必须在总力矩限幅和抗饱和之前加入，不能追加到已限制的电流命令后，详见 [Pitch 接入](../../docs/pitch_integration.md)。Warmup 和故障零力矩不提供重力保持，物理保持措施由整车实现。

大 Yaw、小 Yaw、Pitch 可各分配一个实例，上层负责参考分配与耦合负载；不能把同一末端世界误差直接发给两个串联关节。三个独立实例的软件支持不代表已实现大小 Yaw 协调或验证三轴闭环，见 [多轴接入边界](../../docs/multiaxis_integration.md)。
