<p align="center">
  <img src="docs/assets/project-banner.svg" alt="LQR + ESO：面向 STM32 的双轴云台控制，支持 GM6020 与 DM4310" width="100%">
</p>

# LQR + ESO 双轴云台

面向 STM32 的 RoboMaster 云台控制库，支持 Yaw（偏航）和 Pitch（俯仰）两轴，以及 GM6020 电流模式和 DM4310 MIT 模式。

手瞄、自瞄共用 **C11 控制内核**。Python 负责离线设计，仿真时直接调用同一套 C 代码。整车固件由宿主工程提供。

[![软件测试与 ARM 编译](https://github.com/LYHrmer/gimbal-lqr-eso/actions/workflows/ci.yml/badge.svg)](https://github.com/LYHrmer/gimbal-lqr-eso/actions/workflows/ci.yml) [![C11](https://img.shields.io/badge/C-11-00599C)](include/yaw_controller.h) [![MIT License](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

[快速开始](#先在电脑上跑通) · [实机进展](#实机进展) · [仿真结果](#验证结果怎么读) · [文档导航](docs/README.md)

**第一次复现**，按[快速开始的前三步](docs/quickstart.md)编译控制器，比较三组参数的跟踪误差和换向时间。准备调自己的云台时，再选[辨识与整定](#模型辨识与参数整定)或[进阶实验](#进阶实验选做)。

## 实机进展

**下游 C++ 固件**　2026-10-07，整机使用者确认 GM6020 Pitch 已实际可用。下图来自不同工况的调试记录，不能据此比较控制精度。[整机核查记录](docs/porting_review_20261007.md)

**公开 C11 内核**　已完成软件回归、[合成仿真](#验证结果怎么读)和 Cortex-M4F 编译检查，尚无硬件 A/B 对照报告。

<table>
  <tr>
    <td width="50%" valign="top">
      <strong>Yaw · 角速度反馈与加速度前馈</strong><br>
      <a href="docs/evidence/gm6020_hardware_debug_20261007/yaw_07.png"><img src="docs/evidence/gm6020_hardware_debug_20261007/yaw_07.png" alt="Y07：Yaw 两路角度曲线，Q=diag(600,2)、R=1，无 ESO，有实测角速度反馈和加速度前馈" width="100%"></a><br>
      Q = diag(600, 2)，R = 1，单位 rad。<br>ESO 关闭，实测角速度反馈与加速度前馈开启。
    </td>
    <td width="50%" valign="top">
      <strong>Pitch · LQG + ESO 小幅响应</strong><br>
      <a href="docs/evidence/gm6020_hardware_debug_20261007/pitch_07.png"><img src="docs/evidence/gm6020_hardware_debug_20261007/pitch_07.png" alt="P07：用户标注 LQG + ESO 的 Pitch 小幅参考响应，仍有参考与反馈幅值差" width="100%"></a><br>
      LQG = LQR + Kalman 状态估计。<br>保留参考、反馈和调试时的原始波形。
    </td>
  </tr>
</table>

[查看全部 14 张原图与配置 →](docs/hardware_debug_screenshots_20261007.md) · [在线辨识与实机视频 →](docs/gm6020_pitch_identification_followup.md)

## 项目提供什么

控制结构为 **动力学前馈 + 离散 LQR 反馈 + 残余扰动 ESO + 可选抗饱和积分**。输入参考与反馈，输出总力矩，交由协议层编码。设计与公式见[控制模型](docs/control_design.md)。

| 层次 | 已提供的能力 |
| --- | --- |
| **控制核心** | 静态状态、无动态分配、无 HAL / RTOS 依赖；检查实际周期、数据年龄与异常数值 |
| **Yaw / Pitch** | 连续角度；Pitch 重力与机械行程独立处理，支持宿主自定义重力曲线 |
| **电机与工程接入** | 两种协议适配、CMake 接入入口、STM32 周期示例；宿主保留任务、模式与唯一 CAN 发送者 |
| **离线验证** | Python 调用真实 C 内核，覆盖跟踪、扰动、失配、延迟及故障回归 |
| **可选实验** | 在线 RLS 和 PRBS-ISID 都是独立实验，默认构建不包含这两个模块 |

三轴扩展已有独立实例与角度助手。大 Yaw → 小 Yaw → Pitch 协调层及三轴耦合闭环仍待实现，见[多轴说明](docs/multiaxis_integration.md)。

### GM6020 Yaw 在命令延迟下的表现

[频域分析与联合整定](docs/yaw_frequency_response.md)比较了纯状态反馈、默认控制器、只降低 ESO 补偿和联合调参四种配置。计入慢积分与 ESO 后，标称 1 ms 命令延迟下的相位裕度从默认配置的 44.84° 提高到联合整定的 53.38°。

在 5 个新留出种子的合成仿真中，联合整定相对默认配置的平均配对 RMSE 在主工况增加 0.08%，在 10 ms 命令延迟下降低 67.69%。轻载叠加 10 ms 延迟的局部相位裕度仍只有 6.04°。[可选仿真参数](variants/gm6020/yaw_delay_simulation_config.h)独立提供，默认配置和下方原版对照保持不变。

<details>
<summary>历次复核与实验记录</summary>

- [2026-10-16 · 算法与代码复核](docs/algorithm_review_20261016.md) 记录了 60 次 Yaw 反馈时序试验中 500 Hz 反馈下的退化工况、首个故障原因被覆盖的问题及其修复，以及一项未采用的数值优化方案。
- [2026-10-17 · 两轴反馈时序与 Pitch 诊断](docs/feedback_review_20261017.md) 包括 240 次两轴异步采样、传输抖动与丢帧试验，以及 78 次 GM Pitch 消融。源时刻 ESO 方案在部分工况下表现退步，正式参数保持不变。
- [协议约束下的 Pitch 参数实验](experimental/pitch_eso/README.md) 核对了 GM6020 原生 CAN 的角度与转速量化、同帧时序及 JSON 与 C 解码器的一致性。189 次固定网格试验中没有候选通过筛选，原参数和验收结论保持不变。

</details>

## 选择电机

两种电机使用相同控制核心，区别在参数与力矩编码。先确认自己的驱动模式，再进入对应说明。

| | [DM4310 MIT 版 →](variants/dm4310/README.md) | [GM6020 电流版 →](variants/gm6020/README.md) |
| --- | --- | --- |
| 命令方式 | MIT 纯力矩，`Kp=Kd=0` | 已确认开启的电流模式 |
| 协议适配 | [dm_mit.c](src/dm_mit.c) | [gm6020.c](src/gm6020.c) |
| 必须核对 | 实际 `PMAX / VMAX / TMAX`、设备 ID 和应用力矩上限 | 固件与电流环配置、分组与槽位；使用 `0x1FE / 0x2FE` |
| 参数示例 | [Yaw](variants/dm4310/simulation_config.h) · [Pitch](variants/dm4310/pitch_simulation_config.h) | [Yaw](variants/gm6020/simulation_config.h) · [Pitch](variants/gm6020/pitch_simulation_config.h) |

DM4310 当前实现 MIT 通道，未实现一拖四模式。GM6020 传统电压帧 `0x1FF / 0x2FF` 与这里的电流接口不同；详细版本要求见 [GM6020 接入说明](docs/gm6020_integration.md)。所有示例配置均为 **`simulation_only`**，不能直接视作上机参数。

## 先在电脑上跑通

以下为 Linux 主机测试，只需 C 编译器、CMake ≥ 3.16 和数学库；不需要电机、CAN 设备或 Python。

```bash
git clone https://github.com/LYHrmer/gimbal-lqr-eso.git
cd gimbal-lqr-eso
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
(cd build && ctest --output-on-failure)
```

预期 **7 个 CTest 全部通过**。这一步生成的是主机测试程序和库；STM32 目标编译需要对应的 ARM 工具链。

接下来用 Python 3.10 或更高版本运行标称仿真。

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python sim/tune_yaw_tracking.py --output build/yaw-tracking.json
```

默认运行原配置和两组已发布参数，检查闭环极点并测量实际 C 内核的响应。终端会打印新报告路径，重复运行自动编号。

## 模型辨识与参数整定

**连续跟踪看角度误差，快速换向看多久能稳住。** 在 DM4310 Yaw 的标称仿真中，联合调整 LQR 和 ESO 后，跟踪误差降低了 31%，换向恢复时间从 121 ms 缩短到 72 ms。另一组跟踪误差更小，换向却用了 153 ms。

| 手头有什么 | 从这里开始 |
| --- | --- |
| 只有电脑 | [DM4310 Yaw 标称对照](docs/yaw_tracking.md)，比较跟踪、超调和力矩 |
| 有 CSV 或 SYSI 记录 | [回放一条记录](docs/gimbal_log_review.md)，观察命令反向、电机回读和轴速度过零的时间 |
| 已知惯量和阻尼 | [计算 LQR 增益](docs/simulation.md)，用自己的 `J/B/dt` 求反馈增益和闭环极点 |
| 准备采集数据 | [选择激励幅值和频带](docs/system_identification.md#幅值与频带)，按下表选电机接口 |
| 想从力矩日志推到反馈增益 | [三仓 Yaw 实验](docs/system_identification.md#yaw-轴合成闭环实验)，辨识惯量和阻尼，求解离散 LQR，再用 C 内核复现 801 拍轨迹 |

### 按电机选择采集方式

| 辨识文档与数据模板 | 数据与标度重点 |
| --- | --- |
| [GM6020 电流模式](docs/gm6020_identification.md)<br>[Rudder 数据模板](examples/gm6020_rudder_template/README.md) | 电流反馈原码；先核准反馈比例和转矩常数，命令比例不能直接代用 |
| [DM4310 MIT 模式](docs/dm4310_identification.md)<br>[MIT 数据模板](examples/dm4310_identification_template/README.md) | 位置/速度/转矩回读；先核准 PMAX/VMAX/TMAX，转矩回读不等于轴端实测 |

两条路径都按 **核准信号与标度 → Yaw/Pitch 分步辨识 → 独立验证 → 整定控制器** 进行。Rudder 模板专门对应已核对的两轴 GM6020 工程；其他宿主需重新映射取样点。模板的字段来源见 [实机数据留存](docs/test_data_recording.md)。

### 进阶实验（选做）

| 想解决的问题 | 选做内容 |
| --- | --- |
| 换一条轨迹，时序模型还准吗？ | [多条日志交叉验证](docs/gimbal_log_review.md#用不同动作交叉验证)，比较纯延迟与一阶惯性 |
| 怎样从头选 LQR 和 ESO 参数？ | [完整搜索](docs/yaw_tracking.md#重新选参选做)，加 `--full` 复算 72 组参数、频域裕度和多负载表现 |
| 提高带宽后还有多少裕度？ | [频域分析](docs/gimbal_log_review.md#3-固定增益观察延迟的影响)，在 `tools/tune_lqr.py` 加 `--margins` |
| 换向抖动和传动、时序有关吗？ | [延迟、弹性、齿隙与振动对照](docs/gimbal_log_review.md#4-用实际-c-控制器做合成压力测试) |

也可以在台架上比较两种辨识方法。

- [PRBS-ISID](experimental/prbs_isid/README.md) 用 C11 完成激励和辨识。主机程序默认显示拟合值与复核摘要，加 `--details` 查看各频点和传感器对照。
- [在线 RLS](experimental/online_rls/README.md) 由 C 估计器递推候选参数，Python 负责数据窗口和激励判断。[数值验证与反例](results/online_rls/README.md) 记录了噪声、时序错位和标度错误造成的偏差。

从动力学参数到前馈、LQR 和 ESO 的分工，见[辨识与整定总览](docs/system_identification.md)。

## 接入 STM32

在现有 C/C++ 固件目标创建后，添加两行 CMake 即可引入控制源码：

```cmake
include("${CMAKE_CURRENT_SOURCE_DIR}/third_party/gimbal-lqr-eso/cmake/GimbalController.cmake")
gimbal_add_to_target(your_firmware_target GM6020)
```

DM4310 将第二个参数替换为 `DM4310`。完整接入顺序、自定义重力曲线及模式切换见[移植指南](docs/firmware_porting.md)；周期与回调定义见 [STM32 接口](docs/stm32_integration.md)。

**接入加速度前馈：** 将目标加速度写入 `YawReference.acceleration_rad_s2`，核心已包含 `Jαr`。新增[接线与开关对照指南](docs/acceleration_feedforward.md)，覆盖前馈限幅、ESO 输入历史和轴间隔离；依据见 [10 月 16 日整机快照核查](docs/porting_review_20261016.md)。

```mermaid
flowchart LR
    R["宿主参考与坐标"] --> C["前馈 + LQR + ESO"]
    F["反馈 / 时间 / Pitch 负载"] --> C
    C --> L["总力矩 / 变化率限制"]
    L --> E["电机协议编码"]
    E --> H["宿主 CAN 与驱动管理"]
```

统一使用 **rad、rad/s、rad/s²、N·m、s**。首次有效周期输出零，故障锁存后需显式复位；零力矩不能代替 Pitch 的机械保持。编译须保留有限数检查，禁止 `-ffinite-math-only / -ffast-math / -Ofast`。详见 [Pitch 接入](docs/pitch_integration.md)和[实机前检查](docs/prehardware_review.md)。

<details>
<summary><strong>源码导览 · 控制核心、协议与周期调用</strong></summary>

| 从哪里读代码 | 作用 |
| --- | --- |
| [yaw_controller.h](include/yaw_controller.h) / [yaw_controller.c](src/yaw_controller.c) | 单轴核心：初始化、周期计算、复位和在线力矩降额 |
| [gimbal_controller.h](include/gimbal_controller.h) / [gimbal_controller.c](src/gimbal_controller.c) | Pitch 重力、机械关节范围与负载历史 |
| [gimbal_coordinates.h](include/gimbal_coordinates.h) | 连续角度与单圈方向目标 |
| [周期示例](examples/stm32/gimbal_periodic.c) / [回调定义](examples/stm32/gimbal_periodic.h) | 反馈快照、实际 dt、力矩提交与停止请求 |
| [DM4310](variants/dm4310/README.md) / [GM6020](variants/gm6020/README.md) | 两种电机的仿真参数与移植文件 |
| [仿真说明](docs/simulation.md) / [tests](tests) | 真实 C 调用、合成被控对象与回归测试 |

沿用宿主现有任务、参考管理和 CAN 调度；分层接入位置见 [RoboMaster 官方例程说明](docs/opensource_integration_notes.md)。

</details>

## 验证结果怎么读

以下是**合成仿真**的留出组结果。“原版”指固定版本的上游 C 实现，“新版”指本仓库的 C 内核。每组有 5 个未参与配置选择的随机种子。

表中的变化率比较位置均方根误差（RMSE）。先按种子分别计算新版相对原版的变化百分比，再对 5 个百分比取平均。

**负值表示误差减小。** “改善”列统计 5 次对照中新版误差更小的次数。两轴的轨迹和基准不同，不能合成一个总体提升率。

### Yaw 的对照条件

两种电机均通过 [2 Hz、±5° 主工况验收](results/performance_acceptance.json)。DM4310 两版均为 Ki=0。

| 电机与对照条件 | 变化率 | 改善 |
| --- | ---: | ---: |
| DM4310，同参数 | **−6.90%** | 5/5 |
| GM6020，原版 Ki=0 | **−33.68%** | 5/5 |
| GM6020，同积分参数 | **+4.00%** | 1/5 |

**为什么 GM6020 有两个结果？** 两次对照中，新版都使用慢积分。与关闭积分的原版相比，误差下降 33.68%，其中包含配置变化的收益。当原版也使用相同的积分参数时，新版误差反而增加 4.00%。[查看两组对照](docs/validation_report.md#gm6020-的收益归因) · [原始数据](results/motor_profiles/metrics.json)

### Pitch 的分组验收

主工况为 1 Hz、±5°，中心角为 +20°。原版与新版使用相同的积分参数 Ki，新版开启重力补偿。

| 电机 | 变化率 | 改善 |
| --- | ---: | ---: |
| DM4310 | **−72.53%** | 5/5 |
| GM6020 | **−2.94%** | 4/5 |

**为什么 CI 可以通过，Pitch 总验收却为 `false`？** DM4310 的开发组和留出组都通过了。GM6020 只有留出组通过，[开发组](docs/pitch_validation.md#gm6020-为什么没有通过总验收)与原版的 3 次对照中仅 1 次改善。

CI 检查两组的实验有效性，但只要求 Pitch 留出组达到性能门槛。总验收则要求两种电机的开发组和留出组都通过。[CI 检查范围](docs/validation_report.md#ci-通过具体表示什么) · [原始数据](results/pitch/metrics.json)

### 验证资料

| 想核对什么 | 证据入口 |
| --- | --- |
| Yaw 的改善、归因与退化工况 | [Yaw 验证报告](docs/validation_report.md) · [两电机曲线与数据](results/motor_profiles/README.md) |
| Pitch 的重力开关对照和未通过项 | [Pitch 验证报告](docs/pitch_validation.md) · [曲线与原始指标](results/pitch/README.md) |
| NaN、降额、异常周期、陈旧反馈 | [原版 / 新版缺陷回归](docs/regression_evidence.md) |
| 参数失配、延迟和数值可信度 | [鲁棒性](docs/robustness.md) · [积分步长核验](docs/integration_convergence.md) |
| 实验模型和参数从哪里来 | [仿真假设](assumptions.md) · [参数来源](docs/parameter_sources.md) |
| 用户独立实现的下游整机固件（非本仓库内核） | [早期整机测试回顾](docs/lqr-leso-testing.md) · [在线辨识与超调跟进 + 实机视频](docs/gm6020_pitch_identification_followup.md) |

早期 7 N·m 挑战条件下的 [原版直接对照](results/upstream_comparison/README.md) 与 [新版 ESO 消融](results/README.md) 单独保留；它们不是两种电机主工况，也不是论坛实验的逐点复现。

## 来源与许可

控制思路参考 Combat 战队的 [LamdaDay/YAW_Auto_Controller](https://github.com/LamdaDay/YAW_Auto_Controller/tree/665c5b4ab1067d6cb63122c120822f27502953e5) 与 [论坛文章](https://bbs.robomaster.com/article/1935544?source=1)。本仓库重新实现控制内核，保留来源归属；差异见 [原代码分析](docs/original_code_review.md)。

新写的源码、文档与合成仿真采用 [MIT License](LICENSE)。固定原版源码由脚本下载到忽略目录，仅用于比较；外部原码与手册不随本仓库重新授权或打包。
