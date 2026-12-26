# 文档导航

[项目首页](../README.md) · [实机记录](#实机记录) · [辨识与整定](#模型辨识与参数整定) · [验证结果](#阅读验证结果)

## 按任务找入口

| 主题 | 相关文档 |
| --- | --- |
| 本地测试 | [快速开始](quickstart.md) · [仿真说明](simulation.md) |
| 控制原理 | [控制模型与 C 实现](control_design.md) · [原代码解读](original_code_review.md) |
| 辨识术语 | [小幅激励与目标频带](system_identification.md#幅值与频带) |
| 模型辨识 | [共用原理](system_identification.md) · [GM6020](gm6020_identification.md) · [DM4310](dm4310_identification.md) |
| 固件接口 | [移植指南](firmware_porting.md) · [周期与回调](stm32_integration.md) |
| 实机记录 | [调试图册](hardware_debug_screenshots_20261007.md) · [实机视频](gm6020_pitch_identification_followup.md#4-视频里看到了什么) |
| 仿真结果 | [Yaw](../README.md#yaw-的对照条件) · [Pitch](../README.md#pitch-的分组验收) · [CI 检查范围](validation_report.md#ci-通过具体表示什么) |

## 实机记录

2026-10-07，整机使用者确认 **GM6020 Pitch 在下游 C++ 固件中已实际可用**。目前公开 C11 内核的验证资料包括[软件测试与合成仿真](#阅读验证结果)，尚无该内核的实机原始日志或硬件 A/B 对照报告。

| 资料 | 收录内容 |
| --- | --- |
| [14 张原始截图](hardware_debug_screenshots_20261007.md) | Yaw 的 Q/R、角速度反馈、加速度前馈，以及 Pitch 的 ESO 与 LQG 记录 |
| [32 秒实机视频](gm6020_pitch_identification_followup.md#4-视频里看到了什么) | Pitch 在线辨识、实际机构与调试读数 |
| [10 月 7 日整机核查](porting_review_20261007.md) | C++17、重力曲线、时序、方向与输出所有权 |
| [10 月 16 日整机核查](porting_review_20261016.md) | 加速度有效路径、轴间积分、输入单位与最终 CAN 命令 |
| [早期测试回顾](lqr-leso-testing.md) | 尚未调定时的参数、旁路、仿真退化与排查过程 |

## 选择电机与协议

- [DM4310 接入](dm4310_integration.md)：MIT 纯力矩通道、实际映射范围、反馈解析与编码失败处理；当前未实现一拖四模式。
- [GM6020 接入](gm6020_integration.md)：电流模式前提、力矩换算、完整 CAN 组帧与反馈比例。
- [参数来源与假设](parameter_sources.md)：区分厂商规格、开源参考值与未实测的负载假设。
- [两电机 Yaw 仿真配置](motor_profiles.md)：参数、协议量化、执行器近似，以及 GM6020 积分配置收益的归因。
- [电机配置协议检查](../tools/check_motor_profiles.py)：原生 CAN 量化与生产 C 解码器一致性，保留 motor-CAN / 外部 IMU 的来源边界。

## 跑通测试与理解控制器

- [快速开始](quickstart.md)：从默认 7 项 CTest 开始，安装 Python 依赖，再按目的复跑实验。
- [仿真与调参](simulation.md)：Python 如何调用真实 C 控制器，如何生成参考与合成被控对象。
- [控制模型与 C 实现](control_design.md)：动力学前馈、离散 LQR、ESO、积分和限幅对应哪些代码。
- [GM6020 Yaw 频域分析与延迟对照](yaw_frequency_response.md)包含环路裕度、灵敏度、参考与噪声通道、C 多正弦注入和独立留出验证。
- [算法与代码复核](algorithm_review_20261016.md)：反馈时序敏感性、首个故障保留，以及未通过完整门槛的数值候选。
- [两轴反馈时序与 GM Pitch 诊断](feedback_review_20261017.md)：异步采样、抖动/丢帧、固定参数消融，以及未采用的源时刻 ESO 候选。
- [协议约束下的 Pitch ESO 参数实验](../experimental/pitch_eso/README.md)：同帧角度/RPM、9 组参数及 7 种工况的固定筛选，合格后才运行新保留组。
- [原代码解读](original_code_review.md)：固定版本上游的控制结构，以及本库各项改动的依据。

## 模型辨识与参数整定

- [标称对照](yaw_tracking.md) 用同一套 C 内核复现三组参数的跟踪和换向。要重新搜索 72 组参数，选做[完整整定](yaw_tracking.md#重新选参选做)。
- [实机日志](gimbal_log_review.md) 从一份 CSV 或 SYSI 记录开始回放。有多次采集时，可选做时序交叉验证或同轨迹对照。

“小幅”描述输入变化的大小，实际摆幅取决于系统响应。[幅值与频带](system_identification.md#幅值与频带) 还区分了激励频带、闭环跟踪带宽和模型的有效频带。

- [辨识与整定](system_identification.md)：力矩标度、时间对齐、惯量/阻尼/摩擦/重力，以及哪些环节已经实现。
- [GM6020 专项辨识](gm6020_identification.md)：电流模式、命令/反馈比例、Yaw/Pitch 实验与 Rudder 数据取样。
- [DM4310 专项辨识](dm4310_identification.md)：MIT 模式的真实反馈、分阶段辨识、最小二乘与一拖四区别。

**两个独立实验均默认关闭。**

- [PRBS-ISID 实验](../experimental/prbs_isid/README.md) 包含 C11 台架模块和电脑端闭环测试程序。文档记录了 20.3 秒实验中 PRBS 激励、非参数分析与 ISID 参数辨识三个阶段。
- [在线 RLS 实验](../experimental/online_rls/README.md) 中的 C 估计器只输出候选参数，Python 负责数据窗口和激励判断。[RLS 合成验证与反例](../results/online_rls/README.md) 包含参数恢复、更新冻结以及噪声、标度和时序错误带来的偏差。

完整实测采集前端、参数采用流程和运行中增益切换尚未实现。参数拟合与闭环性能需要分别验证。

## 接入 STM32 与 RoboMaster 框架

- [实际工程移植步骤](firmware_porting.md)：C++17 宿主的 CMake 接入、自定义重力曲线、模式与辨识边界及信号映射。
- [加速度前馈接入](acceleration_feedforward.md)：目标加速度、实测速度、限幅、ESO 输入历史及可运行的单变量回归。
- [空白移植记录](../examples/porting_record_template.md)：版本、信号映射、实际功能开关与验证结果。
- [STM32 周期接口](stm32_integration.md)：真实 `dt`、一致反馈快照、来源时间、提交回调和故障复位。
- [官方 C 板例程接入位置](opensource_integration_notes.md)：按官方 `19.gimbal_task` 的任务与设备分层定位替换点。
- [其他 RoboMaster 框架核对](rm_framework_porting.md)：已核对框架的接口与实际阅读范围。
- [Yaw / Pitch 接入](pitch_integration.md)：独立轴实例、重力角、机械关节边界与前后周期已知负载。
- [实机前软件检查](prehardware_review.md)：编译选项、Pitch 端点、RLS 异常恢复的失败复现与修复证据，以及仍待硬件验证的项目。
- [单轴实验步骤与记录](experiment_plan.md)：协议核对、负载辨识、逐项开启控制功能和硬件 A/B 测试。
- [实机数据留存与空白模板](test_data_recording.md)：依据 Rudder 原版/移植版逐项核对已有反馈、软件量和取样位置。

三轴方案另见 [多轴参考与连续角](multiaxis_integration.md)。目前已有独立实例状态与角度助手；**大 Yaw → 小 Yaw → Pitch 协调层及三轴耦合闭环尚未实现**。Pitch 的姿态、机械关节角与重力角依据见 [坐标资料](pitch_sources.md)。

## 阅读验证结果

[首页结果表](../README.md#验证结果怎么读)按轴列出了对照条件、位置误差变化和改善次数。

- **GM6020 Yaw 的误差到底是升是降？** 相对关闭积分的原版下降 33.68%，相对使用相同积分参数的原版上升 4.00%。[两组对照的差异](validation_report.md#gm6020-的收益归因)
- **CI 通过是否代表 Pitch 的每组实验都通过验收？** GM6020 Pitch 留出组通过，开发组未通过，Pitch 总验收仍为 `false`。[CI 检查范围与总验收条件](validation_report.md#ci-通过具体表示什么)

### 报告与原始数据

- [Yaw 仿真验证](validation_report.md)：已通过门槛、GM6020 配置收益、退化工况与软件验证范围。
- [Pitch 独立验证](pitch_validation.md)：同 Ki 对照、重力前馈消融、载荷失配及开发/留出组结果。
- [Yaw 性能验收条件](performance_acceptance.md) 列出主工况、开发组与留出组的随机种子，以及预先确定的性能门槛。
- [原版缺陷回归](regression_evidence.md)：异常输入、在线降额、异常周期与陈旧反馈的原版/新版对照。
- [参数敏感性与鲁棒性](robustness.md)：惯量、阻尼、噪声、延迟和执行器限制变化时的收益与退化。
- [局部离散动力学](local_dynamics.md)：解析矩阵、真实 C 的局部线性化与局部不稳定工况。
- [积分步长核验](integration_convergence.md)：Yaw 结果对 RK4 子步数从 4 增至 8 的敏感性。
- [独立检查记录](independent_review.md)：交叉检查与 Claude 辅助分析的范围，以及对应运行证据。

[Yaw 原始指标](../results/motor_profiles/metrics.json) · [Yaw 验收结果](../results/performance_acceptance.json) · [Pitch 原始指标与分组验收结果](../results/pitch/metrics.json)
