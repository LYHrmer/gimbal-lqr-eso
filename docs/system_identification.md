# 模型辨识与参数整定

[项目首页](../README.md) · [文档导航](README.md) · [幅值与频带](#幅值与频带) · [PRBS-ISID 批量辨识](../experimental/prbs_isid/README.md) · [RLS 实验工程](../experimental/online_rls/README.md)

本项目以实际机构的模型指导整定。电机型号相同，不代表惯量、阻尼、延迟或重力负载相同。建议流程为：**校准与采集 → 辨识候选模型 → 独立验证 → 模型族上的整定 → 冻结配置 → STM32 实验**。

## Yaw 轴合成闭环实验

先按[控制课程的复现说明](https://github.com/LYHrmer/control-foundations-lab/tree/main/cases)运行一次三仓实验。[系统辨识课程](https://github.com/LYHrmer/system-identification-zero-to-one/tree/main/cases/yaw_axis)输出惯量、阻尼和两份力矩日志，控制课程输出增益与参考轨迹。本仓库只需要两组文件和主机 C 库即可独立复查。

在本仓库根目录运行，假设兄弟目录中的控制课程已生成 `build/yaw-lab`。

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --target yaw_controller
python3 tools/check_yaw_handoff.py \
  --model ../control-foundations-lab/build/yaw-lab/model \
  --design ../control-foundations-lab/build/yaw-lab/design \
  --output build/yaw-replay
```

[检查脚本](../tools/check_yaw_handoff.py) 核对模型、两份日志与参考轨迹的哈希，再用[本地校验模块](../tools/yaw_evidence.py)检查力矩序列差异和有效激励。脚本从训练日志用 QR 分解重算惯量、阻尼，随后用本仓库的离散模型复算验证误差。直接运行回放时也能发现近似副本、接近静止的记录和重算哈希后与模型不符的训练日志。门槛和反例见[交叉验证说明](https://github.com/LYHrmer/control-foundations-lab/tree/main/cases/yaw_axis/audit)。

[LQR 设计工具](../tools/tune_lqr.py) 独立重算增益及闭环极点。C 核心沿用 DM4310 仿真配置的力矩和变化率限制，只在内存里代入辨识参数和增益，关闭积分、ESO、摩擦补偿与速度误差滤波。第 0 拍预热，随后执行两段方向相反的阶跃。

每步都用 C 输出的受限力矩推进仿真对象，参考轨迹只用于比对。新目录中的 `actual.csv` 记录实际仿真轨迹，`report.json` 分别给出两种实现的最大差异和各段末尾的目标跟踪误差。实验用理想力矩和状态反馈，未经 CAN 编解码，不会生成固件参数或修改电机配置。

## 先按电机选择入口

| 电机与当前模式 | 具体步骤 | 应使用的数据入口 |
| --- | --- | --- |
| **GM6020 · 电流模式** | [6020 怎么辨识](gm6020_identification.md) | [Rudder 两轴日志](test_data_recording.md)：当前工程的电流 raw 未换算为 A/N·m；其他宿主需核对自己的接收路径 |
| **DM4310 · MIT** | [4310 怎么辨识](dm4310_identification.md) | [MIT 事件模板](../examples/dm4310_identification_template/README.md)：使用本库解码字段，转矩回读按估计值处理 |

下文讲两者共用的回归、RLS 和整定原理。两种模板不能仅改电机名称就混用：反馈布局、力矩标度及已实现的采集入口不同。DM4310 一拖四尚无适配器，见 [后续路径](dm4310_identification.md#一拖四与三轴的后续路径)。

## 幅值与频带

### “小幅”指几度以内？

**没有统一的角度上限。** 这里的“小幅”表示系统在工作点附近变化，[局部线性近似](https://www.mathworks.com/help/slcontrol/ug/linearizing-nonlinear-models.html)仍然有效。幅值的单位取决于所说的信号。

- **角度参考**表示期望位置，**角度反馈**表示测得的位置。两者都可以用度（°）或弧度（rad）表示，幅值可能不同。
- 按 [NIST 国际单位制指南](https://www.nist.gov/pml/special-publication-811/nist-guide-si-chapter-4-two-classes-si-units-and-si-prefixes)，**力矩**的单位是 N·m，**电流**的单位是 A。日志中的电流原码还没有换算成安培。

即使力矩幅值相同，频率不同，实际角度的摆幅也可能不同。

### 激励频率上限是带宽的十倍吗？

**没有固定的倍数关系。** 例如，即使已知闭环跟踪带宽小于 10 Hz，也推不出激励范围应为 0–100 Hz。

- **闭环跟踪带宽**描述输出跟随参考信号的能力。对于具有有限、非零直流增益的低通系统，常用[相对直流增益首次下降 3 dB 的频率](https://www.mathworks.com/help/control/ref/dynamicsystem.bandwidth.html)表示带宽。
- **激励频带**描述输入信号包含哪些频率成分。
- **采样率**表示每秒采集的样本数。

### 目标频带和有效频带有何区别？

**目标频带**是希望模型准确描述的频率范围。**有效频带**是模型经验证达到约定精度的频率范围。

例如，报告写“考察目标频带内的幅值和相位”，只说明考察范围。模型在整个频带内是否都足够准确，还要看验证结果。

## 当前实现到哪一步

| 环节 | 已有能力 | 尚未实现 |
| --- | --- | --- |
| 控制与记录接口 | C 控制器暴露力矩分项、状态和限幅标记；STM32 周期示例有来源时间 | 具体板级 CAN/IMU 日志采集、全链路时序对齐 |
| 参数估计 | 独立 C RLS、主机激励判断、合成回归流测试 | 实测 CSV 一键拟合、闭环 IV/PEM、三轴耦合辨识 |
| 离线整定 | `tools/tune_lqr.py` 由 `J/B/dt/Q/R` 计算离散 LQR | 自动选择完整 LQR/ESO/Ki 配置 |
| 参数导出 | 两电机 `simulation_only` JSON → C 参数头 | 带实测标定与验收状态的配置导出 |
| 部署与验证 | 实际 C 仿真、协议适配、ARM 编译 | 本项目电机实测、在线无突变增益切换 |

RLS 位于 `experimental/`，默认不构建、不链接到电机控制库。在线拟合候选参数与在线修改控制器是两个独立环节。

## 1. 先核准力矩、时间和坐标

日志同时保留限幅前输出、最终受限命令、线上编码、可获得的电流/转矩原码，以及各自来源时间。CAN 已发送的命令不自动等于真实轴端力矩。

- DM4310 保持 MIT 纯力矩 `Kp=Kd=0`，核对实物 `PMAX/VMAX/TMAX`。反馈转矩可能是内部估算值，需要声明标定依据。
- GM6020 先确认固件与电流模式；反馈电流原码不能未经确认直接套用命令侧比例，见 [GM6020 接入](gm6020_integration.md)。
- 力矩标度未知时，可先辨识命令到运动的有效模型，但不能同时宣称绝对惯量和力矩增益都已独立确定。
- 延迟与执行器滞后应单独建模或给出不确定范围。互相关峰也包含对象动态影响，不能只凭它断言传感延迟。
- 控制核心的 `applied_torque_nm` 需要前一完整控制区间的平均执行力矩；当前瞬时电流不自动满足该契约，默认 STM32 示例未启用此反馈。

实验次序见 [单轴实验步骤](experiment_plan.md)。[实机数据留存规范与模板](test_data_recording.md) 已核对 Rudder 两轴 GM6020 的实际来源；DM4310 按 [MIT 专项辨识](dm4310_identification.md) 单独核准反馈标度和取样路径。保留缺失、限幅、模式切换和异常标记，禁止用零伪装没有测到的力矩。

## 2. 先拟合少量物理参数

其他轴固定、坐标一致时，可从下面的单轴模型开始：

$$
\tau_a=J\dot\omega+b\omega+f_c\tanh(\omega/v_c)
       +g_c\cos\theta_g+g_s\sin\theta_g+\tau_0.
$$

第一版宜先标定重力与摩擦，再在线拟合 `J/b`。已知项从标签中扣除，用同一积分窗口构造：

$$
\int(\tau_a-\tau_{known})dt=J\Delta\omega+b\Delta\theta.
$$

积分减轻直接差分的噪声问题，但不消除闭环偏差、回归量测量误差或时间错位。窗口过长覆盖完整周期时，`Delta omega` 可能趋近零，反而失去惯量信息；邻接窗口也可能共享带噪声端点。

| 需要分开的量 | 有帮助的实验 | 主要限制 |
| --- | --- | --- |
| Pitch 重力、偏置和摩擦 | 多姿态停留、正反方向接近、缓慢双向扫角 | 窄角度下 cos 项与常量近共线，静摩擦也会影响保持力矩 |
| 阻尼和运动摩擦 | 双向、多速度运行 | 一个方向匀速不能识别完整参数组合 |
| 惯量和动态响应 | 稳定闭环下独立、受限的多频参考或力矩激励 | 激励频段和幅值按机构、电流环、噪声与约束选择 |
| 模型适用范围 | 独立幅值、姿态、载荷与重复实验 | 一个工作点的良好拟合不能证明全工作域有效 |

`v_c` 先固定或离线搜索；同时将其作为未知量会改变线性回归结构。Pitch `g_c/g_s` 可以为负，不能一律套用非负约束。垂直 Yaw、省略重力的假设也需在基座倾斜时重新检查。

## 3. 在线 RLS 的职责和限制

RLS 每次用新回归量与观测更新参数和逆加权信息矩阵 P。`lambda=1` 用于固定参数；小于 1 会降低旧数据权重，同时增加噪声敏感性。遗忘时间必须按有效更新频率解释，不能直接照搬另一个项目的 lambda。

[当前 C 原型](../experimental/online_rls/README.md) 在样本无效、激励不足、异常创新、参数越界或矩阵检查失败时，冻结参数和 P。近期信息统计由主机示例继续推进，避免起始无激励导致永久停止；板级前端仍需实现。

普通 RLS 不自动解决闭环输入与噪声相关的问题。可以将稳定闭环下的独立参考/注入作为工具变量候选，或采用带合理噪声模型的预测误差方法；工具变量本身也必须满足相关性与独立性条件。小残差或小 P 都不是参数正确的充分证据。

ESO 估计剩余扰动，RLS 估计有足够数据支持的模型参数；不能把 ESO 自己的输出当作独立测得的真实负载。停更期间对象仍可能变化，冻结也不意味着旧模型依然准确。

## 4. 把参数送入已有控制器

| 辨识结果 | 当前接口 |
| --- | --- |
| 惯量 | `YawConfig.inertia_kg_m2` |
| 黏性阻尼 | `damping_nm_s_rad` |
| 摩擦幅值与过零平滑 | `coulomb_nm / coulomb_velocity_rad_s` |
| Pitch 重力 | `GimbalConfig.gravity_cos_nm / gravity_sin_nm` |
| 其他已知负载 | `yaw_controller_step_with_load()` 的当前/上一周期负载 |
| 执行器延迟、滞后 | 仿真模型；当前 C 核心没有对应显式补偿器 |

`tools/tune_lqr.py` 对名义模型进行精确 ZOH 和 DARE 求解，也支持 `b=0` 的双积分器。`Q/R` 不由 `J/b` 唯一确定，可按允许误差和力矩尺度归一化后形成候选。

随后在实际 C 仿真中联合考察模型不确定性、延迟、协议量化、噪声、饱和与恢复。ESO 带宽不是越大越好；二状态 LQR 没有联合设计积分，Ki 与抗饱和仍需单独验证。

当前参数在 init 前设置，在线 setter 仅支持力矩限额。第一版建议候选参数经离线验证后，在明确停止控制并准备恢复时换入配置；初始化会清除历史并 warmup 零输出。运行中无突变切换需要另外设计。

## 5. 证明模型和整定确实有用

按完整实验划分辨识、整定验证和最终测试，不能随机打散相邻时序后称独立数据。模型验证同时看自由仿真、一步预测、目标频带幅相和残差，并输出合理的不确定范围。

控制验证比较同一对象、参考、力矩约束和初始条件下的当前配置与候选配置。增加模型替换、增益变化的消融对照；不仅看平均 RMSE，也看最坏误差、力矩波动、饱和、振荡、故障和恢复。参数恢复实验与控制性能实验分别报告。

模型、基线、预处理、门槛和数据划分冻结后才使用最终测试；看过结果继续调参，需要新的一轮独立数据。哈希有助追溯，但不等于盲测保证。[RLS 发布结果](../results/online_rls/README.md) 目前是合成回归数值验证，不能替代本步骤。

## 6. 大 Yaw—小 Yaw—Pitch

按“轴角色、机构/载荷、电机/固件、工作姿态”保存参数，不能只按电机型号分两套。大 Yaw 承载下游机构，小 Yaw 的惯性响应与末端绝对运动有关，而轴承摩擦与相对关节运动有关。

先得到其他轴固定的条件模型，再用父轴运动和独立交叉激励验证耦合。两个 Yaw 始终按固定比例运动会损失可辨识信息。编码器多圈关节角、世界姿态和重力倾角各有用途，详见 [多轴接入](multiaxis_integration.md)。

## 参考工程如何借鉴

- [ENTERPRIZE PowerModule 的 RLS](https://github.com/hkustenterprize/RM2024-PowerModule/blob/23613f8544a44060e91c4fc33b68c9668cfb5f3b/Utils/RLS.hpp)：借鉴物理回归和低维递推；其功率损耗系数不是机械 `J/b`，没有移植其队内源文件。
- [PX4 自动整定状态机](https://github.com/PX4/PX4-Autopilot/blob/09369af53fb38bf214dbd7f454d476ef87a4320d/src/modules/mc_autotune_attitude_control/mc_autotune_attitude_control.cpp)：借鉴辨识、验证、应用和回退的阶段分离；没有采用其激励、阈值或飞行器增益。
- [RoboMaster 官方分层接入](opensource_integration_notes.md)：宿主继续管理传感器、模式和唯一 CAN 发送者，算法通过明确接口接入。
- [递推估计算法说明](https://www.mathworks.com/help/ident/ug/algorithms-for-online-estimation.html) 与 [持续激励不足下的方向遗忘研究](https://arxiv.org/abs/2003.03523)：用于理解遗忘、信息退化和数值实现的条件。
