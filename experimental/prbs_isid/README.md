# 板端三阶段系统辨识（PRBS 激励 → 非参数辨识 → 参数辨识）· 实验组件

[项目首页](../../README.md) · [辨识与整定总览](../../docs/system_identification.md) · [在线 RLS 实验](../online_rls/README.md) · [Pitch 在线辨识实机记录](../../docs/gm6020_pitch_identification_followup.md)

这套 C11 代码来自 [STM32F407 + GM6020 云台辨识实验](https://www.bilibili.com/video/BV1Reh16vEYY/)。在闭环保持目标角的同时，给电机叠加一段伪随机二进制序列（PRBS），记录力矩和角速度。按默认配置，一轮激励共 508 个 40 ms 窗口，历时 20.32 s。

一轮数据有两种用法。用积分回归估计转动惯量 $J$、黏性阻尼 $B$ 和常值偏置 $d$，再用 0.40–5.80 Hz 的 8 个频点检查这些参数能否解释各频率上的实际响应。想检查控制回路的交越频率，请看[周期注入日志分析](#周期注入日志分析)。

模块无动态内存和 HAL/RTOS 依赖。生产控制库默认不链接它，激励仅用于调试台架。

## 一轮辨识怎样得到模型

```text
  Stage 1: PRBS 激励设计           Stage 2: 非参数辨识（不设模型先摸底）         Stage 3: 参数辨识与交叉验证
 ┌────────────────────────┐       ┌──────────────────────────────────────┐       ┌─────────────────────────────────────┐
 │ prbs_excitation.h/.c   │       │ nonparametric_id.h/.c                │       │ parametric_isid.h/.c                │
 │ · 7 级反码重复 LFSR    │──────▶│ · 闭环互相关脉冲响应 h_{r->ω}[0..15] │──────▶│ · 40 ms 一窗一拍 ISID 梯形积分      │
 │ · 零直流防漂移         │       │ · 双槽 50% 重叠 Welch-Hann 间接频响  │       │ · 双精度中心化三参发布 (J, B, d)    │
 │ · 动态力矩幅度预算     │       │   G_hat(jw) = S_{r,ω} / S_{r,τ}      │       │ · 四参库仑摩擦 C 参考解             │
 │ · 起停 10 拍线性斜坡   │       │ · 7 段相干度 γ²(ω) + 陀螺/编码器自检 │       │ · 反查 Stage 2 复频响误差 + 6 重门  │
 └────────────────────────┘       └──────────────────────────────────────┘       └─────────────────────────────────────┘
                                                    │
                                                    ▼
                           prbs_isid.h/.c（统一闭环状态机 + 安全限位门控 + Live Watch 摘要）
```

**为什么还要看频响？** 在下方两组合成 Pitch 测试中，只改变库仑摩擦，比较各自的第一轮结果。

| 库仑摩擦 | 三参拟合优度 VAF | 阻尼估计相对真值的偏差 | 复频响误差均值 | 复核结果 |
| --- | ---: | ---: | ---: | --- |
| 0 N·m | 100.00% | +2.19% | 5.75% | `OK` |
| 0.06 N·m | 99.78% | +76.32% | 38.34% | `REVIEW` |

两组的 VAF 都接近 100%。加入摩擦后，三参模型把部分库仑摩擦算进了黏性阻尼。看 CLI 输出的 `error(%)` 列，误差主要集中在 0.4–1 Hz。遇到类似结果，可以先比较不同速度下的阻尼估计，再决定用哪组参数整定。

需要在运行中持续观察参数慢漂时，可另用 [在线 RLS 实验](../online_rls/README.md)。

## 目录结构

| 文件 | 所属阶段 | 用途 |
| --- | --- | --- |
| [include/prbs_excitation.h](include/prbs_excitation.h) / [src/prbs_excitation.c](src/prbs_excitation.c) | **Stage 1：PRBS 激励** | 7 级反码重复 LFSR（ $x^7+x^6+1$，254 拍零直流周期）、动态力矩幅度预算、起停斜坡、均值/RMS 自检 |
| [include/nonparametric_id.h](include/nonparametric_id.h) / [src/nonparametric_id.c](src/nonparametric_id.c) | **Stage 2：非参数辨识** | 零环形缓冲区双槽 50% 重叠 Welch-Hann 间接闭环频响 $\hat{G}(j\omega)=S_{r\omega}/S_{r\tau}$（0.40–5.80 Hz 共 8 频点）、相干度 $\gamma^2_{r\omega}(\omega)$、逆频响粗估 $J/B$、16 阶闭环脉冲响应 $h_{r\to\omega}[l]$、陀螺/编码器自检、参数-非参数复频响交叉比对 |
| [include/parametric_isid.h](include/parametric_isid.h) / [src/parametric_isid.c](src/parametric_isid.c) | **Stage 3：参数辨识** | 积分形式回归方程双精度法方程累加、中心化三参发布解 $(J, B, d, \text{VAF}_3)$ 与四参参考解 $(J, B, C, d, \text{VAF}_4)$ |
| [include/prbs_isid.h](include/prbs_isid.h) / [src/prbs_isid.c](src/prbs_isid.c) | **三阶段统一流水线** | 组合 Stage 1→2→3，管理 Pitch/Yaw 安全限位状态机、40 ms 一窗一拍梯形积分、饱和剔除与 6 重质量门 |
| [tests/test_prbs_isid.c](tests/test_prbs_isid.c) | CTest `prbs_isid` | 9 组测试覆盖三个阶段、闭环联动、重力前馈、摩擦、传感器与频响异常、发布历史及安全门 |
| [examples/host_id_check.c](examples/host_id_check.c) | PC 闭环验证 CLI | 直接编译板端三阶段原码，输出 Stage 1 / Stage 2（8 频点 Bode+相干度表）/ Stage 3 完整报告 |
| [tests/test_prbs_windows.c](tests/test_prbs_windows.c) | CTest `prbs_windows` | 逐拍饱和与共享端点、连续多轮拟合、中止和旧参数防误用 |
| [CMakeLists.txt](CMakeLists.txt) | 构建配置 | 独立构建或从顶层 `-DGIMBAL_BUILD_PRBS_ISID_EXPERIMENT=ON` 启用 |

## 1. 在电脑上先跑通三阶段测试与闭环 CLI

在仓库根目录执行（只需 C11 编译器与 CMake $\ge 3.16$，无需 Python 或硬件）：

```bash
cmake -S experimental/prbs_isid -B build/prbs-isid -DCMAKE_BUILD_TYPE=Release
cmake --build build/prbs-isid --parallel
ctest --test-dir build/prbs-isid --output-on-failure

# PC 三阶段闭环实验：[pitch|yaw] [g_scale] [g_offset_deg] [C_true] [B_true] [J_true]
./build/prbs-isid/host_id_check yaw   1.0 0.0 0.00 0.24 0.038   # 线性 Yaw：Stage 2/3 复频响误差 4.05%
./build/prbs-isid/host_id_check pitch 1.0 0.0 0.00 0.25 0.035   # 线性 Pitch：Stage 2/3 复频响误差 5.75%
./build/prbs-isid/host_id_check pitch 1.0 0.0 0.06 0.25 0.035   # 加入库仑摩擦，首轮复频响误差 38.34%，建议复核
```

以下节选自 Yaw 合成闭环的第一轮输出，真值为 `J=0.038, B=0.24, C=0`。

```text
=== Run 1 (valid=1, fail=0, sat=0%, fit_n=508/508) ===
[Cross-check] OK | published_run=1 | flags=0x00 | model_ready=1
[Stage 1: PRBS Excitation]
  amp=0.7000 N.m | mean=-0.00689 N.m | rms=0.6901 N.m | clocks=508 (2x254, 40 ms/clk)
[Stage 2: Non-parametric ID (Model-Free Pre-check)]
  segments=7 | coherence_mean=0.9951 | peak_lag=0 (0 ms) | gyro_scale=1.005 corr=1.000
  inverse-FRF rough reads: J_frf=0.03779 kg.m^2, B_frf=0.2464 N.m.s/rad
  idx  freq(Hz)   |G_hat|   phase(deg)  coh(g^2)  |G_param|  phase_p(deg)  error(%)
    1     0.40     3.833      -25.23     0.9746      3.794       -21.00       7.42
    5     2.10     1.793      -64.54     0.9998      1.806       -63.60       1.80
    7     4.20     0.980      -75.98     0.9994      0.979       -76.06       0.22
    8     5.80     0.714      -79.33     0.9997      0.719       -79.81       1.03
[Stage 3: Parametric ISID (Double-Precision Centered LS)]
  3-param this run: J=0.037580 (true 0.038000, -1.11%) | B=0.246106 (true 0.240000, +2.54%) | bias=-0.0000 | VAF3=100.00%
  4-param ref     : C_ref=-0.0017 (true 0.0000) | VAF4=100.00%
  Stage 2 vs 3 FRF: complex relative mismatch = 4.05% (8 bins, coh >= 0.50)
```

需要和主工程及 ASan/UBSan 一起验证时：

```bash
cmake -S . -B build-prbs-isid -DCMAKE_BUILD_TYPE=Debug -DYAW_SANITIZERS=ON -DGIMBAL_BUILD_PRBS_ISID_EXPERIMENT=ON
cmake --build build-prbs-isid --parallel
ctest --test-dir build-prbs-isid --output-on-failure
```

## 2. 在台架上采集一轮

### 接入 1 kHz 控制循环

把 `include/*.h` 和 `src/` 下四个 C 文件加入台架工程。用同版头文件重新编译，关闭 `-ffast-math`、`-ffinite-math-only` 和 `-Ofast`，以便检测非有限读数。

1. 先固定基座，核对角度方向、减速比和力矩标度。编码器角换算到关节侧并展开跨圈跳变，陀螺取同一轴的原始角速度。两者方向相同用 `gyro_encoder_sign=1`，相反用 `-1`。基座也在运动时，应先把两路测量转换到同一坐标系。
2. 选定工作角，保持闭环，辨识期间将 LESO 补偿增益置零。确认有足够力矩余量，并按台架设置 `torque_limit_nm` 和激励幅值范围。Pitch 的已知力矩取该姿态的重力矩，Yaw 传 0。
3. 初始化一次。默认 Pitch 配置在 0–18° 范围内、角速度绝对值不超过 0.5 rad/s 且连续满足 200 拍时启动。初始化成功后模块默认使能，下面先关掉，等操作员启动试验时再使能。

```c
PrbsIsidConfig cfg = prbs_isid_default_pitch_config();  // Yaw 用 prbs_isid_default_yaw_config()
if (!prbs_isid_init(&g_id, &cfg)) {
    return;  // 配置不合法
}
prbs_isid_set_enable(&g_id, 0U);
```

在开始试验的事件中调用 `prbs_isid_set_enable(&g_id, 1U)`。运行中只冻结目标角，反馈控制与采样仍逐拍执行。急停、掉线或模式切换由主控优先处理，同时调用 `prbs_isid_abort(&g_id)` 停止本轮激励。

```c
// 每拍先算闭环力矩 tau_lqr，再叠加激励
float cmd = prbs_isid_apply(&g_id, tau_lqr, ins_pitch_deg, pitch_gravity_torque_nm);
int16_t motor_raw = torque_to_can_raw(cmd);
// 经原有电机接口发送 motor_raw，用最终下发值还原等效指令力矩
float torque_nm = can_raw_to_torque(motor_raw);
prbs_isid_update(&g_id, torque_nm, raw_gyro_rad_s, joint_angle_deg, dt_s);
```

`prbs_isid_active(&g_id)` 为 1 表示正在激励。力矩、角速度（rad/s）、关节角（°）用同一控制周期的数据，`dt_s` 用实际经过的秒数。用 Live Watch 连续观察，暂停调试使采样间隔超过默认 10 ms 会中止本轮。

### 也可以单独调用各阶段

下面列出各阶段的核心调用。初始化和清零只做一次，按注释指定的周期累积数据，整轮结束后再求解。

```c
// Stage 1 生成 PRBS
PrbsExcitationConfig pcfg = prbs_excitation_default_config();
PrbsExcitation prbs;
prbs_excitation_init(&prbs, &pcfg, known_gravity_nm);
float u_prbs = prbs_excitation_advance(&prbs); // 每 40 ms 窗口推进一拍

// Stage 2 累积频响和相干度
NonparamId np;
nonparam_id_init(&np, 0.04f, 5.08f);
nonparam_id_push_sample(&np, u_prbs, actual_tau, raw_gyro, dt_s);      // 1 kHz
nonparam_id_push_window(&np, u_prbs, omega_avg, enc_dtheta, omega_int);// 40 ms
nonparam_id_finalize(&np);

// Stage 3 按窗口累积回归数据，整轮结束后拟合并复核频响
ParametricIsid est;
ParametricThreeResult r3;
parametric_isid_reset(&est);
parametric_isid_push(&est, d_omega, int_omega, int_sign, win_t, int_tau); // 每个未饱和窗口
if (parametric_isid_solve_three(&est, 100U, &r3)) {
    NonparamFrfComparison detail;
    float frf_err = nonparam_id_compare_parametric_frf_detail(
        &np, r3.j_kg_m2, r3.b_nm_s_rad, 0.5f, &detail);
}
```

## 3. 看懂本轮结果

**进入 `WAIT` 后先看 `prbs_isid_model_ready(&g_id)`**。返回 1 时，可记录 `j_kg_m2`、`b_nm_s_rad` 和 `bias_nm`，留作离线整定候选。返回 0 时，用 `quality` 决定下一步。

| `quality` | 怎样处理 |
| --- | --- |
| 0 PENDING | 等待采集完成。采集时可观察 `j_live` 和 `b_live` 的变化。 |
| 1 OK | 本轮拟合与复核均通过，记录参数及试验条件。 |
| 2 REVIEW | 拟合通过，查看下表的 `review_flags`，找出需要复测的项目。 |
| 3 REJECTED | 拟合未通过，先查 `fail_reason`。 |
| 4 ABORTED | 本轮中止，检查采样间隔、角度、转速与使能状态。 |

### 拟合没通过，先查采集

`fail_reason` 中 0 表示通过，1 为有效窗口不足或方程奇异，2 为 VAF 偏低，3 和 4 分别为惯量、阻尼越界，5 为平均相干度偏低，6 为饱和窗口过多。默认至少需要 100 个可用窗口，三参 `vaf_percent` 至少 80%，`nonparam_coherence_mean` 至少 0.50。

- **激励是否足够？** 比较 `prbs_amp_nm` 与 `prbs_rms_nm`，看 `prbs_mean_nm` 是否接近零。结合 `stage2_nonparam.coherence[i]` 找到响应弱的频点。先查传感器噪声和采样同步，再调整激励幅度。
- **力矩是否顶到限幅？** 看 `sat_windows` 与 `fit_n`。任一拍力矩绝对值达到 `0.98 × torque_limit_nm`，整窗退出回归。梯形积分共用的端点饱和会影响相邻两窗。频响计算保留连续采样。饱和窗占比按未取整值与 `sat_frac_max`（默认 5%）比较，1/508 在 `sat_pct` 上仍显示 0%。频繁饱和时，降低激励幅度并检查驱动器是否另外限流。

### 拟合通过，还要看哪些频点吻合

逐点对比模型 $G(j\omega)=1/(B+j\omega J)$ 与实测频响 $\hat G$。也可对照由逆频响粗估的 `nonparam_j_est` 和 `nonparam_b_est`。`nonparam_peak_lag` 以窗口数表示闭环脉冲响应的峰值位置，包含系统自身动态，不能直接用作命令延迟。

`frf_comparison.error_pct[i]` 记录 $100|G-\hat G|/|\hat G|$。相干度低于 0.50、幅值过小或数据无效的点记为 -1。`frf_comparison.count` 是参与平均的点数，`frf_match_err_pct` 是这些点的算术平均，无法比较时为 -1。

| `review_flags` 可同时置多位 | 默认触发条件 | 建议复查 |
| --- | --- | --- |
| `0x01 FRF_ERROR` | 均值超过 `review_frf_max_pct`（30%） | 对照 `frf_mag[i]` 和 `frf_phase_deg[i]`。低频偏差大时查摩擦，幅值很小时注意相对误差会放大。 |
| `0x02 FRF_COVERAGE` | 无法比较，或有效点少于 `review_min_bins`（4 个） | 查看哪些频点缺失，尤其关注要验证的频段。 |
| `0x04 GYRO_SCALE` | `gyro_scale` 与预期符号相差超过 `review_scale_tol`（0.15） | 核对单位、减速比、方向和安装轴。 |
| `0x08 GYRO_CORR` | `gyro_encoder_sign × gyro_corr` 低于 `review_corr_min`（0.90） | 检查采样时序和基座运动。 |
| `0x10 GYRO_UNAVAILABLE` | 缺少有效陀螺或编码器运动数据 | 确认 `stage2_nonparam.gyro_check_available` 与两路原始信号。 |
| `0x20 INVALID_CONFIG` | 复核配置无效 | 用初始化成功后的 `g_id.config` 复算。 |

`gyro_scale` 是用每窗编码器角增量拟合陀螺积分得到的斜率，`gyro_corr` 是两组增量的归一化内积。两路运动趋势很接近时，比例仍可能偏离。例如陀螺只读到真实值的 80%，相关性仍可接近 1。

### 兼容已有调用

`valid` 沿用原六项拟合判据。`REVIEW` 也会写入三参字段，所以主机 CLI 可能返回 0 并显示 `model_ready=0`。失败或中止时保留上次发布值，`published_run` 记录其轮次，0 表示尚未发布。`run_count` 只计完成的轮次，达到 65535 后停止递增。新一轮采集中 `valid` 可能仍反映上一轮结果。`prbs_isid_model_ready` 还检查当前处于 `WAIT`、`quality=OK`、无复核标记且发布轮次一致。

新增配置字段填 0 时，初始化会采用上述示例值。按同一台架多轮数据确定适用阈值。复核历史汇总可调用 `prbs_isid_review_flags`，缺失的频响误差填 -1，缺失的传感器对照填 `NAN`。原 `nonparam_id_compare_parametric_frf` 仍返回平均误差。

## 4. 用复测结果整定 LQR

1. 同一姿态和负载下重复 2–3 轮，比较各轮的 $J$、$B$。再换工作角或负载，检查偏差是否随工况变化。若 $J$ 稳定、$B$ 随速度大幅变化，结合四参参考值 `coulomb_nm` 和 `vaf_c4_percent` 分析摩擦。力矩换算直接影响参数标度，参见 [GM6020 辨识](../../docs/gm6020_identification.md) 和 [DM4310 辨识](../../docs/dm4310_identification.md)。
2. 选定一组参数后，保留这些数值，用另一轮未参与选择的数据复核。可以把这组 $J$、$B$ 传给 `nonparam_id_compare_parametric_frf_detail`，与另一轮的 `stage2_nonparam` 比较。这样能看出模型换一轮数据后在哪些频率仍然适用。
3. 将选定的 $J$、$B$ 和控制周期传给 [tune_lqr.py](../../tools/tune_lqr.py)。以下使用前面合成 Yaw 的第一轮拟合值，额外假设一拍命令延迟和 2 ms 力矩一阶时间常数。运行需要 NumPy 和 SciPy。

```bash
python3 tools/tune_lqr.py --inertia 0.037580 --damping 0.246106 --dt 0.001 \
  --command-delay-samples 1 --torque-lag-ms 2 --output build/yaw_candidate.json
```

先看输出的 `timing_check`。这个示例的局部状态反馈相位裕度约 59.4°，增益上裕度约 18.7 dB，灵敏度峰值约 1.29。调参时一次只改一个权重。若力矩峰值过高，可试着增大 `--r-torque`，再比较跟踪误差和裕度。加入 ESO、积分或限幅后，用完整闭环重新检查，交越附近的实测结果可用下节方法复核。

## 周期注入日志分析

[analyze_loop_log.py](analyze_loop_log.py) 用于分析**闭环返回比**。Stage 2 的 0.40–5.80 Hz 八个频点用于估计力矩到角速度的对象频响。两者的输入、输出和试验条件不同，不能从 Stage 2 的 Bode 表直接读出控制回路裕度。脚本只分析已有数据，无板端依赖，不发送命令、不改参数。

### 日志约定

同一工作点内固定参考和控制配置。控制器保存本拍自己的受限命令 $u$ 作为下一拍 ESO 的历史输入，独立周期信号 $d$ 在这个分支之后叠加，$v=u+d$ 进入命令延迟和执行器模型。两边在同一时刻、同一单位记录，$v$ 取协议量化前的值。如果 ESO 改用注入后的命令，或启用了实测区间力矩回传，断点已经改变，不可沿用此解释。

CSV 首行和列顺序固定，每行对应一拍。保留独立记录的 $u,d,v$ 三列，不用事后相加替代采集。

```csv
time_s,injection_nm,controller_nm,queue_input_nm,limited,valid
```

- 使用同一时钟、无缺帧的等间隔日志，时间单位为秒，力矩单位为 N·m。每个时间戳相对首拍的累计网格偏差最多为 0.001 拍。采样抖动超出这个范围需要另做时序分析。
- `limited` 在限幅、限斜率、执行器饱和等情形置 1，`valid` 在热启动、故障、测量无效、模式切换等情形置 0。分析段内有任一异常即拒绝整段，不能先删掉异常行再拼接。
- 只取已进入稳态的至少 4 个连续完整周期，不包含末尾相邻周期的首个样本。独立注入信号必须逐周期重复。原板端默认两周期且有起停斜坡，不能直接作为这里的日志。旧版普通跟踪日志也没有这些注入字段。
- `--min-rms-nm` 为每条谱线的 RMS 下限，需按采集链路分辨率和噪声另行确定。逐拍检查 $v=u+d$ 和注入重复性，容差为该下限的十分之一与 10⁻⁶ N·m 中的较小值。

### 从仓库根目录复算

依赖 Python 和 NumPy。以下演示假设已有 1 kHz、每周期 1000 拍的多正弦记录。命令中的数值只举例说明文件格式和计算条件。

```bash
python3 experimental/prbs_isid/analyze_loop_log.py hardware_data/loop.csv \
  --min-rms-nm 1e-6 --output build/loop.json
python3 -m unittest discover -s experimental/prbs_isid/tests -p 'test_*.py'
```

默认检查 5、8、10、11、12、13、14、15、16、18、20、25、30、40、60、80 号 DFT 谱线。用 `--sample-hz`、`--period-samples` 和 `--bins` 指定实际网格，频率为 $f_k=k f_s/N$。例如已有稳态反码重复 PRBS 记录，每周期 254 个时钟，每时钟 40 拍，采样率 1 kHz，则 `--period-samples 10160 --bins 129 131 133 135 137` 覆盖约 12.70–13.48 Hz。半周期反号使偶数谱线缺少激励，具体可用频率取决于信号质量。

对完整周期逐段做 DFT，按 $S_{dx}=\langle D^* X\rangle$ 计算 $L=-S_{du}/S_{dv}$。在 `lines` 下检查每个频点的注入强度和两侧相干度。任一周期的注入 RMS、任一侧与注入相干的响应 RMS 低于下限，或任一侧平方相干度低于 0.8，该频点会标明拒绝原因，幅相留空。相干度只能反映跨周期重复性，同步非线性失真也可能有较高相干度。

`gain_crossover_brackets_hz` 只列出有效谱线间距不超过 2 Hz、增益在 0 dB 两侧且中间没有被拒频点的区间。返回码 0 表示发现这样的区间，1 表示无可判定区间，2 表示输入或计算出错。离散频点可能漏掉尖峰或额外交越，不能据此断言精确 PM、GM、闭环稳定性或硬件验收通过。
