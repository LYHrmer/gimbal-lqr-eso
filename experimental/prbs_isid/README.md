# 板端三阶段系统辨识（PRBS 激励 → 非参数辨识 → 参数辨识）· 实验组件

[项目首页](../../README.md) · [辨识与整定总览](../../docs/system_identification.md) · [在线 RLS 实验](../online_rls/README.md) · [Pitch 在线辨识实机记录](../../docs/gm6020_pitch_identification_followup.md)

本组件将实机步兵云台（STM32F407 + GM6020）上的**板端 PRBS 在线辨识流程**（见 B 站演示 [BV1Reh16vEYY](https://www.bilibili.com/video/BV1Reh16vEYY/)）脱敏并重构为独立、零动态内存、零 HAL/RTOS 依赖的纯 C11 三阶段封装模块，同时附带 PC 端闭环验证 CLI。

**默认关闭，不链接到 DM4310/GM6020 生产控制库，绝不在比赛固件中默认启用激励。**

检查运行配置在交越频率附近的环路增益，可另用[周期注入日志分析](#周期注入日志分析)。该脚本只在电脑上读取 CSV，保留原来的板端 8 个频点和辨识流程。

## 为什么要按“三阶段”封装？

工程系统辨识最容易踩的坑是“拿到数据直接硬套二阶参数模型，看一个 VAF 就当真”。本目录将整个辨识链路拆成**可独立调用、也可一键串联**的三层纯 C11 模块：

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

> **为什么 Stage 2 非参数辨识不可省？**
> 在含 $0.06\text{ N}\cdot\text{m}$ 库仑摩擦的闭环测试中，Stage 3 线性三参模型的时域拟合优度 `VAF3` 仍高达 `99.79%`，但阻尼 `B` 已被非线性摩擦抬高 `+76%`。此时 Stage 2 非参数频响在高频段（`3.0–5.8 Hz`）与参数模型吻合（证明惯量 `J` 可信，误差仅 `-1.2%`），而在低频段（`0.4–1.0 Hz`）出现明显幅相偏离，使 Stage 2 vs Stage 3 复频响误差从线性对象的 `4.05%` 跳升至 `38.4%`，第一时间暴露未建模低频非线性。

## 与 `experimental/online_rls` 的分工

| 模块 | 算法结构 | 适用场景 |
| --- | --- | --- |
| [`experimental/prbs_isid`](README.md)（本目录） | **Stage 1 反码重复 PRBS + Stage 2 流式 Welch-Hann 频响/相干度/脉冲响应 + Stage 3 双精度中心化 ISID 批量最小二乘** | **台架 20.3 秒一次性完成“激励 → 非参数体检 → 参数辨识 → 频域复核”全流程** |
| [`experimental/online_rls`](../online_rls/README.md) | 纯 C11 float32 Joseph 形式递推最小二乘 + Cholesky 正定检查 | 持续旁路监测慢漂或学习 RLS 数值防护与失配反例 |

## 目录结构

| 文件 | 所属阶段 | 用途 |
| --- | --- | --- |
| [include/prbs_excitation.h](include/prbs_excitation.h) / [src/prbs_excitation.c](src/prbs_excitation.c) | **Stage 1：PRBS 激励** | 7 级反码重复 LFSR（ $x^7+x^6+1$，254 拍零直流周期）、动态力矩幅度预算、起停斜坡、均值/RMS 自检 |
| [include/nonparametric_id.h](include/nonparametric_id.h) / [src/nonparametric_id.c](src/nonparametric_id.c) | **Stage 2：非参数辨识** | 零环形缓冲区双槽 50% 重叠 Welch-Hann 间接闭环频响 $\hat{G}(j\omega)=S_{r\omega}/S_{r\tau}$（0.40–5.80 Hz 共 8 频点）、相干度 $\gamma^2_{r\omega}(\omega)$、逆频响粗估 $J/B$、16 阶闭环脉冲响应 $h_{r\to\omega}[l]$、陀螺/编码器自检、参数-非参数复频响交叉比对 |
| [include/parametric_isid.h](include/parametric_isid.h) / [src/parametric_isid.c](src/parametric_isid.c) | **Stage 3：参数辨识** | 积分形式回归方程双精度法方程累加、中心化三参发布解 $(J, B, d, \text{VAF}_3)$ 与四参参考解 $(J, B, C, d, \text{VAF}_4)$ |
| [include/prbs_isid.h](include/prbs_isid.h) / [src/prbs_isid.c](src/prbs_isid.c) | **三阶段统一流水线** | 组合 Stage 1→2→3，管理 Pitch/Yaw 安全限位状态机、40 ms 一窗一拍梯形积分、饱和剔除与 6 重质量门 |
| [tests/test_prbs_isid.c](tests/test_prbs_isid.c) | 自动化单测 | 7 组 CTest：三阶段各自独立单测 + 闭环三阶段联动 + 重力前馈误差不变性 + 库仑摩擦/陀螺衰减/低相干度拒发 + Yaw 安全门 |
| [examples/host_id_check.c](examples/host_id_check.c) | PC 闭环验证 CLI | 直接编译板端三阶段原码，输出 Stage 1 / Stage 2（8 频点 Bode+相干度表）/ Stage 3 完整报告 |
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
./build/prbs-isid/host_id_check pitch 0.7 0.0 0.06 0.25 0.035   # 重力误差 -30% + 库仑摩擦：J 仅 -1.2%，Stage 2 捕获 38.4% 低频非线性
```

示例输出（Yaw 合成闭环 `J=0.038, B=0.24, C=0`）：

```text
=== Run 1 (valid=1, fail=0, sat=0%, fit_n=508/508) ===
[Stage 1: PRBS Excitation]
  amp=0.7000 N.m | mean=-0.00689 N.m | rms=0.6901 N.m | clocks=508 (2x254, 40 ms/clk)
[Stage 2: Non-parametric ID (Model-Free Pre-check)]
  segments=7 | coherence_mean=0.9951 | peak_lag=0 (0 ms) | gyro_scale=1.005 corr=1.000
  inverse-FRF rough reads: J_frf=0.03779 kg.m^2, B_frf=0.2464 N.m.s/rad
  idx  freq(Hz)   |G_hat|   phase(deg)  coh(g^2)  |G_param|  phase_p(deg)
    1     0.40     3.833      -25.23     0.9746      3.794       -21.00
    5     2.10     1.793      -64.54     0.9998      1.806       -63.60
    7     4.20     0.980      -75.98     0.9994      0.979       -76.06
    8     5.80     0.714      -79.33     0.9997      0.719       -79.81
[Stage 3: Parametric ISID (Double-Precision Centered LS)]
  3-param publish : J=0.037580 (true 0.038000, -1.11%) | B=0.246106 (true 0.240000, +2.54%) | bias=-0.0000 | VAF3=100.00%
  4-param ref     : C_ref=-0.0017 (true 0.0000) | VAF4=100.00%
  Stage 2 vs 3 FRF: complex relative mismatch = 4.05% (coh >= 0.50)
```

需要和主工程及 ASan/UBSan 一起验证时：

```bash
cmake -S . -B build-prbs-isid -DCMAKE_BUILD_TYPE=Debug -DYAW_SANITIZERS=ON -DGIMBAL_BUILD_PRBS_ISID_EXPERIMENT=ON
cmake --build build-prbs-isid --parallel
ctest --test-dir build-prbs-isid --output-on-failure
```

## 2. 两种用法：一键三阶段接入 vs 分阶段独立调用

### 方式 A：接入 STM32 固件一键跑三阶段（推荐）

将 `include/*.h` 与 `src/{prbs_excitation,nonparametric_id,parametric_isid,prbs_isid}.c` 加入台架调试编译目标（比赛固件通过宏完全关闭或移除，确保禁用 `-ffast-math / -ffinite-math-only / -Ofast`）。在 1 kHz 控制周期内按以下顺序调用：

```c
// 初始化（仅执行一次）
PrbsIsidConfig cfg = prbs_isid_default_pitch_config();
prbs_isid_init(&g_id, &cfg);

// 1) 在接收遥控设定值处：辨识运行期锁存目标角
if (prbs_isid_active(&g_id)) {
    return;
}

// 2) Stage 1 注入：在控制器算出名义力矩 tau_lqr 后叠加 PRBS（辨识期须将 LESO 补偿增益置 0！）
float tau_cmd = prbs_isid_apply(&g_id, tau_lqr, ins_pitch_deg, pitch_gravity_torque_nm);
int16_t motor_raw = torque_to_can_raw(tau_cmd);
float actual_torque_nm = can_raw_to_torque(motor_raw);   // 限幅后的实际下发真实力矩

// 3) Stage 2 + Stage 3 同步推进：传入真实力矩、原始未滤波陀螺 (rad/s)、电机编码器角 (deg) 与真实 DWT 步长 dt_s
prbs_isid_update(&g_id, actual_torque_nm, raw_gyro_rad_s, motor_encoder_deg, dt_s);

// 4) 急停、离线或切换至自瞄模式时立即中止
if (gimbal_stop || auto_aim_active) {
    prbs_isid_abort(&g_id);
}
```

### 方式 B：按阶段独立调用（做离线实验或只做频响扫频时）

```c
// Stage 1：独立设计并生成零直流 PRBS
PrbsExcitationConfig pcfg = prbs_excitation_default_config();
PrbsExcitation prbs;
prbs_excitation_init(&prbs, &pcfg, known_gravity_nm);
float u_prbs = prbs_excitation_advance(&prbs); // 每 40 ms 窗口推进一拍

// Stage 2：独立做非参数频响与相干度摸底（不设任何参数模型）
NonparamId np;
nonparam_id_init(&np, 0.04f, 5.08f);
nonparam_id_push_sample(&np, u_prbs, actual_tau, raw_gyro, dt_s);      // 1 kHz
nonparam_id_push_window(&np, u_prbs, omega_avg, enc_dtheta, omega_int);// 40 ms
nonparam_id_finalize(&np);

// Stage 3：独立做双精度中心化 ISID 参数拟合 + 频域复核
ParametricIsid est;
ParametricThreeResult r3;
parametric_isid_reset(&est);
parametric_isid_push(&est, d_omega, int_omega, int_sign, win_t, int_tau);
if (parametric_isid_solve_three(&est, 100U, &r3)) {
    float frf_err = nonparam_id_compare_parametric_frf(&np, r3.j_kg_m2, r3.b_nm_s_rad, 0.5f);
}
```

## 3. Live Watch 观测字段与 6 重质量门失败码

使用 IDE 的 **Live Watch / Live Expressions** 不停核观察 `g_id`（**切勿打断点或暂停**，否则 `dt_s > max_step_s` 会作废本轮）：

| 阶段 | 字段 | 含义与判读 |
| --- | --- | --- |
| **Stage 1** | `g_id.prbs_amp_nm` / `prbs_mean_nm` / `prbs_rms_nm` | 动态力矩预算幅度、实发均值（应接近 0）与有效激励 RMS |
| **Stage 2** | `g_id.nonparam_coherence_mean` / `nonparam_peak_lag` | 8 频点平均相干度 $\gamma^2_{r\omega} \in [0,1]$（默认门限 $\ge 0.50$）与闭环脉冲响应峰值延迟（窗数） |
| **Stage 2** | `g_id.nonparam_j_est` / `nonparam_b_est` | 不经回归、直接由逆频响 $1/\hat{G}(j\omega)=B+j\omega J$ 读出的模型无关 $J/B$ 粗估 |
| **Stage 2** | `g_id.gyro_scale` / `gyro_corr` | 陀螺 vs 编码器一致性自检； $\lvert\alpha\rvert\approx 1, \lvert\text{corr}\rvert\approx 1$ 表示速度通道无衰减 |
| **Stage 2** | `g_id.stage2_nonparam.frf_mag[0..7]` / `frf_phase_deg[0..7]` / `coherence[0..7]` | 0.40–5.80 Hz 共 8 个频点的完整非参数 Bode 数据，可直接导出画图 |
| **Stage 3** | `g_id.j_kg_m2` / `b_nm_s_rad` / `bias_nm` / `vaf_percent` | 通过 6 重质量门后的三参发布值与拟合优度（默认门槛 $\text{VAF}_3 \ge 80\%$） |
| **Stage 3** | `g_id.coulomb_nm` / `vaf_c4_percent` | 四参估计的库仑摩擦 $C$，**仅供参考**（实机四参易因共线性将 $B$ 拟负，不用于发布增益） |
| **交叉验证** | `g_id.frf_match_err_pct` | Stage 3 参数 Bode 与 Stage 2 非参数频响的复相对误差（%）；低值表示线性模型可信，跳升提示低频非线性或未建模谐振 |
| **状态机** | `g_id.valid` / `fail_reason` / `state` / `sat_pct` | `fail_reason`: `0=通过`，`1=窗口不足或奇异`，`2=VAF 低于门限`，`3=J 越界`，`4=B 越界`，`5=Stage 2 相干度低于门限`，`6=饱和窗口超限` |

## 4. 重要边界与安全提醒

- **标度独立性**：本模块假设传入的 `torque_nm` 已按真实物理力矩换算；若电机电流/转矩标度未经独立核准，结果仅代表该输入标度下的有效参数，见 [GM6020 辨识](../../docs/gm6020_identification.md) 与 [DM4310 辨识](../../docs/dm4310_identification.md)。
- **阻尼 $B$ 属弱可辨识量**：库仑摩擦会抬高三参 $B$ 并拉大低频 `frf_match_err_pct`，建议在多个姿态各跑 2–3 轮复测取均，再通过 `tools/tune_lqr.py` 离线整定并做保守闭环验证。
- **比赛固件必须移除或关闭**：运行期间模块会自主锁存目标并注入力矩激励，仅限台架调试使用。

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
