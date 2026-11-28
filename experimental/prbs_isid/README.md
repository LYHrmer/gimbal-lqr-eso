# 板端 PRBS + 积分形式批量辨识（PRBS-ISID）· 实验组件

[项目首页](../../README.md) · [辨识与整定总览](../../docs/system_identification.md) · [在线 RLS 实验](../online_rls/README.md) · [Pitch 在线辨识实机记录](../../docs/gm6020_pitch_identification_followup.md)

本组件将实机步兵云台（STM32F407 + GM6020）上的**板端 PRBS 在线辨识模块**（见 B 站演示 [BV1Reh16vEYY](https://www.bilibili.com/video/BV1Reh16vEYY/)）脱敏并重构为独立、零 HAL/RTOS 依赖的纯 C11 模块，同时附带 PC 端闭环验证 harness。

**默认关闭，不链接到 DM4310/GM6020 生产控制库，绝不在比赛固件中默认启用激励。**

## 为什么提供两套辨识实验模块？

| 模块 | 算法结构 | 适用场景 |
| --- | --- | --- |
| [`experimental/prbs_isid`](README.md)（本目录） | **7 级反码重复 PRBS 激励 + 40 ms 一窗一拍 ISID 梯形积分 + 双精度中心化批量最小二乘** | **台架 20.3 秒一次性精确辨识单轴 $J/B$**；自带安全门控、饱和剔除、陀螺/编码器一致性自检与 5 重质量发布门 |
| [`experimental/online_rls`](../online_rls/README.md) | 纯 C11 float32 Joseph 形式递推最小二乘 + Cholesky 正定检查 | 持续旁路监测慢漂或学习 RLS 数值防护与失配反例 |

实机表明：在 508 窗（约 20.3 s）的有限台架试验中，由于 $\int \omega\,dt$ 量级比 $\Delta\omega$ 弱约 70 倍，常规逐拍递推 RLS 在 $B$ 方向收敛太慢；改用窗口累积法方程 + 双精度中心化批量最小二乘后，数值更稳、内存开销极小且可直接在 Cortex Live Watch 观察结果。

## 目录结构

| 文件 | 用途 |
| --- | --- |
| [include/prbs_isid.h](include/prbs_isid.h) | 配置结构体、默认 Pitch/Yaw 参数预设、Live Watch 观测字段与 6 个零依赖 C 接口 |
| [src/prbs_isid.c](src/prbs_isid.c) | 反码重复 7 级 LFSR、一窗一拍 ISID 累加、双精度中心化三参/四参求解、陀螺/编码器自检与安全状态机 |
| [tests/test_prbs_isid.c](tests/test_prbs_isid.c) | 自动化 CTest：参数恢复、重力前馈误差不变性、库仑摩擦影响、陀螺衰减自检、Yaw 越界中止与空档保护 |
| [examples/host_id_check.c](examples/host_id_check.c) | PC 端闭环验证 CLI：无需真实电机，直接编译板端原码量化偏差来源 |
| [CMakeLists.txt](CMakeLists.txt) | 独立构建或从顶层 `-DGIMBAL_BUILD_PRBS_ISID_EXPERIMENT=ON` 启用 |

## 1. 在电脑上先跑通测试与闭环验证

在仓库根目录执行（只需 C11 编译器与 CMake $\ge 3.16$，无需 Python 或硬件）：

```bash
cmake -S experimental/prbs_isid -B build/prbs-isid -DCMAKE_BUILD_TYPE=Release
cmake --build build/prbs-isid --parallel
ctest --test-dir build/prbs-isid --output-on-failure

# PC 闭环实验：参数依次为 [pitch|yaw] [g_scale] [g_offset_deg] [C_true] [B_true] [J_true]
./build/prbs-isid/host_id_check pitch 1.0 0.0 0.00 0.25 0.035
./build/prbs-isid/host_id_check pitch 0.7 0.0 0.06 0.25 0.035   # 重力前馈误差 -30% 对 J/B 几乎无影响
./build/prbs-isid/host_id_check yaw   1.0 0.0 0.00 0.24 0.038
```

需要和主工程及 sanitizers 一起验证时：

```bash
cmake -S . -B build-prbs-isid -DCMAKE_BUILD_TYPE=Debug -DYAW_SANITIZERS=ON -DGIMBAL_BUILD_PRBS_ISID_EXPERIMENT=ON
cmake --build build-prbs-isid --parallel
ctest --test-dir build-prbs-isid --output-on-failure
```

## 2. 接入 STM32 云台固件（C / C++17 通用）

1. 将 `include/prbs_isid.h` 与 `src/prbs_isid.c` 加入你的台架调试编译目标（比赛固件通过宏完全关闭或移除，确保禁用 `-ffast-math / -ffinite-math-only / -Ofast`）。
2. 在全局定义一个 `PrbsIsid g_id;` 实例并在初始化时调用 `prbs_isid_default_pitch_config()` 或 `prbs_isid_default_yaw_config()`，按你的机构限位和力矩上限调整 `start_min_deg / start_max_deg / abort_min_deg / abort_max_deg / torque_limit_nm`。
3. 在 1 kHz 控制周期内按以下顺序调用：

```c
// 初始化（仅执行一次）
PrbsIsidConfig cfg = prbs_isid_default_pitch_config();
prbs_isid_init(&g_id, &cfg);

// 1) 在接收遥控设定值处：辨识运行期锁存目标角
if (prbs_isid_active(&g_id)) {
    return;
}

// 2) 在控制器算出名义力矩 tau_lqr 后叠加 PRBS（辨识期须将 LESO 补偿增益置 0！）
float tau_cmd = prbs_isid_apply(&g_id, tau_lqr, ins_pitch_deg, pitch_gravity_torque_nm);
int16_t motor_raw = torque_to_can_raw(tau_cmd);
float actual_torque_nm = can_raw_to_torque(motor_raw);   // 限幅后的实际下发真实力矩

// 3) 传入真实力矩、未经控制环低通的原始陀螺角速度 (rad/s)、电机编码器角 (deg) 与真实 DWT 步长 dt_s
prbs_isid_update(&g_id, actual_torque_nm, raw_gyro_rad_s, motor_encoder_deg, dt_s);

// 4) 急停、离线或切换至自瞄模式时立即中止
if (gimbal_stop || auto_aim_active) {
    prbs_isid_abort(&g_id);
}
```

## 3. Live Watch 观测字段与质量门失败码

使用 IDE 的 **Live Watch / Live Expressions** 不停核观察 `g_id`（**切勿打断点或暂停**，否则 `dt_s > max_step_s` 会作废本轮）：

| 字段 | 含义与判读 |
| --- | --- |
| `g_id.j_kg_m2` / `g_id.b_nm_s_rad` | 通过 5 重质量门后的三参发布值（未过门保持上次或 0） |
| `g_id.coulomb_nm` | 四参估计的库仑摩擦 $C$，**仅供参考**（实机四参易因共线性将 $B$ 拟负，不用于发布增益） |
| `g_id.bias_nm` | 常值偏置 $d$；Pitch 理论值应近似等于 $-\tau_g(\text{锁存角})$，可用于核对符号与量级 |
| `g_id.vaf_percent` | 三参拟合优度（%），默认发布门槛 $\ge 80\%$ |
| `g_id.gyro_scale` / `g_id.gyro_corr` | 陀螺 vs 编码器一致性自检；$|\alpha|\approx 1, |\text{corr}|\approx 1$ 表示速度通道无衰减 |
| `g_id.state` / `g_id.arm_hold` / `g_id.run_count` | `0=IDLE, 1=RUN, 2=WAIT`；武装进度；完成轮数 |
| `g_id.valid` / `g_id.fail_reason` | `0=通过`，`1=窗口不足或奇异`，`2=VAF 低于门限`，`3=J 越界`，`4=B 越界`，`6=饱和窗口超限` |
| `g_id.enable` | 运行期武装总开关（调试器写 `0` 立即停机；Yaw 模式下 `0 -> 1` 重新武装） |

## 4. 重要边界与安全提醒

- **标度独立性**：本模块假设传入的 `torque_nm` 已按真实物理力矩换算；若电机电流/转矩标度未经独立核准，结果仅代表该输入标度下的有效参数，见 [GM6020 辨识](../../docs/gm6020_identification.md) 与 [DM4310 辨识](../../docs/dm4310_identification.md)。
- **阻尼 $B$ 属弱可辨识量**：库仑摩擦会抬高三参 $B$，实机单轮与跨会话波动明显大于 $J$，建议在多个姿态各跑 2–3 轮复测取均，再通过 `tools/tune_lqr.py` 离线整定并做保守闭环验证。
- **比赛固件必须移除或关闭**：运行期间模块会自主锁存目标并注入力矩激励，仅限台架调试使用。
