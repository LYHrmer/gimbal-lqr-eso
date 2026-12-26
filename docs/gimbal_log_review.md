# 从云台日志看跟踪和换向

[辨识流程](system_identification.md) · [PRBS 结果判据](../experimental/prbs_isid/README.md) · [频域定义](yaw_frequency_response.md)

换向后角度还在往前走，先对照三条曲线。命令什么时候反向，电机回读什么时候跟上，轴的速度又是什么时候过零？前两条曲线能帮助估计执行器和反馈链的响应，第三条曲线还包含负载惯量与摩擦的影响。

把同一台机构、同一轴的记录放在 `hardware_data/`。原始文件和 `build/` 下的回放页都留在本机，回放页内嵌了完整采集数据。

## 1. 先检查记录

按[快速开始](quickstart.md#2-准备-python-仿真环境)安装 Python 依赖，换成自己的文件名。先任选一条命令回放记录，分析日志只需要 Python 环境。

```bash
.venv/bin/python tools/analyze_gimbal_log.py --axis yaw \
  --input hardware_data/yaw_chirp.csv --replay --output build/yaw-view

.venv/bin/python tools/analyze_gimbal_log.py --axis pitch \
  --input hardware_data/pitch.bin --header hardware_data/pitch.hdr \
  --replay --output build/pitch-fit
```

查看 `report.json` 的输入摘要、单位、起始角、角速度方向、时间间隔、限幅和反馈变化分布。加 `--replay` 后直接打开输出目录的 `input.html`。拖动游标或点击曲线，切换到 50 ms 或 200 ms 窗口查看单次换向。事件菜单可跳到限幅起点、缺少新帧或采集阶段切换。候选与验证记录分别生成 `candidate.html` 和 `validation.html`，同名 CSV 保存统一坐标下的值。回放页已内嵌数据，不请求网络。

每次运行都会打印实际路径。例如 `build/yaw-view` 已经存在时，本次回放保存在 `build/yaw-view-2`。后续命令传入本次打印的 `report.json` 路径。

[读取器](../tools/gimbal_log.py)按列名识别下表中的两种格式。CSV 列可以换序、加备注，`idx` 和 `t_s` 从任意起点开始，回放时自动归零。原始起点保存在 `source_start_idx` 和 `source_start_s`。保留采集顺序，`idx` 逐拍加一，实际采样间隔为 0.5–2 ms。

| 布局 | 单位和坐标 | 检查重点 |
| --- | --- | --- |
| CSV 必需列 `idx,dt_s,t_s,theta,omega,cmd_raw,cmd_wire,fb_est` | 角度 rad，速度 rad/s。Yaw 为 N·m，Pitch 为 A | 按此采集器约定核对 ±8 N·m 或 ±3 A 限幅。cmd_wire 是限幅后请求。没有新帧标志，奇偶拍保持只能作为提示 |
| SYSI v1，16 列 CSV 或小端 `.bin` | DM 力矩单位 N·m。此采集器的 Pitch 速度、命令与回读取反。两轴角度和目标相对起点记录 | 原始转储必须配 72 字节头，每拍 20 字节。核对轴、完成状态、收发、计数、时间戳和电机状态，失败记录不进入辨识 |

SYSI CSV 也可配同轮头文件。没有头文件时需给 `--torque-limit-nm`，Pitch 还需 `--start-angle-rad` 恢复绝对角。第二份日志对应 `--second-header`，或 `--second-torque-limit-nm` 和 `--second-start-angle-rad`。CSV 字段和二进制结构见读取器的 SYSI、HEADER、SAMPLE。SYSI 触限统计指命令距限值不超过 0.0005 N·m，无法反推限幅前需求。

## 2. 拟合和验证分开

有两次独立采集时，用第一条辨识，第二条验证。只想回放波形时，做到上一步即可。

```bash
.venv/bin/python tools/analyze_gimbal_log.py --axis yaw \
  --input hardware_data/yaw_chirp.csv --validation hardware_data/yaw_multisine.csv \
  --output build/yaw-fit
```

[拟合工具](../tools/gimbal_fit.py)只在输入记录上选时序参数。提供 `--validation` 时，另用同轴、同单位、不同信号的记录评分。报告保留训练和验证的 RMSE、R²、有效拍数和警告。互相关峰含系统动态，不能直接当作通信延迟。

- 纯延迟预测 `y[k] = u[k−d]`。
- 一阶模型在区间 [k, k+1) 保持 `u[k−q]`，令 `a = exp(−Δt/τ)`，计算 `y[k+1] = a·y[k] + (1−a)·u[k−q]`。队列 q 搜 0–12 拍，τ 搜 0.5–15 ms，步长 0.5 ms。两个模型的延迟定义不同，不要相加。
- 用首个新反馈初始化，只按时间和命令递推。为公平比较，首个有效反馈及其后 12 拍不计分。无新帧时继续推进命令历史，不把旧回读作为新观测。命令已限幅，时序拟合保留这些拍。若最佳参数处在网格边界或一阶模型在验证中没有改善，请检查激励、时序和标度。

### 用不同动作交叉验证

**选做。** 同一轴有扫频、多正弦和阶跃三条记录时，可以一次比较六组预测。

```bash
.venv/bin/python tools/cross_validate_timing.py --axis yaw \
  --input hardware_data/yaw_chirp.csv hardware_data/yaw_multisine.csv hardware_data/yaw_step.csv \
  --output build/yaw-cv.json
```

每次用一条记录选参数，固定后预测余下两条。终端逐对列出回读 RMSE，报告中的编号按输入顺序从 0 开始。SYSI 记录可按相同顺序传入 `--header a.hdr b.hdr c.hdr`。

1. 看 `summary.pure_delay` 和 `summary.delay_lag`。如果加入一阶惯性后，在不同动作上都能减小误差，就用它描述命令到回读的动态。
2. 看 `summary.by_delay`。每一行固定队列拍数，只用训练记录选时间常数。若相邻几行的外测误差接近，保留这些组合，比较它们对闭环的影响。另采一条交越频率附近的激励，有助于分辨这些模型。
3. 用本节开头的 `--validation` 生成单组 `report.json`，将这一组时序带到下一步。交叉验证表用于比较不同训练记录，六组预测共用三次采集。

### Pitch 的重力和摩擦

Pitch 采用 40 拍积分窗、10 拍步长，剔除含触限或旧反馈的窗口。SYSI 用阶段 2、3 训练，阶段 4 验证。无阶段的 CSV 可用第二份日志验证。正 `--torque-shift-samples` 表示用更早的回读解释本拍运动，与命令队列 q 分开设置。

候选比较常数、cos、cos 加偏置、cos/sin、cos/sin 加偏置。列归一化后检查秩和条件数，默认上限 100，同时检查惯量和阻力符号。优先用合格的无偏置 cos/sin 模型。候选仅依赖训练数据，需再读验证项和警告。积分残差单位为 N·m·s 或 A·s。以 A 拟合的惯量系数保留电流标度。无可用窗口时，报告记录原因并保留回放。

## 3. 固定增益，观察延迟的影响

**选做。** 只计算增益时，直接运行 `tools/tune_lqr.py`。想看理想模型的频域裕度，加 `--margins`。给出拟合报告或手动时序时会自动扫频。

```bash
.venv/bin/python tools/tune_lqr.py --timing-report build/yaw-fit/report.json \
  --output build/yaw-lqr.json

.venv/bin/python tools/tune_lqr.py --command-delay-samples 1 --torque-lag-ms 2 \
  --require-margins --output build/manual-lqr.json
```

`tools/tune_lqr.py` 用二状态模型求增益。对照顶层设计与 `timing_check`，就能看到加入队列和一阶惯性后，极点、相位裕度、增益裕度与灵敏度峰值怎样变化。报告只传递队列和时间常数。回读可能包含反馈滤波，因此这里把整段响应放到执行器侧，作为一种假设。

留意采样周期。比如一条记录的平均周期为 1.2 ms，2 拍对应 2.4 ms，在 1 ms 控制周期下同样的 2 拍只对应 2 ms。训练或验证周期与设计相差超过 1% 时，工具会同时列出两个时间，保留队列拍数和一阶时间常数继续仿真。此时 `timing_check.passed` 为 `false`。

纯状态反馈的参考值为 PM ≥ 45°、向上 GM ≥ 6 dB、Ms ≤ 2，分别用 `--min-pm-deg`、`--min-gm-db`、`--max-ms` 调整。需要脚本据此判断通过与否时，给出时序并加 `--require-margins`。未通过会保留报告并返回非零。要连同 ESO 和力矩限幅一起比较，见[跟踪与换向联合整定](yaw_tracking.md)。

## 4. 用实际 C 控制器做合成压力测试

**选做。** 按[快速开始](quickstart.md)构建主机共享库。第一条命令使用 1 拍队列和 8 ms 时间常数，第二条换成日志里的拟合值。

```bash
.venv/bin/python sim/run_gimbal_stress.py --output build/stress.json
.venv/bin/python sim/run_gimbal_stress.py --timing-report build/yaw-fit/report.json \
  --output build/readback-stress.json
```

[六组对照](../sim/run_gimbal_stress.py)固定 DM4310 仿真配置和原生 C 控制器，使用负载侧反馈、2 Hz 和 5° 幅值的平滑启动参考，统计第 2–4 秒的误差、命令、变化量、限幅及扭转角。两个刚体工况还用原生 C 多正弦注入核对含 ESO 的局部裕度。

其余工况在压力时序上分别加入双惯量弹性传动、弹性加齿隙、陀螺振动和三者组合。总惯量和黏性阻尼按 20% / 80% 分到电机和负载，弹性相对模态 45 Hz、阻尼比 0.15，双侧间隙总宽 0.3°，振动为 85 Hz、幅值 0.02 rad/s 的速度干扰。参数为合成示例，未辨识实机共振。未加入 CAN 量化和异步反馈。`integrity_passed` 只检查试验完成、刚体局部稳定和注入一致性。

## 5. 同轨迹对照

```bash
.venv/bin/python tools/analyze_gimbal_log.py --axis yaw \
  --input hardware_data/before.bin --header hardware_data/before.hdr \
  --compare hardware_data/after.bin --second-header hardware_data/after.hdr \
  --replay --output build/yaw-ab
```

用同一条参考分别跑基线和候选。两份 SYSI 记录的轴、单位、阶段和限额保持一致，同序时间差在 0.5 ms 以内。Yaw 对齐相对起点的参考，Pitch 对齐绝对参考。工具保留响应原有的时间差。

先比较全程和验证段的角度 RMSE，再看命令力矩 RMS、相邻命令差 RMS、命令达限及距上限 0.01 N·m 以内的拍数。若限幅次数减少，跟踪误差却增大，打开回放页定位换向区间，看看候选是否过早收回了力矩。
