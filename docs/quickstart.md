# 快速开始：先在电脑上跑通

[项目首页](../README.md) · [文档导航](README.md) · [STM32 接入](stm32_integration.md)

**第一次复现做到第 3 步即可。** 先编译 C 控制器，在电脑上跑一段连续跟踪和一次快速换向。只用公开代码和合成数据。有自己的记录时可直接看[日志回放](gimbal_log_review.md)。

## 1. 编译并测试 C 控制器

以下命令面向 Linux / Bash；已验证 GCC 11、CMake 3.22、Python 3.10。C 构建需要支持 C11 的编译器和 CMake ≥ 3.16；此步骤不需要 Python。

```bash
git clone https://github.com/LYHrmer/gimbal-lqr-eso.git
cd gimbal-lqr-eso
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j 2
(cd build && ctest --output-on-failure)
```

预期看到 `100% tests passed, 0 tests failed out of 7`。这 7 个测试程序覆盖控制内核、Pitch 适配、两种电机协议、STM32 周期接口及多实例/角度处理。

| 构建产物 | 用途 |
| --- | --- |
| `build/libyaw_controller.so` | Python 仿真加载的实际 C 控制器 |
| `build/libgimbal_dm4310.a` | 当前电脑架构的 DM4310 静态库 |
| `build/libgimbal_gm6020.a` | 当前电脑架构的 GM6020 静态库 |

这一步生成的是电脑端产物。STM32 需要用 ARM 工具链重新编译。保留 `build` 目录名，后面的 Python 测试默认从这里加载共享库；C 源码变化后先重新构建。

## 2. 准备 Python 仿真环境

使用 Python ≥ 3.10 和独立虚拟环境安装 NumPy、SciPy、Matplotlib：

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
```

后续命令都在仓库根目录执行，直接使用 `.venv/bin/python`，不需要激活环境。**本页新生成的结果统一写入忽略目录 `build/quickstart-results/`**，保留仓库中已发布的 `results/`。

## 3. 复现跟踪和换向

```bash
.venv/bin/python sim/tune_yaw_tracking.py --output build/quickstart-results/yaw.json
```

先看终端的 `RMSE (deg)` 和 `settling (ms)`。标称仿真中，原配置约为 0.02541° 和 121 ms，`nominal_focus` 约为 0.01747° 和 72 ms，`both_loads` 约为 0.01413° 和 153 ms。换向频繁的任务可以优先比较前两组。

报告中的 `controllers` 是参与仿真的参数，`tests.nominal` 是本次测得的跟踪、换向和力矩指标。再次运行会生成 `yaw-2.json` 等新文件。要重新挑选参数，见[完整搜索](yaw_tracking.md#重新选参选做)。

## 选做实验

按想解决的问题任选一项。ESO 对照和增益计算可以直接运行，原版对照和电机专项还会用到固定版本的上游源码。

### 比较 ESO 开关

```bash
.venv/bin/python sim/run_benchmarks.py --output build/quickstart-results/eso-ablation
```

这个脚本通过 `ctypes` 调用刚编译的 C 共享库，运行 6 个合成工况，比较**同一新版控制器中 ESO 补偿关闭与开启**的表现。无需下载原版源码。

完成后查看 `build/quickstart-results/eso-ablation/`：

| 文件 | 先看什么 |
| --- | --- |
| `README.md` | 各工况的误差和力矩指标汇总 |
| `stressed_3hz_20deg.png` | 综合扰动工况的跟踪曲线；同目录也有 SVG |
| `metrics.json` | 完整指标、假设参数、种子与源文件哈希 |
| `stressed_3hz_20deg.csv.gz` | 压缩后的逐采样轨迹；增加 `--all-csv` 可保留其他工况 |

这里使用声明的 **7 N·m 合成挑战条件**，不是两种电机的通用配置。输出中的 `TORQUE-INFEASIBLE` 表示该参考在模型的力矩约束下不可实现；脚本会保留它作为边界结果。此次运行用于检查仿真流程和 ESO 作用，不代表相对原版或实车的性能提升。

### 用自己的模型求增益

替换下例的惯量、阻尼和采样周期。默认输出 LQR 增益与闭环极点，加 `--margins` 可查看频域裕度。

```bash
.venv/bin/python tools/tune_lqr.py --inertia 0.039 --damping 0.30 --dt 0.001 \
  --output build/quickstart-results/lqr_design.json
```

### 对照固定原版并跑完整 Python 测试

完整 Python 测试包含原版回归测试。先获取固定提交的两个原版源码文件，再运行测试，让联网准备与测试分开：

```bash
.venv/bin/python tools/fetch_upstream.py
.venv/bin/python -m unittest discover -s tests -p 'test_*.py'
```

预期全部 Python 测试通过并输出 `OK`。获取脚本固定提交 `665c5b4ab1067d6cb63122c120822f27502953e5`，验证 SHA256 后缓存到 `build/upstream/`；后续命中完整缓存时不需要联网。完整测试本身不会重写已发布报告。

无法访问下载地址时，用包含该固定版本源码的本地目录替代获取命令，然后继续运行测试：

```bash
.venv/bin/python tools/fetch_upstream.py --source-dir /path/to/YAW_Auto_Controller
```

本地文件仍须通过固定哈希校验，任意版本或修改后的源码不能作为此对照。获取脚本不会修改原版目录。

准备完成后，生成缺陷回归报告和原/新版实际 C 对照：

```bash
.venv/bin/python tests/test_upstream_regressions.py --report build/quickstart-results/upstream-regressions.json
.venv/bin/python sim/compare_upstream.py --output build/quickstart-results/upstream-comparison
```

先看 `upstream-comparison/README.md` 和曲线，再按需查 `metrics.json`。这里仍是 7 N·m 合成挑战条件，电机约束下的对照见下节。

### 复现电机与 Pitch 专项验证

下列专项实验使用电机协议量化、已声明的力矩和速度约束及多个种子。需要固定原版源码时，先运行上一节的 `tools/fetch_upstream.py`。

```bash
.venv/bin/python tools/generate_profile_headers.py --check
.venv/bin/python sim/run_motor_profiles.py --output build/quickstart-results/motor-profiles
.venv/bin/python tools/check_performance.py --report build/quickstart-results/motor-profiles/metrics.json --output build/quickstart-results/yaw-acceptance.json
.venv/bin/python sim/run_pitch_profiles.py --phase full --output build/quickstart-results/pitch
```

`check_performance.py` 检查 Yaw 预定主工况，未通过会返回非零退出码。Pitch 默认保存成功和退步结果，并检查实验有效性与独立积分步长细化；**脚本正常结束不等于 Pitch 总性能验收通过**。当前 GM6020 Pitch 开发组未达预定门槛，报告的 `all_primary_acceptance_passed` 仍为 `false`。增加 `--require-primary-improvement` 会强制检查完整性能门槛，当前预期返回非零。

判断结论时阅读 [Yaw 验证报告](validation_report.md) 与 [Pitch 验证报告](pitch_validation.md)，同时核对对照参数、退步工况和适用范围。这里的参数都标为 `simulation_only`，需要替换为自身装置的参数才能进入实机实验。

## 接入 STM32

| 你要做的事 | 阅读入口 |
| --- | --- |
| 选择 DM4310 MIT 或 GM6020 电流通道 | [DM4310 版本](../variants/dm4310/README.md) · [GM6020 版本](../variants/gm6020/README.md) |
| 理清控制器输入、任务周期、反馈快照和 CAN 回调 | [STM32 接入说明](stm32_integration.md) · [C 周期示例](../examples/stm32/gimbal_periodic.c) |
| 按 RoboMaster 官方例程定位接入位置 | [官方源码接入位置](opensource_integration_notes.md) · [RM 框架移植说明](rm_framework_porting.md) |
| 接入 Pitch，区分重力角和机械关节角 | [Pitch 接入](pitch_integration.md) |
| 处理连续大 yaw 或多个轴实例 | [多轴接入](multiaxis_integration.md) |
| 设计自己的参数并记录实机实验 | [参数来源](parameter_sources.md) · [实验步骤](experiment_plan.md) |

手瞄与自瞄可以共用控制内核，由上层生成连续的位置、速度、加速度参考。大 yaw—小 yaw—pitch 还需要参考分配和耦合处理；当前三实例测试验证状态隔离，不代表完成三轴整机闭环验证。

## 常见启动问题

需要研究在线参数估计时，另按 [RLS 实验工程](../experimental/online_rls/README.md) 的说明启用 `GIMBAL_BUILD_RLS_EXPERIMENT`。默认构建仍是 7 个控制器 CTest；启用实验后增加一个 `rls_shadow` 测试。实验输出写入 `build/`，RLS 不会自动改变控制器配置。

| 现象 | 处理方法 |
| --- | --- |
| 缺少 `build/libyaw_controller.so` | 先完成第 1 步；Python 需要电脑端共享库，不能加载 ARM 静态库 |
| `venv` / `ensurepip` 不可用 | 安装当前系统对应的 Python venv 组件，再创建环境 |
| NumPy / SciPy 导入失败或出现二进制版本冲突 | 使用本页独立 `.venv`，避免混用系统包与用户目录中的包 |
| 固定原版源码下载失败 | 使用[原版对照](#对照固定原版并跑完整-python-测试)中的 `--source-dir` 离线获取方式 |
| `Upstream checksum mismatch` | 检查是否为指定提交的完整原始文件；保留哈希校验，不用修改后的文件替代基准 |
| 构建拒绝 `-ffast-math` / `-Ofast` | 移除这些选项；控制器依赖有效的 NaN/Inf 检查 |
