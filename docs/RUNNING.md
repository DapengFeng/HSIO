# 从干净检出重放 TIO

目标平台是 Linux x86-64。需要 Pixi 和可读的 TIO 副本。使用锁文件构建，清除外部 ROS、Python 和编译器环境对当前终端的影响。只在 `train` 上开发，下面的命令不会读取 `eval` 或 `test`。

```sh
export TIO_ROOT="$HOME/data/TIO"
pixi install --locked -e core
pixi run --locked -e core test
run=$(mktemp -d)
echo "$run"
for policy in b0 b1 c3
do
  pixi run --locked -e core replay --policy "$policy" --jobs 6 --out "$run/$policy/predict"
  pixi run --locked -e core score --replay "$run/$policy/predict" --out "$run/$policy/metrics"
done
pixi run --locked -e core compare --baseline "$run/b0/metrics" --candidate "$run/b1/metrics" --out "$run/comparison"
pixi run --locked -e core compare --baseline "$run/b0/metrics" --candidate "$run/c3/metrics" --out "$run/c3-vs-hold"
```

- `replay` 只读取 `train/*/imu/*.txt`。通过 `--source EuRoC --sequence MH_01_easy` 缩小到一个样例。加 `--native yes` 另存每个有效采样时刻的 `.native.tum`。默认的 `.tum` 是用于离线打分的一秒网格。时间为秒，位姿顺序为 `x y z qx qy qz qw`。事件和分段分别保存在 `.events.csv` 和 `.spans`。
- `score` 校验封存的轨迹和时间段，独立读取同名原始 GT。通过 pybind11 从 C++ 调用 [evo](https://github.com/MichaelGrupp/evo) 的 RPE 和 APE。只给 APE 做一次首姿态对齐。逐文件与逐窗口结果在 `summary.csv`、`windows.csv`。有 GT 缺口时输出多个连续的 `pairs` 片段。每个时长的 `possible` 与 `n` 分别是预期和实际窗口数，`t` 为米、`r` 为度，`nan` 表示不可评估。
- `compare` 核对输入与参考摘要以及逐窗标识，支持集不一致时返回失败。对同一清单的组内轨迹 RMSE、来源内组均值和跨来源宏平均逐级等权汇总。输出 `groups.csv`、`sources.csv`。控制台给出来源内分组重采样的 95% 配对变化区间，5000 次，种子 20261231。数值门槛不替代回归与数据审计。
- 所有输出目录必须是新目录或空目录，且位于数据根目录之外。进程中断产生的临时汇总不可用于决策。保留失败日志，先排查再用新的输出路径重跑。

## 额外的研发策略

`d2` 在 c3 上补充低扰动时的重力证据。机体系比力均值和总方差沿用 0.5 s 时间尺度，用总方差与当前模长偏离 g 的平方之和衡量扰动，超过 (0.01 g)² 不提供额外证据。倾角修正保留原有转动上限。若长期速度记忆大于 10 s × 0.01 g，超出部分提供额外衰减下限。大幅的真实反向仍有风险。原生诊断 `tilt_recovery` 为增加的倾角可信度，`history_excess_mps` 为超出余量的历史速度，`history_limited` 标识额外衰减生效。见 [HL-0022](hl/HL-0022.md)。

`g2` 在 d2 上估计角速率偏置。每步将上一帧的比力和滤波状态按原始陀螺旋转搬运，两级 1 s 指数均值平滑比力、残差变化率和偏置的线性响应。只解重力切平面上有足够响应的部分。观测上限 0.1 rad/s，5 s 平滑和初始等待，估计模长 0.02–0.04 rad/s 线性增权。由 `gyro_bias_x/y/z` 读取实际施加的机体系修正（rad/s）。不具有独立航向观测。平动加速度可被误判为偏置，见 [HL-0024](hl/HL-0024.md) 的风险明细。

`g3` 只在 g2 的偏置拟合输入中扣除转弯模型的向心加速度估计。机体系 `centripetal_x/y/z`（m/s²）等于角速度与已加权转弯速度的叉积，未直接从传播用比力中扣除。显式选 `g2` 取消补偿。见 [HL-0025](hl/HL-0025.md)。

`c5` 复用 g3 的机体系转弯约束。在平均比力低于 0.25 g 且转轴多变时解三维法方程。额外的原生诊断 `turn_full_rank` 表示本帧求解了多轴速度，不保证解被采纳。速度、相干性和物理冲突检查仍生效。`--policy g3` 退回单轴判定。低比力可能来自其他原因，未知初速度和真实制动仍有风险。见 [HL-0033](hl/HL-0033.md)。

`c6` 在 c5 的转弯刷新期间使用合格的车速方向。对两个单位方向点积的平方取一半，以球面梯度修正机体纵向轴，按 8 s 时间尺度归一化更新。方向反号不会改变轴的修正，速度仍允许为负。`turn_axis_step` 记录归一化前的切向步长，零表示未移动。`--policy c5` 关闭。真实侧滑可能扭曲后续方向，见 [HL-0034](hl/HL-0034.md)。

`c8` 在 c6 上把保持阶段积累的纵向加速度积分计入旧转弯观测。只调整刷新车速的目标，保留原始的方向、资格与冲突检查。原生诊断 `turn_speed_correction` 为沿当前机体速度轴的刷新目标变化（m/s），无更新时为 0。倾角或纵向加速度误差仍可能累积，回滚使用 `--policy c6`。见 [HL-0036](hl/HL-0036.md)。

## 诊断少走、走远或走偏

从 [HL-0021](hl/HL-0021.md) 起，`components.csv` 与 `windows.csv` 的前四列完全一致。对每一个窗口，分别在真值和估计的起点机体系中表示该窗口的位移，得到向量 r 和 e。不能把两条轨迹的世界系直接相减。表中保留两者模长、带符号的长度差 ‖e‖ − ‖r‖、方向项和点积（m²）。

方向项等于两个单位方向的欧氏距离乘以 √(‖e‖ ‖r‖)，任一位移为零时取零。长度差平方加方向项平方必须等于 evo 平移 RPE 平方。方向项单位是米，减小位移也会减小此项。它不表示姿态角误差。估计长度接近零时要同时检查实际大小和点积。时间、坐标定义或参考轴不可靠时同样要保留警告。

诊断可在同一批窗口上分别取两项的平方均值再开方。总点积除以两者模长平方和的几何均值，得到整体方向相关，分母为零时无定义。正式比较仍通过 `compare` 做轨迹、分组、来源等权汇总。带时间的窗口明细只在本地保存。

## 保留的传播对照

在同一脚本中增加 `f2` 可运行 HL-0004 的慢变量策略。自 [HL-0017](hl/HL-0017.md) 起，省略 `--policy` 时，回放和两套 ROS 使用相同的 `c3`。复现旧回放请显式指定 `--policy b1`，旧节点用 `v1`。基线与候选请分别写到新目录。加 `--trace yes` 在每个原生有效时刻保存诊断，长轨迹可能占用大量空间。前三个速度列是局部系速度（m/s），ref 为局部系慢变力（m/s²），dv 为相对本步纯传播的速度修正（m/s）。分段和不确定起步也保留在文件中。默认只导出基础事件。

`f2` 以首秒均值估计惯性系慢变力，再用 10 s 指数均值跟踪。速度对其残差积分，真实的长时加速也可能被吸收。它对短加速有可验证响应，但没有匀速、静止或航向的直接观测。三秒试验 `f1` 只在旧提交 `c1be5a2` 可复现。

`t2` 在 f2 上加入倾角修正，用实测比力与慢变力的模长差降低可信度，再以水平角增量限幅。只修正倾角。诊断中包含请求和实际应用的角度（rad）。`--policy f2` 是关闭此机制的消融。压力测试见 [HL-0006](hl/HL-0006.md)。

`t3` 将 t2 允许的水平角修正上限扩大一倍。仍需力模长一致且存在水平转动。启动后恢复与残余速度反例见 [HL-0007](hl/HL-0007.md)。

`v1` 在 t3 之上记录两级速度均值，按同向持久分量降低输出速度。诊断增加未衰减速度三轴和 velocity_gain。该比例在 0 到 1 之间，表示采用的运动先验，不能解释为概率或准确度。见 [HL-0008](hl/HL-0008.md) 的长时匀速反例。

`v3` 以多方向力变化和慢变参考偏离共同控制短时速度融合。低偏离时沿用 v1。诊断增加 cross_variance（多方向散布，单位 (m/s²)²）和 short_weight（进入短时速度的权重）。velocity_gain 为融合之前的长时支路比例。移除慢变复核的 v2 在 `73b2f84` 中复现。姿态仍为 t3。真实长滑行与制动有已知偏差，详见 [HL-0012](hl/HL-0012.md)。

`p1` 在 v3 上确认有前后比力参考的低转动脉冲，保留速度增量。events.csv 记录 pulse_start、pulse_confirm、pulse_rotation、pulse_timeout、pulse_inconsistent。原生诊断的 impulse_active 表示当前由脉冲记忆提供速度。它不保证初速度正确。退回 v3 时可能出现跳变。试验见 [HL-0013](hl/HL-0013.md)。

`c3` 在 p1 上利用机体系角速度与比力变化恢复转弯时的速度。转轴充分稳定时用其方向建立局部竖向，在冲突、超速或大转动时退出。turn_vx、turn_vy、turn_vz 是已乘 turn_weight 的机体速度分量，turn_coherence 是关于向心加速度的一致性诊断，turn_reason 表示转弯观测、保持或拒绝的依据。不能据此认为所有运动都服从车体运动学。c1 与 c2 可分别检出 `327b0d7` 和 `617769c`。已知风险与消融见 [HL-0016](hl/HL-0016.md)。

ROS 1 Noetic 与 ROS 2 Jazzy 使用相同的逐帧入口。[节点配置与回环测试](ROS.md) 包含从原始时间戳到消息的核对命令。

## 参考协议

从 HL-0002 起，`score` 默认使用 `--reference checked`。连续同刻 GT 与第一条位置差在 5 cm 内、角差在 3° 内时保留首条，冲突时禁用该时刻。遇到反转、异常行或大于 200 ms 的间隔仍分段。原始顺序、回放输入和 IMU 时钟不变。用 `--reference strict` 逐条复现 HL-0001。两个模式的分母可能不同，必须在同一模式内比较。

`quality.csv` 记录合并数与冲突数。B1 还会校验原 IMU 摘要并计算参考姿态与陀螺传播的 1 秒转角模长差，以及按参考姿态旋转后的平均比力模长。它们只用于评分后的诊断。坐标、比力的已知风险和全来源诊断见 [HL-0002](hl/HL-0002.md)。

## 用独立 evo CLI 交叉检查

选取没有参考断档的连续段。网格为 1 Hz，10 帧就是 10 秒。首段 APE 可与同一无断档序列的整段 APE 比较。若有多个 GT 片段，同一输入段仍使用第一次公共位姿对齐，不能对每个片段重置。

```sh
p="$run/b1/metrics/pairs/EuRoC/MH_01_easy.0"
mkdir -p "$run/evo-home"
pixi run --locked -e core env HOME="$run/evo-home" evo_rpe tum "$p.ref.tum" "$p.est.tum" --all_pairs -u f -d 10 -r trans_part
pixi run --locked -e core env HOME="$run/evo-home" evo_rpe tum "$p.ref.tum" "$p.est.tum" --all_pairs -u f -d 10 -r angle_deg
pixi run --locked -e core env HOME="$run/evo-home" evo_ape tum "$p.ref.tum" "$p.est.tum" --align_origin
```

本机曾在 NumPy 扩展内出现随机退出，见 [#4](https://github.com/DapengFeng/HSIO/issues/4)。单线程且将评分子进程固定到一个可用 CPU 的完整重测获得相同摘要。复查时可在 `pixi run` 前加 `taskset -c <可用 CPU 编号>`，不要改变回放输入、删掉序列或复用未完成的输出目录。

提交检查在 `pixi shell -e core` 内运行 `pre-commit run --all-files`，以使用锁定的 clang-format、cppcheck 和 cpplint。仓库外已有的 pre-commit 负责管理钩子。
