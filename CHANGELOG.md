# HSIO 变更日志

新轮次排在前面。每轮写日期、决定、变更、对照结果或未测原因、关联 GitHub Issue 和轮次记录。被拒绝的改动也留痕。完整流程见 [HL 工作流](docs/HL_WORKFLOW.md)。

## 2027-01-02 · HL-0036 · 出弯后将直线加减速计入历史测速

- [记录](docs/hl/HL-0036.md) · [进度 #82](https://github.com/DapengFeng/HSIO/issues/82)。按专项保留 c8。M 15.931 m，FordAV 全部 29 条和 KITTI 整体改善。两个 KITTI 单条风险见 [#80](https://github.com/DapengFeng/HSIO/issues/80)。恢复原提交和基线证据，见 [#83](https://github.com/DapengFeng/HSIO/issues/83)。

## 2026-12-31 · HL-0035 · 出弯后暂停测速刷新损害方向恢复

- [记录](docs/hl/HL-0035.md) · [进度 #81](https://github.com/DapengFeng/HSIO/issues/81)。拒绝 c7。12 条合成输入通过，但 KITTI +11.39%，M 19.021 m，保留 c6。详见 [#80](https://github.com/DapengFeng/HSIO/issues/80)。

## 2026-12-31 · HL-0034 · 允许持续转弯证据纠正早期偏斜的方向轴

- [记录](docs/hl/HL-0034.md) · [进度 #79](https://github.com/DapengFeng/HSIO/issues/79)。首次保留使用解析梯度的候选 c6。M 18.243 m，两类道路来源改善，原方向退化例 92.68→65.34 m，另记六条风险 [#78](https://github.com/DapengFeng/HSIO/issues/78)。

## 2026-12-31 · HL-0033 · 低平均比力下用多轴转动恢复速度

- [记录](docs/hl/HL-0033.md) · [进度 #77](https://github.com/DapengFeng/HSIO/issues/77)。按道路专项保留 c5，多轴合成 4 例通过。FordAV −26.3%，M 19.300 m，其他 10 个来源不变。新增方向锁定风险 [#78](https://github.com/DapengFeng/HSIO/issues/78)。

## 2026-12-31 · HL-0032 · 缓弯的横向信号量未改善实际道路表现

- [记录](docs/hl/HL-0032.md) · [进度 #75](https://github.com/DapengFeng/HSIO/issues/75)。拒绝 c4。合成缓弯恢复 ±25 m/s，训练 M 21.467 m，实际道路收益低于目标，FordAV 新增 24.2 s 持续负向速度风险。

## 2026-12-31 · HL-0031 · 偏航不再抹去滑行，但未达精度门槛

- [记录](docs/hl/HL-0031.md) · [进度 #73](https://github.com/DapengFeng/HSIO/issues/73)。拒绝 [r3](https://github.com/DapengFeng/HSIO/issues/71)。M 21.492→21.248 m，尚未达到 2% 门槛。摆动、起步、纯偏航三个回归均通过，七条飞行记录平移超限。

## 2026-12-31 · HL-0030 · 拒绝只用活跃时间区分起步和往返

- [记录](docs/hl/HL-0030.md) · [进度 #72](https://github.com/DapengFeng/HSIO/issues/72)。拒绝 [r2](https://github.com/DapengFeng/HSIO/issues/71)。起步已恢复，往返通过。M 21.492→21.427 m，Hilti 与 UZH_FPV 仍超限。

## 2026-12-31 · HL-0029 · 大转动时的短行程改善伴随长行程损失

- [记录](docs/hl/HL-0029.md) · [进度 #70](https://github.com/DapengFeng/HSIO/issues/70)。拒绝 [r1](https://github.com/DapengFeng/HSIO/issues/71)，M 21.492→21.268 m。27 组改善，[半米往返](https://github.com/DapengFeng/HSIO/issues/69) 闭合 RMS 降至 0.042 m 内，但 Hilti 和 UZH_FPV 退化。

## 2026-12-31 · HL-0028 · 保留旧偏置仍有平移风险

- [记录](docs/hl/HL-0028.md) · [进度 #68](https://github.com/DapengFeng/HSIO/issues/68)。拒绝 [g6](https://github.com/DapengFeng/HSIO/issues/67)。持续偏航恢复，TUM-VI 平移仍增加 5.87%，M 21.492→21.545 m。新增 [#69](https://github.com/DapengFeng/HSIO/issues/69) 记录摆动下的位移风险。

## 2026-12-31 · HL-0027 · 拒绝在持续偏航时衰减偏置

- [记录](docs/hl/HL-0027.md) · [进度 #66](https://github.com/DapengFeng/HSIO/issues/66)。拒绝 [g5](https://github.com/DapengFeng/HSIO/issues/65)。水平绕圈和 TUM-VI 旋转改善，但 EuRoC 与 UZH_RPG_DAVIS 平移超限，M 21.492→21.711 m。保留 g3。

## 2026-12-31 · HL-0026 · 拒绝长历史伪 Huber 更新

- [记录](docs/hl/HL-0026.md) · [进度 #64](https://github.com/DapengFeng/HSIO/issues/64)。按 [#63](https://github.com/DapengFeng/HSIO/issues/63) 试验 g4 的非神经网络梯度更新，脉冲回归通过。M 21.492→21.616 m，[TUM-VI 平移](https://github.com/DapengFeng/HSIO/issues/59) 超限且[旋转退化](https://github.com/DapengFeng/HSIO/issues/18)，保留 g3。

## 2026-12-31 · HL-0025 · human inspection · 允许梯度并保留弯道修复

- [记录](docs/hl/HL-0025.md) · [进度 #62](https://github.com/DapengFeng/HSIO/issues/62)。**human inspection** 已按用户要求保留 non-NN、允许梯度并规定后续指令下一轮执行。接受 [#61](https://github.com/DapengFeng/HSIO/issues/61) 的 g3 定向修复，KITTI 旋转 5.65°→3.28°。M 21.497→21.492 m，未达到通用精度改进门槛。[#6](https://github.com/DapengFeng/HSIO/issues/6) 仍有 25 个组未超过 B0。

## 2026-12-31 · HL-0024 · 共同坐标系平滑改善转动偏置估计

- [记录](docs/hl/HL-0024.md) · [进度 #60](https://github.com/DapengFeng/HSIO/issues/60)。g2 相对 d2，10 s 平移 23.583→21.497 m，旋转 12.153→10.184°。通过 [#59](https://github.com/DapengFeng/HSIO/issues/59) 的同步台架和 [#55](https://github.com/DapengFeng/HSIO/issues/55) 双来源目标。[#18](https://github.com/DapengFeng/HSIO/issues/18) 局部角度、[#57](https://github.com/DapengFeng/HSIO/issues/57) 早期位移和 [#6](https://github.com/DapengFeng/HSIO/issues/6) 仍有风险。

## 2026-12-31 · HL-0023 · 振动下倾角恢复，动态偏置误判造成旋转退化

- [记录](docs/hl/HL-0023.md) · [进度 #58](https://github.com/DapengFeng/HSIO/issues/58)。g1 改善 [#55](https://github.com/DapengFeng/HSIO/issues/55) 的 EuRoC 和 [#57](https://github.com/DapengFeng/HSIO/issues/57) 振动反例，但 [#59](https://github.com/DapengFeng/HSIO/issues/59) 四个来源平移超限，[#18](https://github.com/DapengFeng/HSIO/issues/18) 宏平均旋转退化 6.85%。保留 d2，另见 [#6](https://github.com/DapengFeng/HSIO/issues/6)。

## 2026-12-31 · HL-0022 · 保护小幅往复，恢复高偏置静置速度

- [记录](docs/hl/HL-0022.md) · [进度 #56](https://github.com/DapengFeng/HSIO/issues/56)。d2 通过 [#53](https://github.com/DapengFeng/HSIO/issues/53)、[#51](https://github.com/DapengFeng/HSIO/issues/51)、[#33](https://github.com/DapengFeng/HSIO/issues/33)、[#30](https://github.com/DapengFeng/HSIO/issues/30) 定向验收。M 23.800→23.583 m，10 来源改善、1 个持平。[#6](https://github.com/DapengFeng/HSIO/issues/6)、[#55](https://github.com/DapengFeng/HSIO/issues/55) 仍需处理。

## 2026-12-31 · HL-0021 · 给 evo 增加位移误差分解

- [记录](docs/hl/HL-0021.md) · [进度 #54](https://github.com/DapengFeng/HSIO/issues/54)。四套预测共 1481956 个窗口交叉验证，原有三个评分文件逐字节一致。定位 [#53](https://github.com/DapengFeng/HSIO/issues/53) 的位移不足和 [#55](https://github.com/DapengFeng/HSIO/issues/55) 的系统性过估，参考风险 [#7](https://github.com/DapengFeng/HSIO/issues/7) 仍在。

## 2026-12-31 · HL-0020 · 模长衰减解决再加速，Hilti 退化

- [记录](docs/hl/HL-0020.md) · [进度 #52](https://github.com/DapengFeng/HSIO/issues/52)。闭合静置高偏置末速降至 0.015 m/s，10/11 来源改善，但 [#53](https://github.com/DapengFeng/HSIO/issues/53) 退化 23.5%，拒绝。对照见 [#51](https://github.com/DapengFeng/HSIO/issues/51)、[#33](https://github.com/DapengFeng/HSIO/issues/33)、[#30](https://github.com/DapengFeng/HSIO/issues/30)、[#6](https://github.com/DapengFeng/HSIO/issues/6)。

## 2026-12-31 · HL-0019 · 连续证据恢复倾角，静置后却再次产生速度

- [记录](docs/hl/HL-0019.md) · [进度 #50](https://github.com/DapengFeng/HSIO/issues/50)。q2 修复 [#49](https://github.com/DapengFeng/HSIO/issues/49) 和 [#30](https://github.com/DapengFeng/HSIO/issues/30) 中的倾角反例，仍违反 [#33](https://github.com/DapengFeng/HSIO/issues/33)。记录 [#51](https://github.com/DapengFeng/HSIO/issues/51) 的高偏置再加速和 [#6](https://github.com/DapengFeng/HSIO/issues/6) 的 26 组失败，保留 c3。

## 2026-12-31 · HL-0018 · 拒绝在重力参考刚恢复时切断独立证据

- [记录](docs/hl/HL-0018.md) · [进度 #48](https://github.com/DapengFeng/HSIO/issues/48)。q1 将低偏置例降至 0.010 rad，高偏置例仍有 1.416 rad 和 92 次切换。保留 c3，见 [#30](https://github.com/DapengFeng/HSIO/issues/30)、[#33](https://github.com/DapengFeng/HSIO/issues/33)、[#49](https://github.com/DapengFeng/HSIO/issues/49)、[#6](https://github.com/DapengFeng/HSIO/issues/6)。

## 2026-12-31 · HL-0017 · 统一回放和 ROS 默认策略

- [记录](docs/hl/HL-0017.md) · [进度 #47](https://github.com/DapengFeng/HSIO/issues/47)。修复 [#46](https://github.com/DapengFeng/HSIO/issues/46) 的默认入口和诊断，合并重复策略表。两套 ROS 各通过 254374 个位姿核对，c3 的 125087 个窗口及汇总完全一致。静态检查 [#28](https://github.com/DapengFeng/HSIO/issues/28) 和回环 [#29](https://github.com/DapengFeng/HSIO/issues/29) 通过，保留 [#44](https://github.com/DapengFeng/HSIO/issues/44) 的风险。

## 2026-12-31 · HL-0016 · 保留有局部重力参照的转弯速度

- [记录](docs/hl/HL-0016.md) · [进度 #45](https://github.com/DapengFeng/HSIO/issues/45)。c3 通过 [#44](https://github.com/DapengFeng/HSIO/issues/44) 的定向修复，M 32.279 → 23.800 m，仍只有 4/11 来源改善。处理 [#39](https://github.com/DapengFeng/HSIO/issues/39)、[#41](https://github.com/DapengFeng/HSIO/issues/41)、[#42](https://github.com/DapengFeng/HSIO/issues/42) 的反例，另有 [#6](https://github.com/DapengFeng/HSIO/issues/6)、[#7](https://github.com/DapengFeng/HSIO/issues/7)、[#30](https://github.com/DapengFeng/HSIO/issues/30)、[#33](https://github.com/DapengFeng/HSIO/issues/33) 风险。

## 2026-12-31 · HL-0015 · 长直行恢复，拒绝持续假倒行

- [记录](docs/hl/HL-0015.md) · [进度 #43](https://github.com/DapengFeng/HSIO/issues/43)。c2 使 M 从 32.279 降至 26.216 m，缓解 [#42](https://github.com/DapengFeng/HSIO/issues/42) 和 [#41](https://github.com/DapengFeng/HSIO/issues/41)。但受扰起步后出现假倒行 [#44](https://github.com/DapengFeng/HSIO/issues/44)，不采用。继续跟踪 [#6](https://github.com/DapengFeng/HSIO/issues/6)、[#7](https://github.com/DapengFeng/HSIO/issues/7)、[#30](https://github.com/DapengFeng/HSIO/issues/30) 和 [#33](https://github.com/DapengFeng/HSIO/issues/33)。

## 2026-12-31 · HL-0014 · 转弯局部改善，拒绝 c1

- [记录](docs/hl/HL-0014.md) · [进度 #40](https://github.com/DapengFeng/HSIO/issues/40)。恢复 [#39](https://github.com/DapengFeng/HSIO/issues/39) 中的正反向转弯速度，M 32.279 → 28.802 m，比 B0 仅降 0.64%，未到 2%。新增长直行速度丢失 [#42](https://github.com/DapengFeng/HSIO/issues/42) 和数值残留 [#41](https://github.com/DapengFeng/HSIO/issues/41)，跟踪 [#6](https://github.com/DapengFeng/HSIO/issues/6)、[#7](https://github.com/DapengFeng/HSIO/issues/7)、[#30](https://github.com/DapengFeng/HSIO/issues/30)、[#33](https://github.com/DapengFeng/HSIO/issues/33)。继续使用 p1。

## 2026-12-31 · HL-0013 · 保留定向脉冲的速度增量

- [记录](docs/hl/HL-0013.md) · [进度 #38](https://github.com/DapengFeng/HSIO/issues/38)。p1 修复 [#25](https://github.com/DapengFeng/HSIO/issues/25)、[#36](https://github.com/DapengFeng/HSIO/issues/36) 的合成滑行、制动与反向。在 10 条真实输入确认 25 次。M 32.279432 → 32.278941 m，符合修复门槛，未达精度门槛。保留 [#6](https://github.com/DapengFeng/HSIO/issues/6)、[#30](https://github.com/DapengFeng/HSIO/issues/30)、[#33](https://github.com/DapengFeng/HSIO/issues/33)。

## 2026-12-31 · HL-0012 · 接受慢变比力复核

- [记录](docs/hl/HL-0012.md) · [进度 #37](https://github.com/DapengFeng/HSIO/issues/37)。v3 的 M 从 v1 的 64.206 降至 32.279 m，Hilti 和振动下短滑行 [#35](https://github.com/DapengFeng/HSIO/issues/35) 恢复，缓解 [#33](https://github.com/DapengFeng/HSIO/issues/33)。仍有 31 组不及 B0 [#6](https://github.com/DapengFeng/HSIO/issues/6)，跟踪长滑行 [#25](https://github.com/DapengFeng/HSIO/issues/25)、假倒行 [#36](https://github.com/DapengFeng/HSIO/issues/36) 和倾角 [#30](https://github.com/DapengFeng/HSIO/issues/30)。

## 2026-12-31 · HL-0011 · 拒绝仅靠多轴散布缩短速度记忆

- [记录](docs/hl/HL-0011.md) · [进度 #34](https://github.com/DapengFeng/HSIO/issues/34)。v2 缓解闭合往复 [#33](https://github.com/DapengFeng/HSIO/issues/33)，M 64.206 → 31.695 m。但 Hilti 退化、振动下丢失速度 [#35](https://github.com/DapengFeng/HSIO/issues/35)，制动后倒行 [#36](https://github.com/DapengFeng/HSIO/issues/36)。保留 v1，继续跟踪 [#6](https://github.com/DapengFeng/HSIO/issues/6)、[#25](https://github.com/DapengFeng/HSIO/issues/25) 和 [#30](https://github.com/DapengFeng/HSIO/issues/30)。

## 2026-12-31 · HL-0010 · 拒绝全局使用短期比力模长

- [记录](docs/hl/HL-0010.md) · [进度 #31](https://github.com/DapengFeng/HSIO/issues/31)。m1 使 [#30](https://github.com/DapengFeng/HSIO/issues/30) 两个倾角反例恢复，M 从 64.206 降至 59.011 m。但 5 个来源平移超限 [#32](https://github.com/DapengFeng/HSIO/issues/32)，新增两组不及 B0 [#6](https://github.com/DapengFeng/HSIO/issues/6)，另有旋转 [#18](https://github.com/DapengFeng/HSIO/issues/18) 和长滑行 [#25](https://github.com/DapengFeng/HSIO/issues/25) 风险。继续使用 v1。

## 2026-12-31 · HL-0009 · 接受 Noetic 与 Jazzy 适配器

- [记录](docs/hl/HL-0009.md) · [进度 #26](https://github.com/DapengFeng/HSIO/issues/26) · [运行指南](docs/ROS.md)。双 ROS 安装和回环通过，分别核对 242287 个真实输入对应的位姿。训练 277 条重放摘要保持一致。修复分支上的安装依赖 [#27](https://github.com/DapengFeng/HSIO/issues/27)、静态检查 [#28](https://github.com/DapengFeng/HSIO/issues/28) 与首帧超时 [#29](https://github.com/DapengFeng/HSIO/issues/29)。

## 2026-12-31 · HL-0008 · 接受同向速度衰减，记录长期代价

- [记录](docs/hl/HL-0008.md) · [进度 #24](https://github.com/DapengFeng/HSIO/issues/24)。训练 M 从 250.296 降至 64.206 m，11/11 来源改善。缓解 [#23](https://github.com/DapengFeng/HSIO/issues/23)，仍有 [30 个组 #6](https://github.com/DapengFeng/HSIO/issues/6) 不及静止对照。长匀速反例仅剩 0.201 m/s，见 [#25](https://github.com/DapengFeng/HSIO/issues/25)。

## 2026-12-31 · HL-0007 · 接受倾角恢复余量

- [记录](docs/hl/HL-0007.md) · [进度 #21](https://github.com/DapengFeng/HSIO/issues/21)。M 从 274.628 降至 250.296 m。[启动后限幅 #20](https://github.com/DapengFeng/HSIO/issues/20) 在末十秒由 2000 次降至零。更正 [限幅测试 #22](https://github.com/DapengFeng/HSIO/issues/22)，记录 [漂移 #6](https://github.com/DapengFeng/HSIO/issues/6)、[偏置 #15](https://github.com/DapengFeng/HSIO/issues/15)、[转动副作用 #18](https://github.com/DapengFeng/HSIO/issues/18) 与 [速度残留 #23](https://github.com/DapengFeng/HSIO/issues/23)。

## 2026-12-31 · HL-0006 · 接受局部力模长检查

- [记录](docs/hl/HL-0006.md) · [进度 #19](https://github.com/DapengFeng/HSIO/issues/19)。修复 [#18](https://github.com/DapengFeng/HSIO/issues/18) 的两种摆动反例，滑行速度恢复至约 1.559 m/s。M 从 423.537 降至 274.628 m。保留 [跨组漂移 #6](https://github.com/DapengFeng/HSIO/issues/6)、[偏置 #15](https://github.com/DapengFeng/HSIO/issues/15) 及 [修正限幅 #20](https://github.com/DapengFeng/HSIO/issues/20) 风险。

## 2026-12-31 · HL-0005 · 拒绝仅按角速率限制的倾斜修正

- [记录](docs/hl/HL-0005.md) · [进度 #17](https://github.com/DapengFeng/HSIO/issues/17)。缓解 [#15](https://github.com/DapengFeng/HSIO/issues/15) 和 [#16](https://github.com/DapengFeng/HSIO/issues/16)，M 从 423.537 降至 76.670 m，仍有 32 组 [漂移 #6](https://github.com/DapengFeng/HSIO/issues/6)。在同时摆动与加速时，滑行末速度只剩 0.135 m/s。五个来源旋转退化，见 [#18](https://github.com/DapengFeng/HSIO/issues/18)。继续使用 f2。

## 2026-12-31 · HL-0004 · 接受带滑行保护的漂移对照

- [记录](docs/hl/HL-0004.md) · [进度 #14](https://github.com/DapengFeng/HSIO/issues/14)。修复 [#13](https://github.com/DapengFeng/HSIO/issues/13) 的两个滑行例，保持 [#11](https://github.com/DapengFeng/HSIO/issues/11) 的零力对照。M 从 B1 的 9050.420 降到 423.537 m，仍高于 B0 的 28.986 m。保持 [#6](https://github.com/DapengFeng/HSIO/issues/6) 开放。
- 新增 [偏置 #15](https://github.com/DapengFeng/HSIO/issues/15) 和 [动态预热 #16](https://github.com/DapengFeng/HSIO/issues/16)。使用 `--policy f2 --trace yes` 复现。

## 2026-12-31 · HL-0003 · 拒绝三秒力参考

- [记录](docs/hl/HL-0003.md) · [进度 #12](https://github.com/DapengFeng/HSIO/issues/12)。缓解 [#11](https://github.com/DapengFeng/HSIO/issues/11)，M 从 9050.420 降到 155.335 m，但仍有 [34 个漂移组 #6](https://github.com/DapengFeng/HSIO/issues/6)。真实加速结束两秒后只保留 0.874 m/s，未达到预先登记的 1.5 m/s，见 [#13](https://github.com/DapengFeng/HSIO/issues/13)。保留 B1。

## 2026-12-31 · HL-0002 · 接受参考时刻校验

- [记录](docs/hl/HL-0002.md) · [进度 #9](https://github.com/DapengFeng/HSIO/issues/9)。保留严格得分，解决 [#5](https://github.com/DapengFeng/HSIO/issues/5) 的一条记录。增加 78 个窗口，11 个来源共 125087 个窗口，B0 与 B1 分别为 28.986 与 9050.420 m。分母变化不代表精度提升。
- 复核 [#6 漂移](https://github.com/DapengFeng/HSIO/issues/6)、[#7 坐标](https://github.com/DapengFeng/HSIO/issues/7)。新建 [#10 编译异常](https://github.com/DapengFeng/HSIO/issues/10)、[#11 加速度语义](https://github.com/DapengFeng/HSIO/issues/11)。

## 2026-12-31 · HL-0001 · 接受基线工程，拒绝把纯传播作为精度方案

- [轮次记录](docs/hl/HL-0001.md) · [进度 #1](https://github.com/DapengFeng/HSIO/issues/1)。增加 C++17 纯惯性与静止对照、独立回放、evo 评测、分组统计和 Pixi 锁文件。train 共 277 文件，初版严格协议 125009 个 10 s 窗口，10 个有分数的来源。B1 平移宏平均 9945.593 m，B0 为 31.072 m。
- 跟踪 [evo 入口 #2](https://github.com/DapengFeng/HSIO/issues/2)、[环境隔离 #3](https://github.com/DapengFeng/HSIO/issues/3)、[偶发崩溃 #4](https://github.com/DapengFeng/HSIO/issues/4)、[时间支持 #5](https://github.com/DapengFeng/HSIO/issues/5)、[34 组漂移 #6](https://github.com/DapengFeng/HSIO/issues/6) 和 [参考系 #7](https://github.com/DapengFeng/HSIO/issues/7)。

## 2026-12-31 · HL-0000 · 规范初始化

- 建立 [Agent 工作规范](AGENTS.md) 和 [Heuristic System 设计](docs/HEURISTIC_SYSTEM.md)。限定纯 IMU、无神经网络、无梯度优化、共享 C++ 核心、ROS 1 / ROS 2 与 Pixi。
- 清点本地 TIO，记录参考缺口与时间异常，制定[按采集组和来源隔离的评测协议](docs/TIO_EVALUATION.md)。
- 增加 [GitHub 失败表单](.github/ISSUE_TEMPLATE/hl-failure.yml) 和 [轮次模板](docs/hl/TEMPLATE.md)。约定先登记失败再改进，每轮以 Git 提交和变更日志记录取舍。
- [初始化记录](docs/hl/HL-0000.md) 仅有文档与只读检查。没有算法试验、精度结论或应登记的 failure case。
