# HSIO · 用启发式系统做 IMU 里程计

本项目要回答一个可检验的问题。只给出按时间到达的三轴角速度和三轴比力，同一套可解释的规则能否在不同设备、安装方式和运动条件下，稳定降低相对位移与姿态漂移？

**当前处于实现阶段。** 用 C++ 和 Pixi 建立纯 IMU 基线，以 evo 评测。[Project 17](https://github.com/users/DapengFeng/projects/17) 跟踪实验与失败修复。ROS 1 和 ROS 2 共享核心。开发、标定、调参和运行全程禁用神经网络。自 [HL-0025](docs/hl/HL-0025.md) 起允许梯度优化。

回放和两套节点默认使用 `c3`。在 [TIO 开发集](docs/hl/HL-0016.md) 上，10 秒平移 RPE 宏平均为 23.80 m，静止对照为 28.99 m，纯惯导传播为 9050.42 m。仍有 26/35 个采集组落后于静止对照，尚不能证明跨设备泛化。显式指定 `b0` 或 `b1` 可复现两个对照。

显式选择 [HL-0024](docs/hl/HL-0024.md) 的 `g2` 可复现 21.50 m 的开发结果。它在 35 个采集组中有 10 个优于静止对照。仍需处理真实转弯时的姿态误修正。

## 从这里开始

| 要做的事 | 入口 |
| --- | --- |
| 接手当前工作，确认可做与不可做的事 | [AGENTS.md](AGENTS.md) |
| 在 Pixi 内构建、回放、评分和配对比较 | [运行指南](docs/RUNNING.md) |
| 接入 ROS 1 Noetic 或 ROS 2 Jazzy，核对时间、坐标与输出 | [ROS 节点与回环测试](docs/ROS.md) |
| 理解状态、规则、观测边界和工程接口 | [Heuristic System 设计](docs/HEURISTIC_SYSTEM.md) |
| 查本地数据缺口、划分、指标和泛化判据 | [TIO 数据与评测](docs/TIO_EVALUATION.md) |
| 将每个失败转为 GitHub Issue，做下一轮改进 | [HL 工作流](docs/HL_WORKFLOW.md) · [Issue 表单](.github/ISSUE_TEMPLATE/hl-failure.yml) |
| 开始或复查一轮实验 | [轮次模板](docs/hl/TEMPLATE.md) · [变更日志](CHANGELOG.md) · [GitHub Issues](https://github.com/DapengFeng/HSIO/issues) |

数据根目录默认取 `$HOME/data/TIO`，允许通过 `TIO_ROOT` 指定其他只读副本。当前清点到 518 个 IMU 文本文件，真值可用性因来源而异。文件数不能直接当作可评分轨迹数。

## 一轮改进如何留下证据

完整回放发现失败 → 建立或更新 Issue → 冻结假设和验收条件 → 先做失败回归 → 修改一项机制 → 同协议复测和消融 → 接受或拒绝 → 提交 Git 与变更日志 → 回填 Issue。

[HL-0000](docs/hl/HL-0000.md) 登记初始规范和数据清点。[HL-0001](docs/hl/HL-0001.md) 建立对照与评测。
