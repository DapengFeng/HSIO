# HSIO · 用启发式系统做 IMU 里程计

本项目要回答一个可检验的问题。只给出按时间到达的三轴角速度和三轴比力，同一套可解释的规则能否在不同设备、安装方式和运动条件下，稳定降低相对位移与姿态漂移？

**当前阶段为规范设计。** 尚无里程计实现、Pixi 环境、ROS 节点或精度结果。后续实现采用 C++，由 Pixi 管理依赖，ROS 1 和 ROS 2 共享核心。开发、标定、调参和运行全程禁用神经网络与梯度优化。

## 从这里开始

| 要做的事 | 入口 |
| --- | --- |
| 接手当前工作，确认可做与不可做的事 | [AGENTS.md](AGENTS.md) |
| 理解状态、规则、观测边界和工程接口 | [Heuristic System 设计](docs/HEURISTIC_SYSTEM.md) |
| 查本地数据缺口、划分、指标和泛化判据 | [TIO 数据与评测](docs/TIO_EVALUATION.md) |
| 将每个失败转为 GitHub Issue，做下一轮改进 | [HL 工作流](docs/HL_WORKFLOW.md) · [Issue 表单](.github/ISSUE_TEMPLATE/hl-failure.yml) |
| 开始或复查一轮实验 | [轮次模板](docs/hl/TEMPLATE.md) · [变更日志](CHANGELOG.md) · [GitHub Issues](https://github.com/DapengFeng/HSIO/issues) |

数据根目录默认取 `$HOME/data/TIO`，允许通过 `TIO_ROOT` 指定其他只读副本。当前清点到 518 个 IMU 文本文件，真值可用性因来源而异。文件数不能直接当作可评分轨迹数。

## 一轮改进如何留下证据

完整回放发现失败 → 建立或更新 Issue → 冻结假设和验收条件 → 先做失败回归 → 修改一项机制 → 同协议复测和消融 → 接受或拒绝 → 提交 Git 与变更日志 → 回填 Issue。

首次建基线之前没有算法成绩。[HL-0000](docs/hl/HL-0000.md) 只登记规范、数据清点和后续验证入口。
