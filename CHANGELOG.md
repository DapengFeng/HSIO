# HSIO 变更日志

新轮次排在前面。每轮写日期、决定、变更、对照结果或未测原因、关联 GitHub Issue 和轮次记录。被拒绝的改动也留痕。完整流程见 [HL 工作流](docs/HL_WORKFLOW.md)。

## 2026-12-31 · HL-0000 · 规范初始化

- 建立 [Agent 工作规范](AGENTS.md) 和 [Heuristic System 设计](docs/HEURISTIC_SYSTEM.md)。限定纯 IMU、无神经网络、无梯度优化、共享 C++ 核心、ROS 1 / ROS 2 与 Pixi。
- 清点本地 TIO，记录参考缺口与时间异常，制定[按采集组和来源隔离的评测协议](docs/TIO_EVALUATION.md)。
- 增加 [GitHub 失败表单](.github/ISSUE_TEMPLATE/hl-failure.yml) 和 [轮次模板](docs/hl/TEMPLATE.md)。约定先登记失败再改进，每轮以 Git 提交和变更日志记录取舍。
- [初始化记录](docs/hl/HL-0000.md) 仅有文档与只读检查。没有算法试验、精度结论或应登记的 failure case。
