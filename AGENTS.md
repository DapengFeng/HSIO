# HSIO 的 Agent 工作规范

**当前为实现阶段。** 从 HL-0001 起，用 evo 评测 TIO，先建纯 IMU 对照，再按工单迭代。把轮次与失败 Issue 加入 [Project 17](https://github.com/users/DapengFeng/projects/17)，核对 Todo、In progress、Done 状态。项目公开，关联私有仓库的 Issue，不在公开草稿中复制内部明细。

## 开始前

1. 读 [系统设计](docs/HEURISTIC_SYSTEM.md)、[TIO 与评测协议](docs/TIO_EVALUATION.md)、[Issue 和 Git 流程](docs/HL_WORKFLOW.md) 及 [变更日志](CHANGELOG.md)。接着读最近一轮记录、当前保留版本和相关未解决 Issue。先查已失败的方向。
2. 核对 `git status --short --branch`、`git rev-parse HEAD` 和 `git remote get-url origin`。保护用户改动，只暂存本轮文件。每轮本地提交，推送、合并远程分支和发布版本另按用户指令执行。
3. 只读使用 `TIO_ROOT`，缺省为 `$HOME/data/TIO`。原始数据、真值、完整轨迹、本机路径、构建目录和密钥不进 Git 或 GitHub。日志用相对路径、内容摘要和最小复现说明。

## 用户指令与 human inspection

每收到用户的 HL 指令，登记收到时的轮次，在下一轮执行。将 `human inspection` 原样标在该轮 GitHub 进度 Issue 的标签、轮次记录、CHANGELOG 以及汇总 PR 的对应条目上。逐项写明指令、执行结果或阻塞原因。该标记只表示用户指令的来源，不代表用户已验收。历史记录按当时的条件保留。详见[工作流](docs/HL_WORKFLOW.md)。

## 不可放宽的边界

- 用 **C++** 实现核心、回放、评测和 ROS 1 / ROS 2 适配器。共用同一核心和策略。用 **Pixi** 管理依赖、隔离环境并提交锁文件。
- 全流程 **non-NN**。禁用神经网络、网络特征、教师网络、蒸馏和网络生成的伪标签。自 [HL-0025](docs/hl/HL-0025.md) 起允许非神经网络模型使用梯度和依赖导数的求解器。Agent 只在离线研发时读反馈、改软件。运行时不调用 Agent。
- 在线只看当前及过去的六轴 IMU、采样间隔和部署时已知的物理标定。禁止真值初始化、未来窗口、按数据集或文件名分支、按绝对时间识别轨迹、跨序列共享自适应状态。
- `train` 用于开发和分组验证。`eval` 用于冻结后的阶段审计。`test` 留作最终检验。任何来自留出集的反馈一旦参与改进，就要标记暴露，不能再用它证明盲测泛化。不得为了提高分数修改切分、对齐或失败分母。

## 每轮 Heuristic Learning

1. **先登记失败。** 收集上轮遗留及本轮复现的每个 failure case。在 [GitHub Issues](https://github.com/DapengFeng/HSIO/issues) 创建、补充或重开对应 Issue，取得真实 URL，再修改相关策略。一个 Issue 可以汇总同一机制的多例，每一例都要可追踪。未复现的异常也要标明证据等级。
2. **再做改进。** 从 Issue 选一个能被推翻的假设。复制 [轮次模板](docs/hl/TEMPLATE.md)，先写基线、反例、对照、预算、验收条件和回滚点。先保留会暴露问题的回放或测试，再改最小机制。
3. **验证并记录。** 用同一协议重跑基线、候选和消融，查旧回归、未见来源、尾部误差、覆盖率与耗时。新失败当轮登记，不能无记录地边改边试。无失败时如实记录零例。上线候选前检查能否删掉被替代的旧规则。
4. **用 Git 收尾。** 每轮都有独立的 `HL-NNNN`、`docs/hl/HL-NNNN.md`、[CHANGELOG.md](CHANGELOG.md) 条目和包含轮次号的结论提交。接受、拒绝、无结论和阻塞都要记录。将证据和提交回填 Issue。仅在修复进入默认分支且满足关闭条件后关闭。

**交接** 从最新结论和看板继续。未跑过的检查标为未执行。每个失败都先关联 Issue，再针对它改动。
