# BRIGHT2：机器人原子能力

EX001 / Quanta X1 Pro x86、双 G 夹爪。真机目录 `/home/xr/workspace/BRIGHT2`。
Codex 读图、判断与编排；仓库只提供 15 个已接入的原子接口，不维护骰子任务状态机或空业务接口。

先读 [AGENTS.md](AGENTS.md)、[当前状态](docs/STATUS.md)，再查 [能力清单](docs/CAPABILITIES.md) 和 [接口协议](docs/AGENT_API.md)。

```bash
bash tools/agent.sh list
bash tools/agent.sh describe motion.plan_linear
bash tools/agent.sh doctor
```

- 观察：状态、相机、PoseBridge 位姿、坐标转换。
- 控制：左右臂到点、点动、直线（可持物）、J5 摇动、双臂与身体回零、夹爪。
- 可靠执行：只读默认、显式授权、一次性计划、串行、反馈校验、请求去重、停止与关闭。

[Case 1 参考 SOP](tasks/dice/CASE1_CODEX.md) 不增加任务 ID 或确认接口。完整骰子游戏、点数读取、贴桌摇骰尚未实现；J5 摇动不是这些功能的验收。

配置只读取已忽略的根目录 `config.local.json`；[示例](config.example.json) 仅列当前 PoseBridge 配置。不会读取或迁移 home 下的旧配置。
标定资产在 `calibration/`；采集/求解维护工具在 `tools/calibration/`；保留键盘调试和独立 home，见 [开发运行说明](docs/development/RUNBOOK.md)。

源码结构见 [架构](docs/ARCHITECTURE.md)。旧 Wall-X 手动推理、实验流程和历史资料可从清理前提交 `fd60e08` 查看；运行中的厂商容器与 overlay 未被卸载或改写。
