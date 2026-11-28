# BRIGHT2：面向 Agent 的机器人原子能力

工作目录：`/home/xr/workspace/BRIGHT2`。EX001 / Quanta X1 Pro x86、双 G 夹爪。Codex 直接组合定位、读图、运动、夹爪等原子能力；左右臂由调用方显式选择。

[Case 1](tasks/dice/CASE1_CODEX.md) 只是参考 SOP，不是后端任务程序。没有 Case 1 的 setup/阶段锁/确认接口，不要求任务 ID 或尺寸配置表。单独抓盅不依赖白骰定位；持物直线运动也不绑定任何 Case。完整 13 点游戏尚未实现，实机验收情况见 STATUS。

Agent 先读 [AGENTS.md](AGENTS.md) 和 [当前状态](docs/STATUS.md)，查询所需能力，再按 [骰子 SOP](tasks/dice/SOP.md) 逐步执行和检查。

```bash
bash tools/agent.sh list
bash tools/agent.sh describe perception.locate_object
bash tools/agent.sh doctor
```

`session start` 默认只读。运动需要已授权的运动会话、明确的执行参数和请求 ID。超时先查原请求，不重放未确认动作。停止与关闭分离，有可能夹持物体时先确认支撑；具体规则见 [接口协议](docs/AGENT_API.md)。

| 目录 | 内容 |
|---|---|
| `bright2/agent/` | CLI、主机请求客户端 |
| `bright2/capabilities/` | 能力定义和处理函数 |
| `bright2/execution/` | 会话、门禁、一次性计划、请求日志和 RPC |
| `bright2/core/` | 共用几何、标定与运动算法 |
| `bright2/adapters/` | EX001、PoseBridge、Wall-X 接口 |
| `experiments/` | 键盘、ArUco、摇动与标定实验 |
| `tasks/dice/` | SOP、任务所需能力声明 |
| `tests/` | 单元、契约、集成测试及固定证据 |

[自动生成的能力目录](docs/CAPABILITIES.md) · [架构与维护](docs/ARCHITECTURE.md) · [旧入口说明](docs/development/LEGACY_ENTRYPOINTS.md)

配置仍在根目录 `config.local.json`，忽略且不提交；模板为 `config.example.json`。标定资产保留在 `calibration/`，运行产物在 `.build/`。开发脚本统一位于 tools/dev/，旧 Python 转发入口已移除；Agent 的能力名称、参数与调用命令保持稳定。
