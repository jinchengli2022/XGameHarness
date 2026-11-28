# 架构与维护

Agent 调用链：`tools/agent.sh → agent.cli → agent.client → execution.session → execution.dispatcher → capabilities → core / adapters`。能力发现只导入 metadata 和标准库，不初始化 ROS 或读取密钥。

## 职责与依赖

| 路径 | 职责 |
|---|---|
| `bright2/contracts.py` | 请求/结果、校验、错误与原子 JSON 写入 |
| `bright2/capabilities/*.py` | 按领域定义能力；registry 汇总，schema 提供公共类型 |
| `bright2/capabilities/*.py` 中的函数 | 定义与实现同置；重依赖在调用时导入，发现能力只需标准库 |
| `bright2/adapters/ex001/context.py` | 唯一 ROS 上下文、共享状态、监视、启用/停止/关闭；向 handler 委派能力 |
| `bright2/execution/dispatcher.py`、`guards.py` | 分发、执行门禁与故障处理 |
| `bright2/execution/plans.py`、`journal.py` | 一次性有时效的计划；持久请求记录与去重 |
| `bright2/execution/session.py`、`rpc.py` | 主线程 ROS、独立 RPC 线程、并发查询/停止 |
| `bright2/core/` | 共用坐标、FK/IK、轨迹、验收与标定计算 |
| `bright2/adapters/ex001/` | ROS 状态/相机、机械臂、身体与夹爪适配 |
| `bright2/adapters/posebridge/` | 外部定位客户端、响应质量和配置 |
| `bright2/adapters/wallx/` | 原手动同步协议、overlay 生命周期及厂商兼容 |
| `experiments/` | 人工交互、独立试验、标定采集/求解入口 |

core 不导入 adapters、Agent 或 experiments；它的运动规划函数接收调用方提供的机器人对象，部分轨迹构造仍使用延迟导入的 ROS 消息类型，尚未替换为独立轨迹 DTO。这个边界保留了既有数值与轨迹行为。EX001 适配层承载共用机器人类，Agent 不继承实验脚本中的类。

实验位于仓库根目录 experiments；独立实验及 overlay 打包显式携带它，Agent 会话仅打包 bright2，不携带实验代码。人工实验和 Agent 共用算法及适配器，保持各自已定义的生命周期。独立双轴试验没有因代码迁移而升级为持续会话能力。

## 兼容与维护

旧 Python 转发模块和 compat 目录已移除，全部内部引用及 overlay 生成器使用实际模块路径。开发脚本统一迁至 tools/dev/；原 tools 根目录仅保留 agent.sh。Agent 稳定的能力名和输入/结果契约继续保持；独立工具的路径已改变，见 development/MIGRATION.md。活动容器中原 overlay 没有被安装、改写或重启。

新能力在所属领域模块定义 schema、效果、检查与状态，实现函数与契约放在同一领域模块，调用必须经过 dispatcher；通用生命周期改变在 execution 中实现。未实现接口继续返回 NOT_IMPLEMENTED。能力参考由 `python3 tools/dev/generate_capabilities.py` 生成，精确协议通过 describe 查询。

任务声明 `tasks/dice/task.json` 只声明所需能力，不是自动动作脚本；SOP 是 Agent 的检查流程。游戏状态、模型历史、RTC 队列、请求日志保持分离。

## 验证与资料

运行 `BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" .venv/bin/python -m unittest discover -s tests -v`。unit 验证计算与旧行为，contract 验证能力、会话与依赖边界，integration 核对厂商函数和入口。固定的 `tests/fixtures/capabilities-v1.json` 来自重构前提交，防止搬迁时悄然改变对外契约。

当前验证范围见 [STATUS](STATUS.md)，历史见 [归档](history/2026-11-28-before-package-refactor.md)。厂商 client 的数据流及协议仍见 [WALLX_API](development/WALLX_API.md)、[MANUAL_SYNC](development/MANUAL_SYNC.md) 和 [RUNBOOK](development/RUNBOOK.md)。

## Case 1 人工监督闭环

`capabilities/task.py` 保存 Case 1 契约、不可变任务几何、逐步状态机和人工证据；cup/dice 模块定义对应领域能力。`core/motion/case1.py` 是纯几何，`core/motion/cartesian.py` 复用 ArmPlanner 生成分段固定姿态路线并检查插值路径。context 路由请求并监视检查点漂移，dispatcher 继续统一提供计划失效、执行门禁和故障处理。CLI 的 case1 子命令只做串行封装，无自动运动或自动确认循环。

整条路径 preview 不产生可执行计划；每个真实阶段重新规划并消费一次性 plan_id。任务产物复用 executions/ 与 plans/，不增加第二个控制进程。人工检查保存为 human_operator，机器反馈和物理验收不会混为同一事实。完整 13 点任务仍 executable=false；task.json 的 cases.1 标记 operator_supervised 可执行。

Case 1 的物体和目标姿态使用 left_neutral，执行时通过已有 base_arm @ kin.zero 转到 base_link。提升方向来自 base_link +Z。初始静置杯口提供支撑高度参考；现场人员确认共同水平支撑、物体身份和环境余量。
