# BRIGHT2 骰子任务开发工作区

本项目在 EX001 / Quanta X1 Pro 上开发骰子任务。现在有两个入口：Agent 原子能力层用于分步感知、规划、执行和检查；原 Wall-X 人工同步入口用于模型动作实验。完整抓杯、贴桌摇骰、读点和 13 点游戏状态尚未实现。

## 给后续 Agent 的入口

在机器人主机 `/home/xr/workspace/BRIGHT2` 下启动 Codex，先读 [AGENTS.md](AGENTS.md)、[能力接口](docs/AGENT_API.md)、[骰子 SOP](docs/DICE_SOP.md) 和 [实际验证状态](docs/STATUS.md)。无需安装新 overlay 即可发现能力：

```bash
bash tools/agent.sh list
bash tools/agent.sh describe perception.locate_object
bash tools/agent.sh doctor
bash tools/agent.sh session start
```

默认会话只读。统一 JSON 接口已整合头部观测、骰盅/白骰定位、坐标变换、左臂到点/点动/单轴摇动规划、执行、夹爪、项目 home 及状态查询/停止。实际动作必须使用获准的运动会话并显式执行；任务判断尚缺的接口返回 `NOT_IMPLEMENTED`。双关节等独立试验保留原入口并在清单标明，不能当作已完成会话整合。会话结束规则、超时去重和逐步检查见上述两份文档。

## 原 Wall-X 手动同步路径

**当前可以复用机器人上完整的 Wall-X client，无需从零重写相机、状态采集和运动执行。** 用户已安装手动模式并运行实机；日志证实 API 返回后被夹爪范围检查拒绝，尚无手动模式成功执行的验证结果。

**已修复手动模式的闭合夹爪负值误拒绝及提前关闭通信对象的问题；新版需重新安装后生效。** 每轮人工输入 instruction，空回车复用上次指令；随后重新采样、预测 32 步，仅执行前 8 个模型步。入口、测试和接入限制见 [手动模式说明](docs/MANUAL_SYNC.md)。在 xr 项目目录运行 `.venv/bin/python -m bright2.offline` 可进行纯模拟交互。

实机持久配置在项目根目录 `config.local.json`（Git 忽略；模板 `config.example.json`）。填一次 API Key，并保存 `execute_steps`（默认 8，可选 1～32）、`use_history` 和 `home_on_stop`（默认退出回零），以后直接 `bash tools/run_manual_robot.sh`，只交互输入 instruction。配置修改在下次启动生效，不需重新安装；首次接入或程序升级仍需安装新版 overlay。

## 环境

| 项目 | 核对值 |
|---|---|
| 核对日期 | 2026-11-27，Asia/Shanghai |
| 主机 | `xr-msi-ex001-450` |
| 用户与地址 | `xr@10.230.24.20`；原操作电脑 SSH 别名为 `xr` |
| 项目位置 | `/home/xr/workspace/BRIGHT2` |
| 机器人 | EX001 / Quanta X1 Pro，x86，双六轴臂，G 夹爪 |
| API 本体标识 | `quanta_x1_pro/gripper-g` |
| 运行容器 | `ex001_client-robot_client-1` |
| 客户端镜像 | `acr-sz.x2robot.com/glcr/xr/delivery/proj/ex001/app/robot_client:ubuntu24.04-v00.13.16_bright` |
| 容器启动命令 | `ros2 launch x2robot_infer infer_with_dispatcher.launch.py` |
| 云端地址 | `wss://maas-api.x2robot.com/v1/vla/wallx` |

同机还有 `ex001_client-robot_perception_ops-1`，镜像是 `v00.13.15`；它不是本次核对的主推理 client 容器。

## 文档导航

- [Agent 工作入口](AGENTS.md)：后续 agent 的阅读顺序和开发约定。
- [Agent 能力接口](docs/AGENT_API.md)：能力矩阵、JSON 契约、持续会话、已有实现与占位接口。
- [骰子任务 SOP](docs/DICE_SOP.md)：六个场景的逐步流程、检查点、失败处理及当前阻塞。
- [当前状态](docs/STATUS.md)：已完成、缺口、后续开发建议。
- [架构和源码入口](docs/ARCHITECTURE.md)：数据流、关键转换、可复用模块。
- [Wall-X API 协议](docs/WALLX_API.md)：请求响应、同步与 RTC、harness 接入。
- [运行手册](docs/RUNBOOK.md)：环境检查、配置校验、云端联调、正式运行。
- [手动单步同步模式](docs/MANUAL_SYNC.md)：离线演练、8 步执行、可选客户端适配和待部署事项。
- [资料与证据](docs/references/README.md)：原始 PDF、可搜索文本、源码指纹。

## 骰盅单次定位

在 xr 项目目录运行 `bash tools/request_object_pose.sh`，获取新骰盅位姿并输出头部/双臂 neutral 坐标；默认 TCP 目标未配置。配置目标偏移后支持单臂只读逆解与轨迹预览，没有运动执行选项。使用现有 PoseBridge 服务，不需 Wall-X Key 或重新安装 overlay。见 [PoseBridge 接入说明](docs/POSEBRIDGE.md)。

## 左臂键盘摆位

在 xr 项目目录运行 `bash tools/keyboard_left_arm.sh --execute`：`w/s` 前后、`a/d` 左右、`r/f` 上下，默认每步 5 mm；`1`～`6` 选左臂关节，`[`/`]` 每次减/加 1°。`p` 看位置与甩腕方向检查，空格/`q`/Esc/Ctrl+C 停止退出并保留位置，不回 home。默认不加 `--execute` 只读检查。无需 API 或安装；右臂、头部和升降保持。`o` 张开左夹爪、`c` 闭合，`p` 可看夹爪反馈；位置运动不自动抓取，闭合不代表夹稳，退出不承诺持续夹持力。摆位并按 `c` 夹住骰盅后，可按 `k` 预览、`y` 在同一会话试摇，正常完成仍留在键盘界面并保留闭合命令；与独立甩腕入口共用默认参数和轨迹实现（当前 ±7°、请求 1.2 Hz、3 周期），带盅行为尚未实测。按键、限制及验证范围见 [键盘点动说明](docs/KEYBOARD_ARM.md)。

支持 `--target-left-neutral X Y Z` 输入左夹爪中心的绝对坐标（米），零偏移、不自动抓取。默认只读规划；加 `--execute` 后按 `g` 规划、看完预览按 `y` 执行，到位后仍可键盘微调。绝对到点默认让夹爪朝向沿“当前 TCP→目标点”的水平投影，并保持夹爪水平；只约束目标朝向，移动路径仍由 MoveIt 规划，预览显示航向和姿态变化；到位检查为 10 mm / 相对目标朝向 3°。可加 `--target-orientation keep` 保留旧的朝向策略及 10° 门限，小步点动不变。只复制定位输出的 `left_neutral`，不能混用相机或右臂坐标。

## 双关节空手摇动

J1 ±3° + J5 ±5°、1.3 Hz、三周期已实测；J1 指令延后 28 ms 后，两轴巡航过零时差约 2 ms。使用 `bash tools/test_two_joint_shake.sh` 只读预览，加 `--execute` 实际空手执行并切空闲；这是独立入口，尚未接入键盘 `k` 或验证带盅。参数、同步补偿与验证范围见 [双关节摇动说明](docs/TWO_JOINT_SHAKE.md)。

## 后续开发接入点

```text
相机与机器人状态 → xr client → 任务程序 harness → Wall-X API
机器人执行       ← xr client ← 完整动作轨迹     ← Wall-X API
```

需要使用 Wall-X 做分阶段动作预测时，可进一步接入任务 harness。当前已有 Agent 原子能力层、手动同步适配层和离线模拟器；Agent 层直接复用 ROS 能力，不是 WebSocket 代理。尚无完整骰子业务状态机和读点程序。

原始材料有版本混用和图片表格截断；以当前部署代码核对客户端行为，云端能力以实际 metadata 与响应验证。不要把客户端能发某个字段等同于云端已支持该字段。
