# BRIGHT2 骰子任务开发工作区

本项目计划在 Quanta X1 Pro 上利用 Wall-X 预测动作，并由已有机器人 client 执行，继续开发骰子相关任务。骰子识别、抓取、投掷、点数判断和任务完成条件尚未确定；它们是待选择的功能方向，不是现有功能。

**当前可以复用机器人上完整的 Wall-X client，无需从零重写相机、状态采集和运动执行。** 此次交接已经核对 PDF 与安装代码，并通过同步启动配置的 `--dry-run`。尚未完成真实 API 推理或实机任务验证。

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
- [当前状态](docs/STATUS.md)：已完成、缺口、后续开发建议。
- [架构和源码入口](docs/ARCHITECTURE.md)：数据流、关键转换、可复用模块。
- [Wall-X API 协议](docs/WALLX_API.md)：请求响应、同步与 RTC、harness 接入。
- [运行手册](docs/RUNBOOK.md)：环境检查、配置校验、云端联调、正式运行。
- [资料与证据](docs/references/README.md)：原始 PDF、可搜索文本、源码指纹。

## 后续开发接入点

```text
相机与机器人状态 → xr client → 任务程序 harness → Wall-X API
机器人执行       ← xr client ← 完整动作轨迹     ← Wall-X API
```

直接调用云端可先验证基础动作能力。需要识别骰子状态、分阶段执行、判断完成或记录实验时，再加入 harness。当前仓库没有运行中的 harness、模型服务或骰子识别程序。

原始材料有版本混用和图片表格截断；以当前部署代码核对客户端行为，云端能力以实际 metadata 与响应验证。不要把客户端能发某个字段等同于云端已支持该字段。
