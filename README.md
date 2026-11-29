# BRIGHT2：机器人原子能力

本副本用于骰盅任务的五阶段 harness，并提供独立的阶段 0 复位入口。

- `state/` 存放阶段 0–5 的 Shell 入口，`atomic/` 按阶段组织动作。
- `src/bright2/` 实现运动、视觉等原子接口；`calibration/` 保存本机标定。
- 复位时运行 `bash state/00_release_and_home.sh`，先张开所选夹爪，再执行双臂和身体回零。
- 阶段 1 在主机终端运行 `bash state/01_grasp_cup.sh`，按提示选臂。先定位白骰和骰盅，再张爪、进近并闭合。
- 阶段 2 运行 `bash state/02_cover_dice.sh`，按阶段 1 保存的白骰位置罩骰，阶段 3 运行 `bash state/03_shake_cup.sh` 沿桌面移盅到中线、侧向重抓，再双关节摇盅。均选择阶段 1 的持盅臂。
- 阶段 4 运行 `bash state/04_reveal_and_read_dice.sh` 抬盅、侧移并读点，保持夹持。阶段 5 单独运行 `bash state/05_replace_cup.sh`，重新定位白底黑点骰子并罩住新位置，再张爪等待 0.5 秒让骰盅自然落桌、原位闭爪；红底白字骰子为干扰项。
- [阶段清单、参数与退出码](docs/HARNESS.md)
- [工作空间观测台](docs/DASHBOARD.md) · 机械臂主机端口 8894。

## 固定头部相机的 URDF 坐标快照

机器人头部、升降/腰部放到本次工作姿态后，运行一次：

```bash
bash tools/calibration/update_urdf.sh
```

脚本只读取运行中的 `robot_description`、`/joint_states` 和头部 CameraInfo，
保存 `calibration/urdf-fixed.json`；不需要 ArUco，不使能、不运动、不要求机械臂回零。
随后启动的前台阶段默认使用这份快照；不会回退到旧 ArUco 拟合文件。
运动期间保持头部和升降/腰部不动。改变这些姿态或 URDF 后重新运行；
新的阶段运行会读取更新后的标定快照。

`head_camera` 表示 RGB 光学坐标系 `camera_head_front_color_optical_frame`，
与左右臂 neutral 坐标互通，没有 table 坐标系。相机外参来自 URDF；
夹爪中心仍取厂商 `gripper_tcp.yaml`，不把夹爪基座或指尖当 TCP。
这是模型计算的几何关系，不能把离线一致性验证当成实际定位精度验收。
采集记录及上一份快照备份在 `.build/urdf-calibration/`。


EX001 / Quanta X1 Pro x86、双 G 夹爪。真机目录 `/home/xr/code/harness`。
阶段的选臂与动作顺序由终端输入和对应的 atomic 模块确定。终端实时显示步骤、耗时和反馈，最后输出一条 JSON。

先读 [AGENTS.md](AGENTS.md)、[当前状态](docs/STATUS.md)，再查 [能力清单](docs/CAPABILITIES.md) 和 [接口协议](docs/AGENT_API.md)。

```bash
bash tools/agent.sh list
bash tools/agent.sh describe motion.plan_linear
bash tools/agent.sh doctor
```

- 观察：状态、相机、PoseBridge 位姿、坐标转换。
- 控制：左右臂到点、点动、直线（可持物）、J5 摇动、双臂与身体回零、夹爪。
- 可靠执行：只读默认、显式授权、一次性计划、串行、反馈校验、请求去重、停止与关闭。

[Case 1 参考 SOP](docs/tasks/dice/CASE1_CODEX.md) 不增加任务 ID 或确认接口。点数读取已接入；完整骰子游戏和贴桌摇骰尚未实现；J5 摇动不是这些功能的验收。

配置只读取已忽略的根目录 `config.local.json`；[示例](config.example.json) 仅列当前 PoseBridge 配置。不会读取或迁移 home 下的旧配置。
标定资产在 `calibration/`；采集/求解维护工具在 `tools/calibration/`；保留键盘调试和独立 home，见 [开发运行说明](docs/development/RUNBOOK.md)。

源码结构见 [架构](docs/ARCHITECTURE.md)。旧 Wall-X 手动推理、实验流程和历史资料可从清理前提交 `fd60e08` 查看；运行中的厂商容器与 overlay 未被卸载或改写。
