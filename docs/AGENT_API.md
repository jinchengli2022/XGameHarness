# Agent 原子能力接口

统一入口是主机仓库根目录的 `bash tools/agent.sh`，也可运行 `python3 -m bright2.agent`。发现能力不依赖 ROS、Docker、API Key 或机器人。机器可读的唯一清单是 `bright2/capabilities/registry.py`；本文说明组合方式，不把示例当成实机验证。

## Case 1 新增闭环（2026-11-28）

`bash tools/agent.sh case1 --help` 提供 setup/preview/status/plan/execute/confirm。采用用户确认的现场人工监督模式：九段路线完整只读预检成功后，按十二步逐项规划、执行、人工验收。Case 1 使用 left_neutral，不要求 table 坐标系或标记。完整命令及物体几何字段见 [Case 1 测试手册](development/CASE1_TEST.md)。

新增 `task.case1.*` 六个接口；`dice.select_white`、`cup.plan_grasp`、`cup.grasp`、`grasp.verify`、`cup.cover_die`、`motion.plan_linear`、`cup.reveal`、`cup.place` 已从占位改为实际实现。它们的参数已明确收紧为现场测量/人工证据/本会话计划 ID；旧占位参数不能继续使用。当前对外契约快照为 capabilities-v3（移除 Case 1 table 依赖），未涉及的原接口仍与 v1 一致。

人工结果标为 `human_operator`，Case 1 完成仍返回 `autonomous_task_verified=false`。夹爪原接口的 `grasp_confirmed=false` 不变。任务活动时禁止从基础运动/夹爪接口绕过任务阶段。任务失败/停止后不自动恢复或松手。

`dice.select_white` 是新鲜白骰位姿与现场人工身份确认；不声称已经实现自主桌面分割或颜色识别。`robot.state` 新增 `left_tcp_neutral`，用于明确 TCP 与模型抓取关系。

## 首次阅读和只读检查

```bash
cd /home/xr/workspace/BRIGHT2
bash tools/agent.sh list
bash tools/agent.sh describe perception.locate_object
bash tools/agent.sh describe motion.plan_target
bash tools/agent.sh doctor
bash tools/agent.sh session start
```

保存最后返回的 `data.session_id` 为 `SID`。默认会话只读，启动会订阅真实反馈、读取接口与参数、取得共用互斥锁；不使能、不切模式、不发运动或夹爪命令。必须从 mode 1 空闲启动，不能接管正在运行的键盘/Wall-X 会话。

```bash
# SID 必须来自本次 session start，不要抄历史 session_id。
bash tools/agent.sh session status "$SID"
bash tools/agent.sh call robot.state --session "$SID" --request-id state-1
bash tools/agent.sh call observation.capture --session "$SID" --request-id image-1
bash tools/agent.sh session close "$SID" --request-id close-1
```

每次调用的标准输出是一行 JSON，诊断在标准错误；`--help` 是普通帮助文本。不要从终端中的中文诊断猜成功。默认调用等待 300 秒，可设 `--wait-seconds 0..600`；超时不撤销已提交请求。PoseBridge 调用使用其独立配置超时，当前不使用这个等待参数。

## 能力清单与真实边界

`implementation=available` 表示统一接口已实现，**不表示新适配层已完成带物体实机验收**。测试和现场证据以 [STATUS](STATUS.md) 为准。

| 能力 | 接入状态 | 已复用的实现及边界 |
|---|---|---|
| `robot.state` | available | 模式、关节、左 TCP FK、夹爪、标定/模型指纹；FK 不是外部量测 |
| `observation.capture` | available | 新头部 JPEG、CameraInfo、同步双臂反馈，状态时间差 ≤80 ms；尚无图像语义判断 |
| `perception.locate_object` | available | 外部 PoseBridge 单次请求，选择 `dice_cup` / `white_die`，输出相机和两臂 neutral 位姿；没有点数 |
| `frames.transform` | available | 同一候选标定内的点/位姿变换；须给 `calibration_id`，不会产生运动目标或保证可达 |
| `motion.plan_target` | available | 左 TCP 的 left_neutral 绝对点规划，零偏移；auto 朝向为起终点水平连线，keep 保留旧策略 |
| `motion.plan_jog` | available | 原键盘小步平移/关节点动；平移轴是 base_link，不是相机或桌面轴 |
| `motion.plan_wrist_shake` | available | 原 J5 单轴共享规划、限值及反馈检查；没有贴桌、夹稳、骰子未飞出检查 |
| `motion.plan_home` | available | 原项目 home：双臂关节零位 → lift 0.40 m → head pitch 0.24/yaw 0；仅空手显式计划 |
| `motion.execute` | available | 执行本会话一次性计划；共享既有控制与到位检查 |
| `gripper.command` | available | 左 G 夹爪 open/close；始终 `grasp_confirmed=false`，堵转闭合不是抓稳 |
| `session.status` / `request.status` | available | 查询会话及请求，不触发重放 |
| `session.stop` / `session.close` | available | 停止与释放会话是分开的生命周期动作；均不自动 home |
| `legacy.two_joint_shake` | legacy_entrypoint | 已有 J1/J5 独立空手试验及 28 ms 补偿；尚未并入持续夹持会话 |
| `legacy.reciprocate` / `legacy.aruco_reach` | legacy_entrypoint | 原平移往复和双臂到码/回零试验 |
| `legacy.camera_calibration` | legacy_entrypoint | 相机采集和标定求解 |
| `legacy.wallx_manual` | legacy_entrypoint | 原人工同步 Wall-X；活动 overlay 版本另查，不能与新会话同时控制 |

`legacy_entrypoint` 可通过 describe 找到源码入口，但 `agent call` 明确返回 `LEGACY_ENTRYPOINT`，不会替 agent 启动有独立清理流程的脚本。继续使用它们时，先结束新会话，再读相应说明。原脚本的默认行为不同，尤其 `home_robot.sh` 无参数实际运动。

以下接口已经登记输入 schema、类别和阻塞原因，调用返回 `status=not_implemented` / `error.code=NOT_IMPLEMENTED` / `executed=false`（退出码 4）；不会返回假数据、不会回退到 Wall-X 猜动作：

| 待实现接口 | 缺少的任务能力 |
|---|---|
| `cup.upright` | 侧倒骰盅扶正及杯口朝向检查 |
| `cup.shake_on_table` | 贴桌往复至少两次，受控接触和负载检查 |
| `dice.read_top_face` / `roll.verify` | 静止白骰顶面点数及整轮投掷合规证据 |
| `game.commit_roll` / `game.decide` | 去重账本、累计/爆分及明确的继续停止策略 |
| `speech.announce` / `task.recover` | 可信结果播报、现场核对后的业务恢复 |

## 输入输出契约

先运行 `describe NAME` 读取精确 `input_schema`、`effect`、`requires_execute`、`success_checks`、`limitations` 和 `validation`。输入拒绝多余字段、NaN/Infinity、布尔冒充数值、非法 frame。请求 ID 为 1～80 位 ASCII 字母/数字/下划线/连字符，首位必须是字母或数字；不要把文件路径作为 ID。

所有结果共用 `schema_version=1`：

```json
{
  "schema_version": 1,
  "request_id": "plan-example",
  "capability": "motion.plan_jog",
  "status": "planned",
  "executed": false,
  "checks": {"planning": "passed", "task": "unknown"},
  "data": {"plan_id": "p-example", "valid_for_s": 60, "state_revision": 0},
  "error": null
}
```

上面只是字段示意；不能执行示例 ID。结果常带 `session_id` 和主机绝对路径 `artifacts`。`data.artifact` 是会话容器目录内的相对路径。完整轨迹、反馈和图像在 artifact，避免把长数组全塞入 agent 上下文。

| status / 退出码 | Agent 应如何解释 |
|---|---|
| `observed` / 0 | 观测通过该接口的检查；不等于任务目标成立 |
| `planned` / 0 | 只生成计划，尚未执行 |
| `succeeded` / 0 | 当前接口完成；动作完成不等于抓住/罩住/摇骰合规 |
| `rejected` / 2 | 条件或参数不满足，不能继续依赖这一步 |
| `failed` / 1 | 尝试失败；检查 `executed`、停止结果和会话 fault |
| `unknown` / 3 | 结果未证实；先查请求，禁止新 ID 重做同一运动 |
| `not_implemented` / 4 | 代码明确缺能力；SOP 在此阻塞 |

`executed=true` 表示可能已开始控制操作，包括使能；不是“完整运动成功”。`executed=null` 表示客户端不能确认。`checks` 中的 `unknown` 不得被成功退出码覆盖。`gripper.command` 的 `close_not_fully_reached` 返回 `unknown`，保留闭合意图但不确认抓稳。

## 会话、规划和动作

授权执行的任务才使用 `session start --allow-motion`。该参数本身仍不发运动；每个实际运动还必须带 `--execute` 和明确的 `--request-id`。这是接口执行门禁，不能替代当前用户任务的授权范围，也无需对已经授权的相同步骤反复询问。

先 `motion.plan_*`，检查 JSON 和轨迹，再 `motion.execute`。执行输入仅含本次返回的 `plan_id`，不能传任意轨迹文件：

```bash
# 以下只规划，不运动。检查本次结果后，才可在已授权的运动会话里执行其 plan_id。
bash tools/agent.sh call motion.plan_jog --session "$SID" \
  --request-id plan-up-1 --input '{"key":"r","step_mm":5}'

# 运动命令结构示意，PLAN 必须来自上一步真实结果。
# bash tools/agent.sh call motion.execute --session "$SID" \
#   --request-id move-up-1 --execute --input "{\"plan_id\":\"$PLAN\"}"
```

计划 60 秒有效，绑定会话、状态版本、起始关节/夹爪位置和标定。开始新规划、发夹爪命令、开始物体观测、执行或停止都会使旧计划失效。源码/候选标定/厂家关节限值发生变化后不能执行旧会话的运动。服务端在产生控制副作用前消耗计划、写请求日志；同一 ID + 同一请求返回原记录，不重执行，不同内容复用 ID 被拒绝。服务器不自动恢复旧会话目录。

同一会话只有一个活动请求，忙时返回 `BUSY`，普通动作不排队；状态查询和停止可在动作运行中提交。CLI 被 Ctrl+C、网络超时或 SSH 断开不等于机器人停止：

```bash
bash tools/agent.sh request status "$SID" move-up-1
bash tools/agent.sh session status "$SID"
bash tools/agent.sh session stop "$SID" --request-id stop-1
```

停止请求也必须等到结果并检查 `idle_confirmed`。停止/故障使会话不能继续运动；检查现场后关闭，重新建会话和观测，不沿用旧计划。`session.status` 的状态是缓存，必须查看 `cache_age_s` 与 `cached_robot_state.feedback_cache_age_s`；回退到磁盘记录时 `live=false`。软件停止依赖 ROS/控制器可用，不代表通信失联时保证停住或保持负载。

停止保留夹爪控制器，不自动张开、不回零。关闭会话可能停用本会话激活的夹爪控制器；有闭合意图且尚未成功张开时，必须确认物体已支撑，再用 `session close ... --object-supported`。这个声明不等于传感器验收，不能为了通过门禁随便填。不能无条件在 `finally` 中自动 close、open 或 home。旧 Wall-X `home_on_stop=true` 的用户要求和原 mode 11 退出行为不受影响。

## 感知、坐标与时效

```bash
bash tools/agent.sh call perception.locate_object --session "$SID" \
  --request-id cup-observe-1 --input '{"object":"dice_cup"}'
bash tools/agent.sh call perception.locate_object --session "$SID" \
  --request-id die-observe-1 --input '{"object":"white_die"}'
```

这会发起新的真实 PoseBridge 推理，仍不发机器人动作。读取根目录配置的 `posebridge` 段，忽略 TCP 目标偏移；不发送 Wall-X Key。始终由同一持久会话监测机器人，因此实现上可以在本会话已启用且保持夹爪时取观测，不另起旧 mode 1 worker。夹持期间的实机联调尚未验证。

默认 `require_depth=true`，必须 `pose_validation.status=accepted`；无检测、无位姿、未验证的深度、错误对象、过期/旧帧、状态不同步、机器人移动都会拒绝。显式 `require_depth=false` 只适合诊断，不能据此在 SOP 中跳过物体定位质量检查。返回 `object_frames`、`target.status=not_configured`、观测时间与年龄、`calibration_id`、`depth_verified`；杯中心/开口方向存在时额外保留且检查有限值/单位向量。杯底模型原点、杯中心、杯口、夹持点和 TCP 是不同的点。

相机转换要求 lift=0.40 m、head pitch=0.24 rad/yaw=0，并校验厂家标定源指纹。`frames.transform` 只接受 `head_camera`、`left_neutral`、`right_neutral`，必须提供该会话 `calibration_id` 和 `point_m` / `pose` 二选一。位姿矩阵采用米和刚体齐次变换；点输出是米。不要混用旧 `FrameSnapshot` 厂家变换链。当前候选标定的物理精度仍需任务验收。

重用观测请求 ID 会返回历史结果（`replayed_observation=true`），不能把它当成新帧；新观测用新 ID。物体/头部/升降移动、遮挡恢复、揭盅或人为干扰后，原观测都不能直接作为实时目标。当前通用到点接受显式数值坐标，不自动绑定物体身份和时效，Case 1 必须使用已测量的 T_cup_tcp，不得把物体原点直接当抓取点。

## 代码与扩展

| 文件 | 职责 |
|---|---|
| `bright2/capabilities/registry.py` | 能力名、输入 schema、可用程度、证据边界；发现唯一来源 |
| `bright2/contracts.py` / `agent/cli.py` | 严格 JSON、结果格式、CLI 参数与退出码 |
| `agent/client.py` / `execution/rpc.py` | 源码固定的会话打包、Docker/Unix socket RPC、观测编排及 artifact 导出 |
| `execution/session.py` | 控制器所有权、互斥、请求日志、并发查询和停止 |
| `execution/dispatcher.py` | 不依赖 ROS 的一次性规划、执行门禁、失效及故障状态机 |
| `adapters/ex001/context.py` / `capabilities/*.py` | ROS 适配；调用原 keyboard/pose/trajectory/gripper/home 内核 |

会话材料在主机 `.build/agent/sessions/<session_id>/`，容器 `/tmp/bright2-agent-<session_id>/`。会话运行期间不要删除目录或杀进程来“清理”；先走停止/关闭检查。该工具不安装 overlay、不修改厂商源码、不重启服务。

实现新能力时：先定义输入、坐标/单位、前置条件、成功的可测证据与失败恢复；在 backend 或独立纯模块实现，并保持 engine 单一控制所有权；补充离线失败路径和请求去重测试；随后做只读联调、获准的实机验收。在 catalog 中改状态，同时更新 SOP/STATUS。未实施或未测试的维度继续标明未知。不要把 `game.*` 业务账本、请求日志、Wall-X 观测历史或 RTC 队列合并成一个状态。

Case 1 的 pregrasp_offset_neutral_m 明确使用 left_neutral；提升方向通过运动学链转换自 base_link +Z。支撑高度由初始杯口位姿和现场确认的同一水平支撑条件推导，不是独立测桌结果。现场人员检查环境余量。独立 motion.plan_linear 接受 frame=base_link/left_neutral、delta_m、calibration_id，不接受 table_id。
