# 架构与现有代码入口

## 职责划分

Wall-X API 根据图像、机器人状态和任务指令预测动作。机器人 client 负责采集、协议转换、插值、控制和循环调度。本仓库新增 `bright2.agent` 作为 Agent 可调用的原子能力层，直接复用已有 ROS/几何/运动内核；它不是 WebSocket 代理，也尚未实现骰子业务状态机。

## Agent 原子能力层

```text
Codex 阅读 AGENTS / AGENT_API / DICE_SOP
  → tools/agent.sh → catalog/contracts：发现、schema 和效果类别
  → host：固定源码/标定/限值副本，启动独立容器内会话
  → Unix socket RPC → server：请求去重/日志、互斥所有权、并发查询/停止
  → engine：计划有效期和状态版本、执行门禁、故障状态
  → backend → 原 keyboard_arm / left_gripper / keyboard_shake / desktop_home
            → 原相机采集、object_pose / object_pose_preview、候选标定
  → ROS 反馈检查 → 结构化结果 + artifact → Codex 决定下一步
```

ROS 只在 server 主线程访问，RPC 线程不直接操作机器人。会话持续占用原 `/tmp/bright2-aruco-reach.lock`，正常动作完成后不自动退出/松爪。主机 PoseBridge 请求采用 begin/finish 观测协议，由同一会话持续监视时间戳和静止状态；能保持会话所有权，不再在夹持中启动一个要求 mode 1 的独立观测 worker。旧定位 shell 仍保留原流程。

新层分开维护请求日志、一次性计划和未来游戏状态。服务端不重启复用旧会话，不重放未确认动作；故障或停止阻止继续运动，显式关闭不自动 home。新层不安装到厂商节点，不改变原 Wall-X 手动退出回零。源文件、契约、生命周期和扩展方法见 [AGENT_API](AGENT_API.md)，任务检查链见 [DICE_SOP](DICE_SOP.md)。

## Wall-X 路径

BRIGHT2 现已实现可选的**客户端手动同步适配层**，不是 WebSocket 代理：`bright2/runtime.py` 在采样前等待终端，`trajectory.py` 在完整解码后截取状态锚点 + 8 帧，再复用原执行器；普通任务仍选原 client。通过 `tools/prepare_overlay.py` 生成状态机接入副本，未修改或重启现有服务。详见 [手动模式](MANUAL_SYNC.md)。

```text
ROS 状态缓存和三路相机
  → EX001 client 构造内部观测
  → public_api_codec.encode_form2
  → WebSocket + MessagePack
  → Wall-X API
  → public_api_codec.decode_form2
  → 同步或 RTC 调度、插值、C++ dispatcher
  → 机器人执行
```

## 骰盅定位与只读预览入口

新增 `bright2.posebridge`（主机编排）、`posebridge_settings`（独立配置校验）、`object_pose`（纯几何）和 `object_pose_preview`（容器只读 ROS 观测/可选规划）。入口 `tools/request_object_pose.sh` 使用外部 PoseBridge 单次客户端，输出相机及双臂 neutral 位姿；目标偏移默认未配置。没有运动执行接口，不连接 Wall-X，不改现有手动同步循环。

```text
xr 主机调用 PoseBridge 客户端 → 新头部 JPEG/CameraInfo → GPU 服务 → 骰盅位姿 JSON
                           ↓ 本次请求前开始只读监视，返回后按图像时间戳匹配反馈
容器只读 worker → 检查状态/标定/时效 → 双臂坐标转换 → 可选单臂 IK/轨迹预览
```

复用当前 ArUco 流程的候选相机—neutral 标定、URDF 逆解和轨迹重定时；物体坐标系中的偏移定义 TCP 目标位置，工具朝向保持原位置优先策略。主机根配置的 `posebridge` 段独立于 Wall-X 参数，传入旧版手动 overlay 前会被过滤。完整限制和验证见 [PoseBridge 接入说明](POSEBRIDGE.md)。

## 源码所在位置

以下目录都在 `ex001_client-robot_client-1` 容器内：

```text
/opt/xr/bot/x2robot_client/share/x2robot_client/scripts/
/opt/xr/bot/x2robot_client/lib/python3.12/site-packages/x2robot_client/
```

可以直接只读查看，例如：

```bash
docker exec ex001_client-robot_client-1 sed -n '303,346p' \
  /opt/xr/bot/x2robot_client/lib/python3.12/site-packages/x2robot_client/public_api_codec.py
```

下表行号对应 2026-11-27 核对的安装版，仅帮助定位；升级后用函数名重新搜索。

| 文件 | 入口或附近行号 | 用途 |
|---|---|---|
| `scripts/start_ex001.sh` | 文件入口 | 加载 `session_env.sh`，执行 Python 启动器 |
| `scripts/start_ex001.py` | `run("EX001")` | 机型入口，主体在 `infer_session.py` |
| `scripts/infer_session.py` | `build_parser:95`、`build_model_info`、`run:541` 附近 | 参数解析、dry-run/check、INIT/START、STOP/CLOSE、可选回零 |
| `public_api_codec.py` | `apply_public_v2_task_defaults:75`、`session_config:199` | 公共协议默认参数与配置校验 |
| `public_api_codec.py` | `encode_form2:303`、`decode_form2:415` | 内部观测与公开 API 报文的双向转换 |
| `public_api_codec.py` | `encode_prev_action_chunk:285` | RTC 内部 14 维前缀拆成双臂字段 |
| `ex001_state.py` | `_pose_to_euler_gripper:63`、`collect_ex001_state:87` | 一致读取状态、四元数转 RPY、底盘速度差分 |
| `inference_client.py` | `RobotClient:199`、`connect:566` 附近 | WebSocket、metadata、MessagePack、错误处理、公开协议边界 |
| `ex001_client.py` | `EX001Client:85`、`_execute_actions:1546` | EX001 同步观测和动作执行 |
| `ex001_client_rtc_async.py` | `EX001AsyncClient:161` | EX001 x86 RTC 客户端 |
| `robot_client_base_async.py` | `shift_action_chunk:109`、`_augment_with_rtc:2008` | RTC 移位、延迟、动作队列；本次只核对了相关片段 |
| `robot_io.py` | `read_state_snapshot` 等 | ROS/C++ 状态缓存接口，需改底层时继续阅读 |
| `adaptive_rtc.py` | 配合异步基类 | 基于延迟调插值倍数和同步降级，深入修改前需继续审阅 |

## 关键字段转换

| 内部字段 | 公共 API 字段 |
|---|---|
| `views.camera_front` | `observation.images.front` |
| `views.camera_left` | `observation.images.left_wrist` |
| `views.camera_right` | `observation.images.right_wrist` |
| `state.follow1_pos` | `observation.state.left_ee` |
| `state.follow2_pos` | `observation.state.right_ee` |
| `state.head_pos` | `observation.state.head_pose` |
| `state.lift` | `observation.state.lift`，标量 |
| `state.velocity_decomposed_odom` | `observation.state.car_pose`，速度 |
| 未直接映射的内部状态 | `observation.extra_state` |

`follow1_pos / follow2_pos` 各 7 个数是 `[x,y,z,roll,pitch,yaw,gripper]`。状态采集代码从末端四元数通过 SciPy `Rotation.from_quat(...).as_euler("xyz")` 转换，再由 codec 原样拆分。不能仅凭某处旧注释写了 ZYX 就再次倒序。

`encode_form2` 是字段适配器，没有替你做任意外部 SDK 到机器人本体的基座/TCP 标定。自行输入观测时，需要确认物理参考系、单位和末端点。

头部原始反馈 `[pitch,yaw]` 被换成 `[yaw,pitch]`。底盘 `observation.state.car_pose` 是相邻底盘位姿差分得到的 `[vx,vy,wz]`；`extra_state.car_pose` 才是相对推理起点的位姿，二者不能互换。

## 动作长度与插值

公开响应中每臂通常是 32 帧预测。`decode_form2` 将位置、RPY、夹爪重新组合，并在前面补当前实测状态，形成通常为 `[33,7]` 的内部轨迹；`action_pred` 由双臂拼成 `[33,14]`。因此内部 33 行不代表云端额外预测了一帧。

若自己写 harness，直接返回完整公开响应，不要自行补第 0 行，避免 client 再补一次。响应各部位必须长度一致、维度正确且数值有限。

## 启动和退出行为

`infer_session.py` 中，`--dry-run` 分支在创建 ROS 服务客户端之前返回。`--check` 分支独立进行 API 检查。正常分支会使能硬件、关闭遥操作转发、INIT、切换推理模式、START。

`Ctrl+C` 后正常清理为 STOP → CLOSE。只有显式设置 `--home-on-stop` 且满足代码中的启动、停止和清理成功条件时才继续回零；当前 `home()` 使用 mode 11，等待 FINISH 后切回 mode 1。不能把它当成仅双臂 mode 9 回零。

## 开发边界

新增任务逻辑优先放在 BRIGHT2 中。现有容器代码有诸如 B7、控制上下文等额外分支，但本次未确认这些分支适用于本项目或当前云端服务，不能因目录里有代码就默认启用。

目前没有定位到此安装版对应的可维护源码仓库或构建流程。直接改容器文件可能随重建丢失；需要修改 client 时先补齐源码与部署链路记录。
