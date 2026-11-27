# Wall-X API 接入说明

本说明针对已确认的 EX001 x86、双 G 夹爪。协议主要依据原始 PDF 第 1、2、3、5 节，客户端行为通过当前安装代码核对。云端当前版本与实际能力尚未实测。

## 连接与消息顺序

- URL：`wss://maas-api.x2robot.com/v1/vla/wallx`。
- 鉴权：WebSocket 握手 HTTP 头 `Authorization: Bearer <API_KEY>`。
- 编码：二进制 MessagePack，支持 NumPy 编解码；不是 JSON 文本帧或普通 HTTP POST。
- 建连后先接收服务端 metadata，再循环发送一次观测、接收一次预测。
- PDF 的 metadata 示例为 `model=wall-x`、`model_version=2610-dualhead-v2`；这是文档示例值，未实测，不应当作已确认的在线版本。
- 示例为首轮预热留 60 秒响应等待；现有通信实现也有响应超时处理。
- 真实 API Key 未在本项目配置或验证。可按 PDF 向 `wallxapi@x2robot.com` 申请；SSH 凭据不能作为 API Key。

## 输入输出速览

一次调用输入当前三路 JPEG、左右臂实测末端状态和当前任务指令，正常输出未来一段双臂动作轨迹。请求中的本体、normalization 和身体动作开关决定数据解释与返回范围。

| 阶段 | 数据 | 后续程序需要做的事 |
|---|---|---|
| 连接建立 | 服务端 metadata | 先接收并检查，再开始请求动作 |
| 每轮输入 | `instruction`、三路图像、双臂位置/RPY/夹爪 | 必须使用新采集的观测，启用历史也不能省略当前观测 |
| 正常输出 | `embodiment`、`actions.left_ee/right_ee`，通常各 32 帧 | 校验后交给 client 按同一索引配对执行 |
| 错误输出 | `error.code`、`error.message` | 先处理错误，不能继续当作动作读取 |

API 的基本动作响应不保证包含骰子点数、任务成功标志或整套任务计划。轨迹返回成功只说明取得了预测；抓取是否成功、骰子点数和是否进入下一阶段，需要任务程序结合真实观测判断。

## 请求

```python
payload = {
    "embodiment": "quanta_x1_pro/gripper-g",
    "normalization": "provided",
    "instruction": "pick up the dice",
    "observation": {
        "images": {
            "front": front_jpeg_bytes,
            "left_wrist": left_jpeg_bytes,
            "right_wrist": right_jpeg_bytes,
        },
        "state": {
            "left_ee": {
                "position": left_xyz,
                "rotation_rpy": left_rpy,
                "gripper": left_gripper,
            },
            "right_ee": {
                "position": right_xyz,
                "rotation_rpy": right_rpy,
                "gripper": right_gripper,
            },
        },
    },
    "return_body": {"car_pose": False, "head_pose": False, "lift": False},
}
```

这里的变量必须来自该时刻的真实观测；示例不能直接执行。三路图像是 JPEG bytes，也允许 Base64 字符串，不是文件路径字符串或未编码像素数组。

| 项目 | 约定 |
|---|---|
| `position` | 三维绝对末端位置，米；需符合本体参考系与 TCP 定义 |
| `rotation_rpy` | `[roll,pitch,yaw]`，弧度，对应 `Rz(yaw) Ry(pitch) Rx(roll)` |
| G 夹爪 | 文档范围 `[0,1.526]`，不要随意归一化为 `[0,1]` |
| H 夹爪 | 文档范围 `[0,4.6]`，本机不是 H 夹爪 |
| 可选 `state.head_pose` | `[yaw,pitch]`，弧度 |
| 可选 `state.lift` | 升降高度，米 |
| 可选 `state.car_pose` | 速度 `[vx,vy,wz]`，不是位姿 |

夹爪范围并不能证明物理全开/全闭方向；自接 SDK 时还要核对单位、端点和 TCP。使用现成 client 可复用已有转换，但本次没有完成实机标定验证。

`normalization="provided"` 按 PDF 显式设置；当前 CLI 帮助称它可由服务端推断，但为了兼容文档接口不省略。不要再同时传 `normalizer`、旧 `norm_key`、旧 `views` 或用 `rotation_6d` 替代 RPY。

可选顶层 `use_agent=True` 开启文档描述的服务端 agent 模式。通过现成 CLI 使用时，放在 `infer_params.async_params.use_agent`，codec 会提升到请求顶层。默认不设置，不代表本地已实现任务状态机。

## 响应

```text
embodiment
actions.left_ee.position       [32,3]
actions.left_ee.rotation_rpy   [32,3]
actions.left_ee.gripper        [32]
actions.right_ee.position      [32,3]
actions.right_ee.rotation_rpy  [32,3]
actions.right_ee.gripper       [32]
```

同一个索引对应同一时刻的双臂位置、姿态与夹爪，必须保持配对。返回的是绝对末端目标，不是关节角或位置增量。32 帧只是一段动作，不是整个任务完成的证明。

可选身体动作包括 `head_pose`、`lift` 和 `velocity_decomposed_odom`。底盘开关在 `return_body.car_pose`，而底盘响应名是 `velocity_decomposed_odom`。

错误响应有 `error.code / error.message`；先检查错误，再读取 `actions`。文档列出的常见错误：

| 错误 | 检查项 |
|---|---|
| `unknown_embodiment` | 本体标识与大小写，例如必须用小写 `gripper-g` |
| `missing_field` | 空指令、缺相机或缺双臂状态 |
| `image_decode_failed` | JPEG 字节或 Base64 内容是否有效 |
| `mixed_schema` | 新旧协议字段混用 |
| `normalization_conflict` | provided 与 normalizer/错误状态表示冲突 |
| `rtc_delay_exceeds_training` | `inference_delay` 超过服务端训练上限 4 |

## 同步与 RTC

同步：获得一段预测后执行，再采集新观测请求下一段。实现简单，但两段间可能等待推理。

BRIGHT2 可选手动模式增加客户端门控：每轮人工确认后采样，API 仍返回完整 32 帧；在 `decode_form2` 之后截取“当前状态 + 前 8 帧”交给原执行器。它不把云端 `action_horizon` 改为 8，也不使用 RTC 的 `execute_horizon`。普通同步模式仍执行完整段。该扩展已离线验证，尚未部署到真实节点，见 [MANUAL_SYNC.md](MANUAL_SYNC.md)。

RTC：执行上一段时请求下一段，并用前缀约束轨迹衔接。使用现成 client 时，设置 `infer_type=async`、`algorithm=training_time_rtc`，由 client 管理队列、时间和前缀。

| 参数 | 文档推荐/公共协议默认 | 含义 |
|---|---|---|
| `action_horizon` | 32 | 模型预测段长度 |
| `control_dt` | 0.005 秒 | 控制周期，不是模型帧间隔 |
| `interpolate_multiplier` | 同步 7，RTC 8 | 模型帧之间的控制周期数 |
| `execute_horizon` | 6 | 执行若干模型步后触发新预测 |
| `initial_delay_estimate` | 4 | 初始延迟估计，单位模型步 |
| `max_inference_delay` | 4 | 与云端训练上限对齐 |
| `num_flow_steps` | 10 | 推理 flow 步数 |

模型步长近似 `control_dt × interpolate_multiplier`，同步示例是 35 ms，RTC 初始示例是 40 ms。不要把 PDF 的训练帧间隔约 33.7 ms、200 Hz 控制频率和云端请求频率混为一谈。RTC 默认可能按延迟动态调整插值，并在高延迟时降级同步。

手写 RTC 请求时：首轮不带 RTC 三个字段；后续才带 `use_rtc=True`、`inference_delay` 和 `prev_action_chunk`。文档仅接受延迟 1、2、3、4；`execute_horizon=6` 不能直接填进 `inference_delay`。

PDF 对公开 API 的前缀示例：执行旧响应索引 0..5 后，构造 `[旧第0帧, 旧第6帧, 旧第7帧, ...]`，位置、RPY、夹爪以及双臂使用相同切法。服务端会丢弃该前缀第 0 帧。现成 client 内部有额外状态锚点和时间对齐逻辑，不能将公开数组的切法直接照搬到内部 33 行数组；修改前应阅读 `shift_action_chunk` 和 codec。

## 历史记忆与维护职责

需要区分三类状态，不能用一个“记忆”字段代替它们：

| 类型 | 内容与目的 | 使用现成 xr client 时由谁维护 |
|---|---|---|
| 模型观测历史 | 为当前动作预测提供先前状态上下文 | client 请求服务端自动维护；不是已经确认的长期记忆 |
| RTC 动作历史 | 上一段预测、已执行进度和未执行轨迹，用于新旧动作衔接 | xr client 的 RTC 队列与延迟逻辑 |
| 业务任务状态 | 当前阶段、局数、点数、重试次数、完成条件 | BRIGHT2 自己的任务程序 / harness |

### 模型历史开关与默认值

当前安装代码在本机这种 Task B 本体、未启用 B7、`cb_history=off` 的情况下，默认补齐 `use_history=True`，除非用户显式覆盖。这是客户端请求服务端使用自动状态历史的行为，不是云端保存机制的实测证明。

通过 CLI 配置时可使用 `--use-history` / `--no-history`，或在 `infer_params.async_params` 中设置 `use_history`；codec 将它放在 API 请求顶层。`session_id` 同样由配置提升到请求顶层，CLI 提供 `--session-id`。

开启服务端自动历史时，通常不必每轮自己堆叠完整 `history` 数组，但每轮仍必须发送新的三路图像和当前双臂实测状态。不要将自动历史和显式 `history` / B7 / cb_history 分支随意叠加；这些分支有各自契约，本项目未做兼容验证。

服务端的历史窗口长度、具体保存字段、会话超时、断线后的保留期限和 `session_id` 的实际隔离效果尚未实测。不能依赖它跨任务、跨进程永久记住业务信息，也不能仅因设置了 `use_agent=True` 就推断具有这些能力。

### 重置与连接生命周期

当前 `inference_client.py` 在以下条件同时成立时，在请求中自动注入 `reset_history=True`：使用 public_v2，`use_history` 为 True，请求没有显式 `reset_history` 或 `history`、没有字典形式的 `cb`，且当前连接周期还未成功处理过自动重置。

响应检查和动作解码成功后，client 才记录本次连接已完成自动重置，后续不再自动重复注入。连接失败或响应失败时，不能把一次发送视为重置已成功。重连会进入新的连接周期并重新触发这套逻辑。

开发时的处理建议如下；它们是待实现的任务层规则，不是已验证的服务端承诺：

| 情况 | 处理方式 |
|---|---|
| 同一局连续预测 | 保持连接，持续发送新观测，不要每轮重新连接或清空历史 |
| 同一局切换子目标 | 更新 `instruction`；通常保留连续观测历史，除非任务明确需要重新开始 |
| 开始独立的新一局 | 明确建立会话边界并重置历史；不能只改 `instruction` 就假定 client 自动识别新任务 |
| 网关复用上游连接或服务多任务 | 隔离会话 ID、连接及重置状态，实测是否存在串扰；更换 session_id 本身不应替代验证 |
| harness 的上游连接断开重建 | harness 自己处理新上游连接的 metadata 和重置；下游 client 未重连时可能不会再次发 reset_history |

透明 harness 应保留 `use_history`、`session_id` 和 `reset_history`；不要吞掉它们，也不要在每轮主动强制重置。输入输出章节中的最小 payload 未写历史字段，手写 API 调用时不能因此假定服务端默认开启历史，应显式选择。

### RTC 历史与观测历史独立

RTC 后续请求携带 `use_rtc=True`、`inference_delay` 和 `prev_action_chunk`。它们解决的是动作连续性，不是骰子任务长期记忆。开启 `use_history` 不会替代 RTC 前缀，使用 RTC 也不意味着已维护业务状态。

复用现成 client 时，让它维护上一段预测、执行进度、未执行队列和延迟估计；harness 需要支持并保留这些字段。自己实现 RTC 才需要独立处理这套时间轴。同步模式不需要 RTC 前缀，但仍可启用模型自动历史。

### 骰子任务状态由 BRIGHT2 管理

可采用如下任务层状态结构。它是开发示意，尚未实现或定义具体任务流程：

```python
task_state = {
    "episode_id": "dice-run-001",
    "phase": "observe",  # observe / grasp / roll / read_result，仅作示例
    "round_index": 1,
    "last_dice_value": None,
    "retry_count": 0,
}
```

任务程序根据真实观测和完成条件更新这些字段，并选择下一轮 `instruction`。不能把“API 成功返回动作”当作抓取或投掷已经完成；识别结果的可信度也应由实际视觉方案处理。若需要进程重启后恢复，把业务状态和实验记录保存到本地存储，而不是依赖模型历史。恢复执行前仍需重新观察机器人实际状态，不能直接续发旧 RTC 队列。

推荐职责：xr client 管采集、执行和 RTC；服务端按请求管理模型短期上下文；BRIGHT2 harness 管任务阶段、判定、重试和业务记录。

### 代码证据与待验证事项

2026-11-27 再次只读核对了当前容器代码。以下行号仅用于定位，部署更新后应按函数重新查找：

- `public_api_codec.py` 的 `apply_public_v2_task_defaults`，约 123–130 行：Task B 默认 `use_history=True` 的条件。
- `public_api_codec.py` 的 `REQUEST_OPTION_KEYS`、`session_config` 和 `encode_form2`：`use_history`、`session_id` 的配置、校验和请求字段转换。
- `inference_client.py`，约 887–905 行：按连接周期注入 `reset_history=True` 的条件；约 1167–1169 行：成功解码后记录重置完成。
- `robot_client_base_async.py` 的 `shift_action_chunk`、`_augment_with_rtc`：RTC 前缀和延迟字段，另见上文 RTC 说明。

上述源码文件位于容器 `/opt/xr/bot/x2robot_client/lib/python3.12/site-packages/x2robot_client/`。本次没有调用云端验证历史效果；后续联调需要记录实际 metadata，并验证连续请求、新局、重连及多会话的行为。

## 自定义 harness

```text
xr client ⇄ 自定义 harness ⇄ Wall-X API
```

机器人 `--model-address` 指向 harness 的 `ws://<机器人可达地址>:8001`。harness 使用 API Key 连接云端，并在 client 开始请求前转发云端 metadata。

每轮处理：

1. 接收并解码 client 的完整 MessagePack 请求。
2. 读取实时观测，按任务阶段更新 `instruction`；保留必要字段和单位。
3. 编码并发送给云端。
4. 接收响应，检查错误、embodiment、数组形状、有限数值及夹爪范围。
5. 将完整响应编码返回原 client；不自行补插值起点，不将 32 帧随意裁成 6 帧。
6. 根据新的观测继续；动作返回成功不等于骰子任务完成。

初版可按 PDF 第五节做同步代理，显式拒绝 RTC 字段；不能把只支持同步的 harness 用于 RTC 客户端。持久连接下保持请求响应一一对应。若以后复用上游连接池或加入多任务会话，还需维护 history/session 的隔离与重置。

PDF 给出的独立 harness 环境为 Python 3.10+，依赖范围：

```bash
python3 -m pip install 'websockets>=15,<18' 'msgpack>=1,<2' \
  'msgpack-numpy>=0.4.8,<0.5' 'numpy>=1.26,<3'
```

这是文档参考依赖，本仓库尚未创建或测试该环境；开发时使用独立环境，不应为运行示例直接升级生产 client 的依赖。
