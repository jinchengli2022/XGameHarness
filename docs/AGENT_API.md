# 原子能力 API

统一入口 `bash tools/agent.sh list/describe/call`，机器契约由 capabilities/registry.py 提供，完整目录见 [CAPABILITIES](CAPABILITIES.md)。

当前入口为无会话的前台阶段，参见 [阶段调用](HARNESS.md)。下文的显式会话调用方式用于旧版记录和已有旧进程。容器内的阶段函数在同一个 ROS 主线程直接组合计划和执行。

## 责任边界

当前 state 的调用顺序由相应 atomic 阶段函数确定。SOP 仅为参考；底层没有 Case 1 任务状态机、任务 ID、阶段门禁、人工或视觉 confirm 接口。cup/grasp 的旧阶段转发接口已删除，实际抓取通过通用定位、运动和夹爪原子能力组合。

## 阶段与调用

- 直接运行阶段脚本；单次只读调用可用 `bash tools/agent.sh call robot.state`。
- call 接收 capability、JSON --input；有副作用的运动/夹爪命令需要 --execute 和明确 --request-id。
- 先规划再 motion.execute；计划绑定前台进程、当前状态和手臂，60 秒有效、消费一次。查询操作目录中的请求记录后再处理超时，不重复发送未确认动作。
- 运动/夹爪显式 arm=left/right；目标 neutral frame 与所选手臂对应。机器人状态同时返回双方 TCP 和夹爪。
- motion.plan_cup 替代 motion.plan_target（旧名移除，无别名）。必填 arm、对应 neutral frame、position_m（给定抓取基准）、opening_direction（同 frame 中朝杯口外的有限非零向量，会归一化）、calibration_id。不接受 orientation=auto/keep。返回抓取 plan_id、summary.move_target_input，以及仅供后续归正的 summary.upright_reference；不增加 J5 摇动约束。
- motion.plan_linear 接收 frame=base_link/所选 neutral、有限非零 delta_m 和 calibration_id；独立支持空手或持物。通过原生规划和重定时生成轨迹。计划摘要 `planned_lines` 和执行反馈 `line_measurements` 分别记录计划和实测的线段偏差。控制器完成后记录末端误差。持物时记录夹爪开度相对起点的最新偏差和最大绝对值。分段逆解位置残差见 `ik_position_errors_m`，原生轨迹首末点相对请求的各关节偏差见 `native_endpoints`。罩骰、移中、重抓、抬升和摇盅的 `feedback.controller_tracking` 记录控制器路径跟踪误差，动作正常完成后也记录实测终点误差。夹爪状态的 `feedback_age_s` 为最后一条消息的接收年龄，已有读数超过 0.3 秒时继续使用。
- gripper.command 的 open/close 调用已核对的控制器。close_not_fully_reached 表示闭合目标未完全到达，可能遇物体；阶段 1 输出闭合反馈后结束。阶段 3 的 open 带 `open_feedback_only=true`，命令斜坡完成后返回 `open_command_completed`。实测角在 `feedback.position_rad`，目标误差在 `target_feedback.error_rad`。闭合结果照实返回，达到全闭也进入抬升。
- observation.capture 输出真实 JPEG 路径和反馈；阶段 4 将本次图像交给点数识别服务。
- perception.locate_object 返回物体位姿，不返回点数。只请求本次动作需要的物体；依赖新鲜度、同一标定和反馈。独立调用 `motion.plan_cup` 只依赖骰盅信息。`state/01_grasp_cup.sh` 会先定位白骰和骰盅，两项成功后才张爪。阶段 2 复用该次阶段 1 的白骰位置。

## 读取白骰点数

先调用同一会话的 observation.capture，取返回的 data.observation_id。再调用：

    bash tools/agent.sh call perception.recognize_dice --session "$SID" --input '{"observation_id":"o-..."}'

结果携带原图时间戳，data.dice 包含每枚白骰的 value、状态及 bbox_xyxy 像素框。无法确认时 value 为 null。可传 include_annotated=true 请求标注图，服务返回 annotated_image_base64 和 annotated_image_media_type。机器人主机通过 team-server 的 SSH 将这张 JPEG 交给服务器的本地 8093 接口。能力在只读会话可用。同一 request_id 重试会返回已保存的结果。

## 停止

session stop 清理运动，保留夹爪控制器，不自动 home/松手。session close 可能停用夹爪控制器；有持物意图时，只有已确认支撑才能传 --object-supported。规划器和反馈故障需要实际处理，不伪造成功。

参考任务：[Case 1 SOP](tasks/dice/CASE1_CODEX.md)。它不定义新的运行时协议。
## PoseBridge 位置结果（2026-11-28）

`perception.locate_object` 输入不变：`{"object":"white_die"}`。白骰新结果为 `result_type=center`，`center_camera_m` 是掩码质心附近像素的可见表面三维点，`center_pixel` 是实际深度采样像素；不是骰子几何中心。`object_frames.head_camera/left_neutral/right_neutral` 仅包含 `xyz_m`，没有 `matrix` 或 `rpy_rad`；`orientation_available=false`，`position_semantics=visible_surface_sample`。禁止据此构造物体朝向或物体系偏移。深度方法必须为 `mask_center_depth` 且校验为 `accepted`，即使传入 `require_depth=false` 也不能用无深度结果生成点。

骰盅有完整矩阵时继续保留 `object_frames`，其 xyz 是上游定义的模型原点：相对封闭杯底的轴向偏移取自该次观测。附加的杯身几何来自明确的 `cup_center_camera_m`（缺失时可用接口约定的杯身中心 `center_camera_m`）和 `cup_opening_direction_camera`。二者齐全时返回 `cup_geometry_frames.head_camera/left_neutral/right_neutral`，每项含 `position_m`、`opening_direction`；点乘完整变换，方向只乘旋转。不能从旧模型矩阵猜杯中心、杯口正负或给缺失方向补“向下”。

已提供中心和轴而没有模型矩阵的 pose 响应也可读取，输出 `result_type=cup_geometry`、`orientation_available=false`、`opening_direction_available=true`、空 `object_frames`；轴线不等于已观测完整旋转。白骰契约不变。保留时效、标定、静止和深度检查及 `target.status=not_configured`。

## 骰盅抓取与整体归正

以 `base_link` 的 +Z 为世界上方。所选臂的 neutral 只是输入坐标系；其旋转和平移均通过实际 FK(0) 换算，不把 neutral/安装基座 Z 当重力轴。

- 阶段 1 传入 `grasp_policy="radial_insert"`。输入 `position_m` 取所选臂 neutral 下骰盅位姿矩阵的平移；规划器优先考虑所选臂基座到位姿原点的三维方向。在满足夹爪 +Z 与杯口轴反向、进近与深入两端共同可达时，选择与连线夹角最小的候选。最后 30 mm 沿选定方向通过原点，终点超出原点 20 mm。该轨迹以控制器返回成功作为执行完成条件，随后闭爪。计划中的 `grasp_reference_base_m` 表示 base_link 下的抓取基准，兼容字段 `center_base_m` 指同一个点。`target_tcp_base` 和 `move_target_input` 均指向深入终点。
- 省略 `grasp_policy` 时，输入基准点就是目标 TCP，零位置偏移。物理夹爪 link6 +Z 固定与杯口轴相反，+X 为进近方向；另补偿 link6→TCP 固定旋转。
- 旧的零偏移调用先求首选方位的逆解。失败时将绕杯口向外轴的方位角与六个关节角一起求解，保持输入基准点与杯口轴约束。合格备选优先选择关节限位余量较大的解。选定的相对角度记录在 `summary.ik.cup_azimuth_deg`，单位为度。
- 杯轴距竖直超过 5°：将世界向下方向投影到杯轴垂直面，归一化为首选进近方向。侧躺时首选向下，倾斜时首选斜向下。
- 距正/反竖直不超过 5°：将所选物理臂基座原点→杯中心的水平连线投影到杯轴垂直面。正好倒扣/正放时均首选水平进近，正放夹爪绕前向翻转 180°。水平连线不足 1 mm 时用 base_link +X 作确定性参考。5° 是单次终点选向分界，跨分界不保证连续，不用于实时姿态跟踪。
- 此政策针对轴对称骰盅；杯口轴不包含绕自身轴的纹理转角。抓住后的杯口方向在 TCP 内保持固定，因此可整体归正到夹爪水平、杯口朝下。任意轴能定义几何姿态，不代表任意位置/姿态都存在机械臂可达无碰路径。

从定位结果组装输入：`arm=left/right`、`frame=同侧 neutral`、`position_m` 和 `opening_direction` 取对应 `cup_geometry_frames`，再附同会话 `calibration_id`。例如字段结构如下（数值仅示意，不能用于实机动作）：

```json
{"arm":"left","frame":"left_neutral","position_m":[0.4,0.1,0.2],"opening_direction":[0.2,-0.4,-0.8],"calibration_id":"<当前会话的64位指纹>"}
```

`summary.move_target_input` 是抓取目标的完整通用直接运动输入；也可执行本次抓取 plan_id，二者择一。`summary.upright_reference` 给出同 neutral 中的 `quaternion_xyzw` 和归正杯口方向，`orientation_only=true/path_planned=false`，没有目标位置。先根据图像、夹持反馈和环境选抬升/旋转位置，再将该朝向与选定位置组合交给通用运动；不会自动闭爪、抬升或翻转。`summary.ik.rigid_transform_to_upright_base` 仅表达绕杯中心整体归正的数学参考，不是执行路径。抓取规划只约束终点，向下/斜下描述末端进近轴，轨迹不保证沿该轴直线进入；需要直线进近时由 Codex 选择预抓取点并用通用直线能力组合。


## 直接末端运动（最小实现）

`motion.move_target` 是单次运动原子能力：输入 arm、对应 neutral frame、position_m、必填 quaternion_xyzw、calibration_id；四元数表示同一 neutral 坐标系中的 TCP 朝向，按 [x,y,z,w]，须为有限单位四元数（范数误差不超过 0.001），不自动计算抓取朝向，也不接受 orientation=auto/keep，可选 speed_m_s 默认 0.02、范围 0.001～0.05。不需要 plan_id；仍要求 allow-motion 会话、--execute、明确 request_id，超时查询同一请求。

它不调用本地 IK 或 `/trajectory_planning`，在本次请求内从新鲜反馈构造 TCP 目标和五次时间插值，姿态使用最短弧插值，再补偿 TCP→link6，按厂商 EX001 的 neutral link6 约定向双侧 pose_cmd 持续发指令。目标臂移动，另一臂持续保持；使用末端控制 mode 6，完成后在同一会话保持目标，供独立 gripper.command 闭合。切回普通轨迹运动时释放位姿流并切 mode 29；stop 停止位姿流并切 idle，不自动松爪或 home。

直接运动无离线可达性/碰撞路径规划，也不声称实际 TCP 全程严格直线；控制器内部负责运动学与硬件约束。终点反馈在 10 mm / 3° 内稳定后返回 motion_complete，grasp_confirmed 仍为 false。未到位会明确失败并停止，不把发布成功当到位。

骰盅组合方式：locate_object → 按当前图像选臂 → gripper.command open → motion.plan_cup → motion.execute（使用 plan_id），或改用 motion.move_target（使用 summary.move_target_input）→ gripper.command close → observation.capture 读图判断。两个执行方式择一，不能对同一目标连续执行两次。通用 move_target 也可直接接收调用方给定的完整 TCP 位姿，不依赖 plan_cup；骰子抓取不能套用骰盅策略。阶段 1 以骰盅位姿原点为进近基准，杯口轴用于计算夹爪姿态；骰盅模型原点、杯身中心和白骰可见表面点仍须区别。此顺序是调用示例，不是新增任务状态机。

Agent 会话的身体与非活动臂微小漂移改为 robot.state.hold_drift 诊断（升降米、其余弧度），空闲时不再反复检查 idle；反馈失联、实际模式异常、标定、持物夹爪约束及原直线能力约束保留。控制器轨迹错误现在包含 error_string。

## URDF 固定姿态更新

当前默认标定来源为运行中 URDF 的一次性快照。机器人静止时运行
`bash tools/calibration/update_urdf.sh`，然后启动新阶段。脚本无需标记物，
不调用任何运动/夹爪接口。`robot.state` 的 `calibration_source` 为 `robot_description`。
`frames.transform` 的帧名/米制输入不变；没有 table 系。
头部/升降姿态超出快照容差（角度 0.2°，平移 1 mm）时返回 BODY_OUTSIDE_CALIBRATION，
运行更新脚本后启动新阶段。URDF 指纹变化也需更新。
这些检查确认配置一致性，不代表达到对应物理定位精度。

## PoseBridge 骰盅原点与轴夹角更新

定位结果透传 `cup_origin_offset_from_base_m`（当前模型为 0.005 米）与 `cup_opening_axis_angles_camera_deg`（依次为杯口方向与相机 +X/+Y/+Z 的夹角，范围 0–180 度，不是 RPY）。夹角字段仅在上游提供时返回，不把缺失值猜成 0。相机轴夹角不作为 neutral 系角度使用；阶段 1 读取所选臂位姿矩阵的 +Z。

`object_frames` 的矩阵和 xyz 保持上游原点，抓取时直接读取平移。旧矩阵缺少偏移字段时按上游历史约定返回偏移 0；`cup_origin_reference=closed_base_center_along_positive_local_z` 说明偏移方向。当前 93 mm 杯模型的杯身中心为 t + 0.0415 n，杯口中心为 t + 0.088 n；这些是模型说明，适配器不靠该尺寸猜缺失几何。阶段 1 只使用完整位姿进行抓取。
