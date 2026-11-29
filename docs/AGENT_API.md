# 原子能力 API

统一入口 `bash tools/agent.sh list/describe/call`，机器契约由 capabilities/registry.py 提供，完整目录见 [CAPABILITIES](CAPABILITIES.md)。

当前入口为无会话的前台阶段，参见 [阶段调用](HARNESS.md)。下文的显式会话调用方式用于旧版记录和已有旧进程。容器内的阶段函数在同一个 ROS 主线程直接组合计划和执行。

## 责任边界

当前 state 的调用顺序由相应 atomic 阶段函数确定。SOP 仅为参考；底层没有 Case 1 任务状态机、任务 ID、阶段门禁、人工或视觉 confirm 接口。cup/grasp 的旧阶段转发接口已删除，实际抓取通过通用定位、运动和夹爪原子能力组合。

## 阶段与调用

- 直接运行阶段脚本；单次只读调用可用 `bash tools/agent.sh call robot.state`。
- call 接收 capability、JSON --input；有副作用的运动/夹爪命令需要 --execute 和明确 --request-id。
- 先规划再 motion.execute；计划绑定前台进程、当前状态和手臂，无时间有效期（`valid_for_s=null`）、消费一次。查询操作目录中的请求记录后再处理超时，不重复发送未确认动作。
- 运动/夹爪显式 arm=left/right；目标 neutral frame 与所选手臂对应。机器人状态同时返回双方 TCP 和夹爪。
- motion.plan_replace_cup 可传 `target_die_base_m`（base_link 下的三维观测点）。在有本臂揭盅记录时，用它的 X/Y 对齐杯口，沿用原盖放高度和杯轴方向，以目标上方、落下两个关键目标自由选择绕轴角度。Case 3–6 从本轮读点 RGB-D 帧识别白骰后传入；摘要记录 `replace_position_source=scored_frame_die_xy`、`replace_height_policy=pre_reveal_cover_height`、`target_mouth_base_m`。该输入是动作目标，不设位移或误差验收门槛。
- motion.plan_center_cup 接收 arm，以及可选 forward_distance_m。省略时把当前杯口中心投影到双臂前向中线；指定时，水平目标为双臂安装基座连线中点加前向单位向量乘此距离，正值指向机器人前方。Case 2–6 通过公共摇骰入口统一传 0.500 m，即杯口中心在中轴线上且距基座连线向前 500 mm；移中从当前 TCP 上抬 4 mm 后等高水平移动，平移不采用桌面高度补偿，摘要 transfer_height_policy=constant_base_z；到达后的独立落盅仍用桌面和抓握几何计算。该参数是目标位置，不是到位误差门槛。摘要记录 mouth_target_xy_m、forward_base、center_forward_distance_m 和 center_position_policy。
- motion.plan_cup 替代 motion.plan_target（旧名移除，无别名）。必填 arm、对应 neutral frame、position_m（给定抓取基准）、opening_direction（同 frame 中朝杯口外的有限非零向量，会归一化）、calibration_id。不接受 orientation=auto/keep。返回抓取 plan_id、summary.move_target_input，以及仅供后续归正的 summary.upright_reference；不增加 J5 摇动约束。
- motion.plan_cover 的 path_style 默认 lift_translate_lower，只给出抬起、骰子上方和罩骰三个目标，初始抬升 lift_height_m 默认 0.10 m，每段由厂商规划器生成中间运动，不人工生成抛物线或密集插点。摘要记录 path_style、cover_lift_height_m、cover_phase_targets_tcp_base、planned_segment_count 和 motion_steps。
- motion.plan_cover 的 orientation_policy 默认 free_cup_axis，Case 1–6 及阶段 02/05 共用：仅约束关键目标处的杯口中心位置和杯轴方向，绕轴角度由本地逆解求解。它使用当前抓握变换计算杯口偏移，先带关节运动偏好求解，再移除该偏好精修任务误差；候选按任务误差、关节运动量排序后调用原生规划。joint4_motion_weight 默认 1.5，其余关节权重均为 1.0；该值是平方位移代价，不是拒绝规划的阈值。自由杯轴模式不使用离散朝向候选；位置残差的参考点见 ik_position_reference，方向残差的定义见 ik_orientation_reference。任务目标见 cover_cup_task_targets，实际选定的完整 TCP 目标见 cover_phase_targets_tcp_base。
- motion.plan_cover 的旧 path_style=arc、orientation_policy=distance_heading 及 motion_preference=minimize_joint4 仅保留给显式调用方；当前 Case 和阶段不使用这些旧模式。旧 minimize_joint4 在 distance_heading 模式仍优先保持方位并使用 J4 权重 4。joint_travel_weights 和 planned_joint_travel_deg 记录实际权重与轨迹点累计关节运动量。
- motion.plan_linear 接收 frame=base_link/所选 neutral、有限非零 delta_m 和 calibration_id；独立支持空手或持物。通过原生规划和重定时生成轨迹。计划摘要 `planned_lines` 和执行反馈 `line_measurements` 分别记录计划和实测的线段偏差。控制器完成后记录末端误差。持物时记录夹爪开度相对起点的最新偏差和最大绝对值。分段逆解位置残差见 `ik_position_errors_m`，原生轨迹首末点相对请求的各关节偏差见 `native_endpoints`。罩骰、移中、重抓、抬升和摇盅的 `feedback.controller_tracking` 记录控制器路径跟踪误差，动作正常完成后也记录实测终点误差。夹爪状态的 `feedback_age_s` 为最后一条消息的接收年龄，已有读数超过 0.3 秒时继续使用。
- motion.plan_linear 可选 interpolate_cartesian，默认 true 保留已有直线插点；false 只求解位移终点的完整 TCP 位姿，并调用一次原生规划，段内位置和朝向由厂商路径决定。Case 1 的返回及撤离、Case 3 的空手撤离使用 false；执行中的 line_measurements 仅表示相对起终点连线的诊断，不是直线约束或验收。
- gripper.command 的 open/close 调用已核对的控制器。close_not_fully_reached 表示闭合目标未完全到达，可能遇物体；阶段 1 输出闭合反馈后结束。阶段 3 的 open 带 `open_feedback_only=true`，命令斜坡完成后返回 `open_command_completed`。实测角在 `feedback.position_rad`，目标误差在 `target_feedback.error_rad`。闭合结果照实返回，达到全闭也进入抬升。
- motion.plan_reveal_cup 接收 arm、height_m、tilt_deg、calibration_id，以及可选 lateral_m（默认 0.1 米），将上抬、沿网页 Y 轴侧移和侧倾合并为一次原生轨迹。lateral_m 为正时左臂沿 +Y、右臂沿 −Y，负数反向；侧倾绕网页 X 轴，使封闭杯底朝侧移方向偏转，默认右臂 +45°、左臂 −45°。执行成功后保存提盅前的 TCP 位姿。
- motion.plan_replace_cup 在同一前台运行中接收 arm，默认按“当前杯心高度的目标上方点 → 揭盅前罩骰点”两个关键目标盖回，复用 free_cup_axis 求解，J4 权重 1.5，绕杯轴旋转自由。杯口偏移使用当前抓握关系；目标来自揭盅前记录，不重新拟合桌面。摘要 path_style=return_lower，planned_segment_count=2，motion_steps 为 return_above_cup/lower_to_cover。可选 restore_position 默认为 true；传 false 时仍以当前 TCP 位置为目标，单独恢复揭盅前完整朝向。可选 target_position_base_m 是 base_link 下的绝对 TCP 三维坐标，提供时保留原有单目标返回语义，朝向仍使用揭盅前记录。Case 1 展示后通过该显式位置参数移回初始杯位上方并摆正，再下降放盅。阶段 4 抬盅读点后停留；阶段 5 新定位白骰后调用 motion.plan_cover。相关执行复用夹爪续接，位姿、关节和夹爪偏差只作记录。
- observation.capture 输出真实 JPEG 路径和反馈；阶段 4 将本次图像交给点数识别服务。阶段 4 在拍照前重新定位白骰供三维显示，输出读点日志后保持抬起。点数不确定或识别服务错误时返回 unknown，不自动盖回。独立阶段 5 使用新的 white_die 观测和 motion.plan_cover 罩住当前白骰位置，再通过 gripper.command 张爪，等待 0.5 秒自然落桌后原位闭爪。新的持盅记录关联本次闭爪，夹持几何按杯沿贴合估计桌面的假设更新；没有新增接触或平行度验收。white_die 指白底黑点骰子，红底白字骰子不作为目标。
- motion.plan_replace_cup 另支持可选 target_cup_center_base_m，表示 base_link 下的绝对杯心目标，优先于其它恢复参数。此模式无需揭盅记录，从当前抓握几何计算杯口目标，保持当前杯轴方向作为目标，绕轴自由旋转；只规划一个原生目标，J4 权重 1.5。摘要 path_style=cup_center_target、planned_segment_count=1，target_tcp_base 为逆解实际选中的完整 TCP 目标。Case 3 的归还按抬起、移回原杯位上方、下降三次调用该模式；不再使用 1 cm 直线插点。这里约束的是关键目标，未对段内轨迹添加杯轴或直线验收。
- perception.locate_object 返回物体位姿，不返回点数。只请求本次动作需要的物体；使用本次新图、同一标定和已有反馈，时间差与观测年龄只记录。独立调用 `motion.plan_cup` 只依赖骰盅信息。`state/01_grasp_cup.sh` 会先定位白骰和骰盅，两项成功后才张爪。阶段 2 复用该次阶段 1 的白骰位置。

观测读取不再设置 15 秒采图截止、0.3 秒图像年龄、80 ms 同步差、15 秒定位年龄、
观测期间关节移动量、标定姿态偏差或相机内参与畸变数值差的拒绝门槛。
旧配置中的 `max_pose_age_s` 被忽略。采图仍等到本次请求之后的新帧，并选择时间最接近的反馈；
返回 `image_age_s` / `observation_age_s`、`skew_ms` / `capture_skew_ms` 以及关节偏差供诊断。
抓盅进近和深入端点误差记录为 `entry_error_m` / `close_error_m`，不再以 1 mm 拒绝规划。
夹爪开度不再以 [−0.1, 1.6] rad 拒绝已有有限读数。
`SESSION_FAULT` 保留错误记录，不再持续拒绝后续请求；实际服务或动作失败仍报告原错误。

## 读取白骰点数

先调用同一会话的 observation.capture，取返回的 data.observation_id。再调用：

    bash tools/agent.sh call perception.recognize_dice --session "$SID" --input '{"observation_id":"o-..."}'

结果携带原图时间戳，data.dice 包含每枚白骰的 value、状态及 bbox_xyxy 像素框。无法确认时 value 为 null。可传 include_annotated=true 请求标注图，服务返回 annotated_image_base64 和 annotated_image_media_type。机器人主机通过 team-server 的 SSH 将这张 JPEG 交给服务器的本地 8094 接口。能力在只读会话可用。同一 request_id 重试会返回已保存的结果。

8094 对某枚骰子返回 `status="uncertain"` 时，共享接口把同一张 JPEG 及该目标的像素框
交给 `team-server` 上的 `/home/zjy/code/harness-codex-dice/run.sh`，新开 Codex 对话，
固定使用 `gpt-6-astra`、`xhigh`、`fast`。模型按 JSON Schema 输出
`{"dice":[{"index":0,"value":6,"reason":"顶面两排各三个黑点"}]}`；`index` 对应原骰子数组位置，
`value` 为 1–6 或无法识别时的 null。输入只包含原图及同图的像素放大区域，不包含 8094 候选点数。
已有明确读数的骰子不进入兜底。模型返回点数后，接口更新对应目标的 `value`、`status`，
并标记 `recognition_source="codex"`。`primary_recognition` 保存 8094 原始结果，
`codex_fallback` 保存模型、推理强度、速度档位、点数解释及服务器记录目录。
8094 标注图仍保留为原服务产物，用 `annotated_image_source="dice_service_8094"` 标明来源。
兜底没有新增置信度、误差、反馈时效、总等待时长或重试次数门槛，JSON 检查仅约束接口结构与目标对应关系。

## 停止

session stop 清理运动，保留夹爪控制器，不自动 home/松手。session close 可能停用夹爪控制器，不再要求支撑确认；--object-supported 参数保留兼容。规划器和反馈故障需要实际处理，不伪造成功。

参考任务：[Case 1 SOP](tasks/dice/CASE1_CODEX.md)。它不定义新的运行时协议。
## PoseBridge 位置结果（2026-11-28）

`perception.locate_object` 输入不变：`{"object":"white_die"}`。白骰新结果为 `result_type=center`，`center_camera_m` 是掩码质心附近像素的可见表面三维点，`center_pixel` 是实际深度采样像素；不是骰子几何中心。`object_frames.head_camera/left_neutral/right_neutral` 仅包含 `xyz_m`，没有 `matrix` 或 `rpy_rad`；`orientation_available=false`，`position_semantics=visible_surface_sample`。禁止据此构造物体朝向或物体系偏移。深度方法必须为 `mask_center_depth` 且校验为 `accepted`，即使传入 `require_depth=false` 也不能用无深度结果生成点。

骰盅有完整矩阵时继续保留 `object_frames`，其 xyz 是上游定义的模型原点：相对封闭杯底的轴向偏移取自该次观测。附加的杯身几何来自明确的 `cup_center_camera_m`（缺失时可用接口约定的杯身中心 `center_camera_m`）和 `cup_opening_direction_camera`。二者齐全时返回 `cup_geometry_frames.head_camera/left_neutral/right_neutral`，每项含 `position_m`、`opening_direction`；点乘完整变换，方向只乘旋转。不能从旧模型矩阵猜杯中心、杯口正负或给缺失方向补“向下”。

已提供中心和轴而没有模型矩阵的 pose 响应也可读取，输出 `result_type=cup_geometry`、`orientation_available=false`、`opening_direction_available=true`、空 `object_frames`；轴线不等于已观测完整旋转。白骰契约不变。保留标定身份、数据结构和深度协议及 `target.status=not_configured`；观测年龄、关节移动量和固定身体链偏差只作诊断。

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

Agent 会话的身体与非活动臂微小漂移改为 robot.state.hold_drift 诊断（升降米、其余弧度），空闲时不再反复检查 idle；模式、ready、模式反馈年龄及控制器状态也只作诊断。持物记录不再限制换臂、回零或关闭；实际接口、标定和执行错误仍返回原错误。控制器轨迹错误现在包含 error_string。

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

持久会话不再以 BUSY 拒绝并发请求，已接收的请求在 ROS 主线程按顺序执行。
`session.status.pending_requests` 列出待处理请求 ID；`pending_request` 保留为首项。
停止请求会取消尚未执行的队列，并分别为同时收到的停止请求保存结果。
