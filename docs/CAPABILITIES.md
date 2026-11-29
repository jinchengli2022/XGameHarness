# 原子能力目录

由 `tools/dev/generate_capabilities.py` 生成，请修改 `src/bright2/capabilities/` 中的定义。

| 能力 | 状态 | 效果 | 说明 |
|---|---|---|---|
| frames.transform | available | read | 使用当前会话的固定 URDF 快照换算三维点或位姿 |
| gripper.command | available | motion | 所选左/右夹爪张开或闭合，保留夹爪控制器 |
| motion.execute | available | motion | 执行本次运行未过期的 plan_id，检查反馈后返回 |
| motion.move_target | available | motion | 直接平滑发送所选臂 TCP 目标，另一臂保持；不调用 IK/MoveIt |
| motion.plan_center_cup | available | plan | 持盅先微抬，再沿桌面移向双臂前向中线并落盅 |
| motion.plan_cover | available | plan | 按抬起、骰子上方、罩骰三个目标搬运，绕杯轴自由旋转 |
| motion.plan_cup | available | plan | 按给定基准点和杯口方向规划抓取，保持可整体归正为夹爪水平、杯口朝下的相对姿态 |
| motion.plan_home | available | plan | 规划项目 home：双臂零位，再升降和头部 |
| motion.plan_jog | available | plan | 规划所选机械臂一个小步平移或一个关节点动 |
| motion.plan_linear | available | plan | 沿 base_link 或所选机械臂 neutral 指定方向保持姿态直线运动 |
| motion.plan_replace_cup | available | plan | 按上方、盖回两个目标恢复杯口位置和杯轴方向，绕杯轴自由旋转 |
| motion.plan_reveal_cup | available | plan | 持盅同步上抬、沿网页 Y 轴侧移并侧倾 |
| motion.plan_side_regrasp | available | plan | 张爪后竖直抬高、单臂回零，到原预抓点后直线进近 |
| motion.plan_two_joint_shake | available | plan | 规划持盅臂 J1/J5 同向往复并返回起点 |
| motion.plan_wrist_shake | available | plan | 规划本次运行所选机械臂 J5 摇动；复用现有共享参数 |
| observation.capture | available | read | 保存新头部 JPEG、内参与同步双臂状态 |
| perception.locate_object | available | read | 通过 PoseBridge 读取骰盅位姿或白骰可见表面三维点，并转换到双臂 neutral |
| perception.recognize_dice | available | read | 识别同一次运行采集的头部图像中的白骰顶面点数及二维位置 |
| request.status | available | read | 查询本会话 request_id 的持久结果；不重新执行 |
| robot.state | available | read | 读取模式、关节、双臂 TCP、双夹爪及当前选臂状态 |
| session.close | available | lifecycle | 关闭空闲会话；闭合意图存在时须明确物体已被支撑 |
| session.status | available | read | 查询会话缓存状态及当前请求（不声称反馈仍新鲜） |
| session.stop | available | stop | 请求取消并切空闲，保留会话及夹爪控制器；必须查询停止结果 |

精确输入、检查及限制：`bash tools/agent.sh describe CAPABILITY`。
available 表示接口存在；实机证据与限制见 [STATUS](STATUS.md)。
