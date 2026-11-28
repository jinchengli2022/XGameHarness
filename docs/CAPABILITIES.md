# 原子能力目录

由 `tools/dev/generate_capabilities.py` 生成，请修改 `bright2/capabilities/` 中的定义。

| 能力 | 状态 | 效果 | 说明 |
|---|---|---|---|
| frames.transform | available | read | 在当前会话同一候选标定中换算三维点或位姿 |
| gripper.command | available | motion | 所选左/右夹爪张开或闭合，保留本会话控制器 |
| motion.execute | available | motion | 执行本会话未过期的 plan_id，检查反馈后返回 |
| motion.plan_home | available | plan | 规划项目 home：双臂零位，再升降和头部 |
| motion.plan_jog | available | plan | 规划所选机械臂一个小步平移或一个关节点动 |
| motion.plan_linear | available | plan | 沿 base_link 或所选机械臂 neutral 指定方向保持姿态直线运动 |
| motion.plan_target | available | plan | 规划所选机械臂 TCP 到对应 neutral 绝对点 |
| motion.plan_wrist_shake | available | plan | 规划会话内所选机械臂 J5 摇动；复用现有共享参数 |
| observation.capture | available | read | 保存新头部 JPEG、内参与同步双臂状态 |
| perception.locate_object | available | read | 通过外部 PoseBridge 定位骰盅或白骰，并转换到双臂 neutral |
| request.status | available | read | 查询本会话 request_id 的持久结果；不重新执行 |
| robot.state | available | read | 读取模式、关节、双臂 TCP、双夹爪及当前选臂状态 |
| session.close | available | lifecycle | 关闭空闲会话；闭合意图存在时须明确物体已被支撑 |
| session.status | available | read | 查询会话缓存状态及当前请求（不声称反馈仍新鲜） |
| session.stop | available | stop | 请求取消并切空闲，保留会话及夹爪控制器；必须查询停止结果 |

精确输入、检查及限制：`bash tools/agent.sh describe CAPABILITY`。
available 表示接口存在；实机证据与限制见 [STATUS](STATUS.md)。
