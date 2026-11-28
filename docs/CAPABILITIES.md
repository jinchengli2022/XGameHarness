# 原子能力目录

由 `tools/dev/generate_capabilities.py` 生成，请修改 `bright2/capabilities/` 中的定义。

| 能力 | 状态 | 效果 | 说明 |
|---|---|---|---|
| cup.cover_die | not_implemented | motion | 杯口罩住白骰且不压骰 |
| cup.grasp | not_implemented | motion | 执行抓盅并确认抓持 |
| cup.place | not_implemented | motion | 放回记录的停放位置并释放、撤离 |
| cup.plan_grasp | not_implemented | plan | 生成骰盅抓取姿态、预抓点和路径 |
| cup.reveal | not_implemented | motion | 垂直提盅揭示骰子 |
| cup.shake_on_table | not_implemented | motion | 贴桌往复摇骰至少两次 |
| cup.upright | not_implemented | motion | 扶正侧倒骰盅 |
| dice.read_top_face | not_implemented | read | 读取静止白骰朝上点数 |
| dice.select_white | not_implemented | read | 选择白骰、排除红骰并维护目标身份 |
| frames.transform | available | read | 在当前会话同一候选标定中换算三维点或位姿 |
| game.commit_roll | not_implemented | state | 按 roll_id 去重累计点数 |
| game.decide | not_implemented | read | 按明确版本的 13 点策略决定继续/停止 |
| grasp.verify | not_implemented | read | 验证抓住、稳定保持和无滑脱 |
| gripper.command | available | motion | 左夹爪张开或闭合，保留本会话控制器 |
| legacy.aruco_reach | legacy_entrypoint | read | 已有双臂顺序到码/回零测试 |
| legacy.camera_calibration | legacy_entrypoint | read | 已有多位置相机采集和标定求解 |
| legacy.reciprocate | legacy_entrypoint | read | 已有独立平移往复试验 |
| legacy.table_survey | legacy_entrypoint | read | 已有只读 ArUco 桌面测量 |
| legacy.two_joint_shake | legacy_entrypoint | read | 已有空手 J1/J5 同步摇动；独立进程完成后切空闲 |
| legacy.wallx_manual | legacy_entrypoint | read | 已有 Wall-X 人工同步入口；活动 overlay 需另行核对 |
| motion.execute | available | motion | 执行本会话未过期的 plan_id，检查反馈后返回 |
| motion.plan_home | available | plan | 规划项目 home：双臂零位，再升降和头部 |
| motion.plan_jog | available | plan | 规划左臂一个小步平移或一个关节点动 |
| motion.plan_linear | not_implemented | plan | 沿指定坐标系方向保持姿态直线运动 |
| motion.plan_target | available | plan | 规划左夹爪 TCP 到 left_neutral 绝对点 |
| motion.plan_wrist_shake | available | plan | 规划会话内左 J5 摇动；复用现有共享参数 |
| observation.capture | available | read | 保存新头部 JPEG、内参与同步双臂状态 |
| perception.locate_object | available | read | 通过外部 PoseBridge 定位骰盅或白骰，并转换到双臂 neutral |
| request.status | available | read | 查询本会话 request_id 的持久结果；不重新执行 |
| robot.state | available | read | 读取模式、关节、TCP、夹爪及会话状态 |
| roll.verify | not_implemented | read | 核验整轮投掷合规 |
| session.close | available | lifecycle | 关闭空闲会话；闭合意图存在时须明确物体已被支撑 |
| session.status | available | read | 查询会话缓存状态及当前请求（不声称反馈仍新鲜） |
| session.stop | available | stop | 请求取消并切空闲，保留会话及夹爪控制器；必须查询停止结果 |
| speech.announce | not_implemented | state | 播报已确认的本轮及总分 |
| table.estimate | not_implemented | read | 获取可供任务使用的桌面法线和有效边界 |
| task.recover | not_implemented | state | 从业务检查点核对现场后恢复 |

精确输入、检查及限制：`bash tools/agent.sh describe CAPABILITY`。
available 表示接口存在；实机证据与限制见 [STATUS](STATUS.md)。
