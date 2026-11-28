# Case 1 参考 SOP：由 Codex 自行组合原子能力

本文件只说明任务目标和参考顺序，不是固定流程或执行协议。没有 case1 命令、任务 ID、阶段锁、setup/preview/confirm、全路线预检或必须调用的业务接口。Codex 根据用户当前目标、真实图像与原子能力返回决定下一步；只要求抓盅时，不定位白骰或强行执行完整 Case 1。

## 目标与可参考顺序

Case 1 是抓起倒扣骰盅，罩住白骰，垂直揭盅，放回原位。不需要摇骰、读点或计分。可先抓起骰盅再定位白骰；每步后读取真实图像判断结果。用户已提供白骰边长 16 mm、骰盅直径约 70 mm（未指定内径），是场景参考，不是必须填写的配置。

1. Codex 自行 list/describe/doctor，检查活动会话。用户要求执行即在其范围内创建 allow-motion 会话；自行管理 session_id、request_id、plan_id，不把操作清单推给用户。
2. observation.capture 后用图像工具实际打开 JPEG。perception.locate_object 只查询当前动作需要的物体；只抓杯就只查 dice_cup。选择合适手臂，每个规划/夹爪命令显式传 arm=left/right，使用对应 neutral 位姿。
3. 抓取按用户政策：Pose3R xyz 直接作为零偏移 TCP 目标；motion.plan_target 的 orientation=auto 复用水平 start-to-target yaw。夹爪 open 使用已核对最大开度 1.526 rad。Codex 判断进近位置、执行相应规划；到位后 close。不得把杯物体旋转直接用作夹爪姿态。
4. 闭合结果为 close_not_fully_reached 时查看真实反馈和新图像，不将其自动当作夹紧成功，也不一概当故障。原请求已终结、会话无 fault、图像显示夹持对位时，可以规划短距离抬起并再读图观察是否随动。motion.plan_linear 可独立用于空手或持物，不要求任务 ID、白骰或确认接口。
5. 只有准备罩骰时才查白骰位置。Codex 保存原始杯位、抓取 TCP、抬升位，选择路径和提升高度，按实际图像调整后续动作；没有硬编码的 12 步、6 cm 或两段阶段机。持物平移/垂直升降使用 motion.plan_linear 保持姿态，普通到点 orientation=keep 只约束目标朝向，不能声称路径必定是直线。
6. 需要换算位移时，robot.state 同时提供所选手臂 TCP 的 base 与 neutral 位姿：T_base_neutral = T_base_tcp @ inv(T_neutral_tcp)。用它将物体 xyz 转到 base_link，再计算水平位移；竖直为 base_link Z，不把 neutral Z 当成竖直。不能将二维框当三维坐标。
7. 松手前由 Codex 根据图像和反馈判断物体已支撑；读图不清再观察或请求现场帮助。正常结束后关闭会话，报告实际完成的动作与图像证据。任务是否成功由 Codex 判断，不要求服务端 task_success=true。

## 通用原子调用

所有调用统一使用 `bash tools/agent.sh call CAPABILITY --session "$SID" --input 'JSON'`，字段以 describe 为准：

| 能力 | 输入要点 |
|---|---|
| robot.state | 空对象；读取双方手臂 TCP、夹爪和 calibration_id |
| observation.capture | 空对象；读取返回 artifact 图片，无任务绑定 |
| perception.locate_object | object=dice_cup/white_die，require_depth=true |
| frames.transform | from_frame/to_frame、point_m 或 pose、calibration_id |
| gripper.command | arm、command=open/close；需要 --execute 和明确 request_id |
| motion.plan_target | arm、frame=对应 neutral、position_m、orientation=auto/keep、calibration_id |
| motion.plan_linear | arm、frame=base_link/对应 neutral、delta_m、calibration_id；固定姿态直线路径，支持持物 |
| motion.execute | plan_id；需要 --execute 和明确 request_id |

Codex 审查本次计划后执行，运动不并发。每个计划仍绑定当前起点、手臂、标定及有效期；到期重新规划。运动学/厂商碰撞、关节限位、到位/直线反馈属于底层控制约束，不是 Case 1 阶段要求。

## 中断和证据

请求超时查同一 request_id，不能换 ID 重发未确认动作。需要停止时 session stop；不自动松手/home。仍可能夹持时不无条件关闭会话，只有物体确实支撑后才声明 object-supported。定位失败只影响依赖该位置的下一步，不能否定已完成动作。不要通过随意改阈值、伪造位置或隐藏失败推进。

Codex 自行保存请求/图像引用和判断理由，无须向后端提交通过声明。图像不可见的接触力或盅内状态不能宣称已测得；用可见结果和机器人反馈描述证据即可。
