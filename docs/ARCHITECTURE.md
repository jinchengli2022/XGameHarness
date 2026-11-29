# 架构

主机的 state 脚本解析参数，经附着终端的 Docker exec 启动 ROS 程序。容器主线程执行 atomic 阶段函数，直接调用 Engine 和硬件适配器。主机提供 PoseBridge、骰子识别和持物记录 I/O。ROS 日志与原子步骤进度输出到终端。阶段 4 抬盅读点后结束，阶段 5 在新的前台进程中重新定位白底黑点骰子，复用阶段 2 的罩骰规划与执行，随后松爪等待自然落桌、原位二次闭爪，将新的白骰和桌面记录关联到本次闭爪；两阶段无需传递旧的回位计划。详见[阶段说明](HARNESS.md)。

- agent：主机调用与容器传输。能力发现不初始化 ROS 或读取密钥。
- capabilities：原子接口的定义与实现；由阶段函数组合。
- execution：授权、串行、计划有效期/一次性消费、请求去重、故障与停止；不含业务阶段锁。
- core：frames/kinematics/calibration；motion 中 geometry 提供身体链变换，trajectory 提供轨迹准备与重定时，home 提供回零，arm/cartesian/orientation/shake 提供动作算法。
- adapters/ex001：ROS 后端、双臂/双夹爪、相机与身体；vendor 管理已审查厂商脚本加载和控制器互斥。独立 home 使用 home_trial，和 Agent 会话生命周期分离。
- adapters/posebridge：配置、请求、质量检查与只读预览。没有 Wall-X 依赖。
- tools/calibration：采集、检查与求解；tools/dev 保留键盘、home、版本快照和检查工具。运行时代码不得依赖维护入口。

core 不导入 adapters/agent/execution/tools/rclpy；轨迹消息在构建时延迟导入。Robot 使用厂商服务定义，不修改厂商安装目录。关闭、停止、回零保留不同语义。

旧实验、Wall-X 手动推理和业务占位定义已从当前树删除，清理前完整历史见 Git 提交 fd60e08。部署状态不随源码删除改变。

直接末端能力 motion.move_target 由 capabilities/motion 处理，core/motion/direct 仅计算目标、TCP 补偿及插值，adapters/ex001/direct 负责双臂持续 pose_cmd；SessionRobot.spin 保持发布，execution 继续负责授权、串行、请求去重及故障停止。该能力不走离线 IK/MoveIt。

motion.plan_cup 接收同一 neutral 中的抓取基准点和杯口方向。阶段 1 取完整骰盅位姿的原点和 +Z，沿进近方向越过原点 20 mm 后闭爪。两种策略共用运动学与轨迹规划。core/motion/orientation.cup_target 在 base_link 中计算重力方向投影，保证 link6 +Z 与杯口相反；侧躺向下抓，竖直附近投影所选物理臂基座原点→中心的水平朝向。TCP 固定旋转单独补偿。输出抓取明确位姿和归正朝向参考，后者未规划路径、不自动运动。adapters/posebridge/validation 将明确返回的中心和轴分别作点/方向变换，输出 cup_geometry_frames；不从旧模型原点/旋转猜测新字段。motion.move_target 仍只接收明确的同 frame TCP 位置和 quaternion_xyzw，不导入抓取策略。

## 固定相机 URDF 快照

`tools/calibration/update_urdf.sh` → `tools.calibration.update_urdf`（主机只读打包/原子保存）
→ `bright2.adapters.ex001.calibration`（ROS 订阅 + GetParameters）
→ `bright2.core.calibration.build_urdf_calibration`（纯计算）。
默认文件 `calibration/urdf-fixed.json` 被新会话打包为 `solution.json`，其内容纳入 source_id/calibration_id。
计算式为 `T_head_neutral = inv(T_base_head_optical) @ T_base_arm @ FK_arm(0)`；
不能以 arm base 替代 neutral。记录相机/两臂基座祖先中的所有活动身体关节，
启动验证 URDF SHA256，坐标和感知操作验证固定身体姿态、TCP 源文件指纹及相机内参。
URDF 没有 TCP 中心 link，因此夹爪偏移仍来自厂商 gripper_tcp.yaml。
旧拟合结果保留作历史证据，不再是默认配置；旧数据格式仍可被显式实验入口读取。

罩骰默认使用 `core/motion/cover.plan_cover` 的三个关键目标：抬起、白骰上方、罩骰。
每个目标使用杯口位置和杯轴方向求逆解，绕杯轴旋转自由，J4 运动代价权重为 1.5。
由原生规划器连接目标，不人工生成抛物线或密集路点。每轮读点后盖回复用
`cover.plan_cover_path`，只给出当前杯心高度的目标上方点和揭盅前罩骰点。
两条路径共用逆解与轨迹拼接，参数和误差保留在摘要中；整条路径规划完成后执行。
旧弧线和距离朝向参数保留给显式调用方，现有 Case 与阶段均使用新的默认策略。

侧向重抓由 `core/motion/shake_setup.plan_regrasp` 生成“竖直抬高 → 操作臂六轴回零 → 原侧向预抓点 → 直线逼近”的完整轨迹。回零和到预抓点使用所选臂的原生关节规划，不调用会移动双臂、头部和升降的整机复位。适配器在落盅完成时保存杯位、抓握到杯心偏移及斜抓变换，供松爪后的抬高目标和侧向抓位计算。阶段 03 与 Case 摇骰共用这一能力；执行前全部四段已经规划，朝向按中轴线偏好尝试，不引入角度或姿态误差验收。
