# 架构

Codex → 统一 CLI → execution 会话/计划/请求日志 → capabilities 原子能力 → core 运动学与轨迹算法 → adapters ROS/外部服务。

Codex 根据用户目标和观察结果组合原子能力。tasks/dice 中的 Case 1 是参考 SOP，不参与后端执行、状态路由或运动门禁。没有任务阶段锁、Case 1 专用计划或确认接口。

capabilities 中的 motion、gripper、observation、perception、frames 可独立调用。core/motion/cartesian.py 提供固定姿态直线规划与路径验证，支持空手和持物；手臂与夹爪路由支持显式 left/right。execution 只处理通用授权、串行、计划有效性、请求去重和故障。

运行状态、图像、位姿和运动结果由接口提供，任务判断由 Codex 完成。未实现的摇骰/读点/记分等接口仍明确为占位；不可把它们当成 Case 1 抓盅的前置条件。源码边界以 tools/dev/check_layout.py 为准。
