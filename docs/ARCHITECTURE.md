# 架构

Codex → tools/agent.sh → agent CLI/client → execution 会话/计划/请求日志 → capabilities → core / adapters。

- agent：主机调用与容器传输。能力发现不初始化 ROS 或读取密钥。
- capabilities：15 个可用接口的定义与实现；任务判断留给 Codex。
- execution：授权、串行、计划有效期/一次性消费、请求去重、故障与停止；不含业务阶段锁。
- core：frames/kinematics/calibration；motion 中 geometry 提供身体链变换，trajectory 提供轨迹准备与重定时，home 提供回零，arm/cartesian/orientation/shake 提供动作算法。
- adapters/ex001：唯一会话 ROS 后端、双臂/双夹爪、相机与身体；vendor 管理已审查厂商脚本加载和控制器互斥。独立 home 使用 home_trial，和 Agent 会话生命周期分离。
- adapters/posebridge：配置、请求、质量检查与只读预览。没有 Wall-X 依赖。
- tools/calibration：采集、检查与求解；tools/dev 保留键盘、home、版本快照和检查工具。运行时代码不得依赖维护入口。

core 不导入 adapters/agent/execution/tools/rclpy；轨迹消息在构建时延迟导入。Robot 使用厂商服务定义，不修改厂商安装目录。关闭、停止、回零保留不同语义。

旧实验、Wall-X 手动推理和业务占位定义已从当前树删除，清理前完整历史见 Git 提交 fd60e08。部署状态不随源码删除改变。
