# BRIGHT2 Agent 工作入口

真机工作目录 `/home/xr/workspace/BRIGHT2`。真机任务不要使用旧 worktree；先重读本目录 AGENTS、docs/STATUS.md 和 tasks/dice/CASE1_CODEX.md。

## 编排与能力

Codex 根据用户目标和实际图像自主组合原子能力。Case 1 仅为参考 SOP，不要求 setup、任务 ID、阶段预检、confirm、尺寸表或提前定位后续物体。
只抓盅只依赖骰盅位置；提升用通用 motion.plan_linear，可持物。用户指定 Pose3R xyz 零偏移抓取，保持水平且 yaw 朝向当前 TCP→目标，夹爪全开后进近闭合。视觉判断必须实际查看新图像，不冒充人工、力觉或物理验收证据。

原子规划和 gripper.command 必须显式传 arm=left/right。Codex 根据两臂状态、图像、目标和规划余量选臂；frame 必须匹配，持物时不切臂，动作不并发。motion.plan_home 保持双臂回零。

先读 README、docs/STATUS.md、docs/AGENT_API.md、docs/ARCHITECTURE.md。能力定义与实现同置 bright2/capabilities，各领域经 registry 汇总；list/describe 和生成文档均来自同一注册表。不存在的业务功能返回 UNKNOWN_CAPABILITY，不绕过到盲目脚本。

## 执行约束

- 默认先 list、describe、doctor；session start 默认只读。运动须有当前用户授权、--allow-motion 会话、--execute 和明确 request_id。
- 先规划再执行本次 plan_id。超时或断线查同一 request_id，禁止换 ID 重做未确认动作。不并发、不排队、不让多个控制程序争用机器人。
- 检查每步结构化结果。observed/planned/succeeded 仅针对接口；checks.task=unknown、grasp_confirmed=false 不表示业务成功。
- 保留反馈时效、标定指纹、坐标、关节/轨迹限位、非活动臂和持物夹爪漂移检查；不得为完成任务放宽。
- stop 不自动张开或 home，保留夹爪控制器；close 可能停用控制器。只有确证支撑后才传 --object-supported；未知负载不可无条件 finally close。
- 感知给物体位姿，不自动生成抓取政策。遵守本次用户明确的零偏移政策；不得混淆杯底、杯口、TCP。PoseBridge 位姿不是点数，J5 摇动不是贴桌合规验收。
- 会话和请求日志在 .build/agent/sessions/。运行期间不删目录、强杀、自动重启或重放动作。

## 开发与维护

- 用户授权清理直接在 xr 主目录开发。先看 Git 状态、当前文件与容器版本。机型为 EX001 x86、双 G 夹爪 quanta_x1_pro/gripper-g；容器内 /opt/xr/bot 路径不能当作主机源码目录。
- core 放共用计算，execution 放通用会话/计划/门禁/日志，adapters 放硬件与外部服务，tools 放维护入口。运行时代码不导入 tools；不增加兼容转发层或业务状态机。
- 厂商 client 和活动 overlay 未确认是可维护源码，不直接改安装目录。本次退役旧 Wall-X 手动开发源码不改变已部署服务，原 home_on_stop=true 与厂商成功 START、STOP、CLOSE 后退出回零行为保持。
- tools/dev/home_robot.sh 默认实际执行：双臂关节全零，再 lift=0.40 m、head pitch=0.24/yaw=0；--preview 只读规划，--dry-run 仅版本检查。这不是 Agent 会话退出路径。
- 厂商 mode 11 为全关节回零，不是 mode 9 双臂回零；不得拿它替代项目 home 或改变 stop/close 行为。
- 密钥只保存在已忽略的根目录 config.local.json，权限 0600。不提交、不打印、不记录密钥；API Key 与 SSH 凭据分开。清理不修改既有私有配置。
- 测试：BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" .venv/bin/python -m unittest discover -s tests -v。未设置快照会跳过厂商测试，不能把跳过当通过。tools/dev/snapshot_vendor.sh 只读复制，不部署。
- 每次开发更新 docs/STATUS.md：改动、验证命令和结果、未解决问题；区分离线、真实 API、只读联调、实机运动。
- python3 tools/dev/generate_capabilities.py 生成能力文档；--check 检查同步。Graphify 是可重建产物，忽略 graphify-out/；代码改变后旧图谱须重建。
