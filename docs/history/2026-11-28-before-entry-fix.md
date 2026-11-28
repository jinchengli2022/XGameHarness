# 当前状态

更新日期：2026-11-28。开发基线提交：`2ccbabb`；本次交付包含 Case 1 人工监督闭环、测桌功能删除及独立 home 零位恢复修复。重构前验收记录见 [历史](history/2026-11-28-before-case1.md)。

## 2026-11-28：Codex 读图执行的简化 Case 1

- 按用户最新要求，默认不再要求尺寸表、T_cup_tcp 或固定人工确认。`case1 setup` 不传 `--input-file` 时自动取得 calibration_id 和 Pose3R/PoseBridge 位姿，直接以 xyz 为零偏移 TCP 抓取点，复用 `horizontal_target` 的水平 start-to-target yaw；不使用物体旋转。夹爪沿用原最大开度 1.526 rad 和闭合控制。
- 预抓沿抓取方向退让 6 cm，提升 6 cm；罩骰使用白骰水平位置和初始抓取高度，归位恢复原位置，持盅阶段保持姿态。它们是动作默认值，不是实测尺寸。简化模式明确 `geometry_clearance_verified=false`，仍保留原生规划、IK、关节限位、轨迹/反馈和请求门禁。
- `observation.capture` 保存有界的会话内图像证据索引。Codex 实际打开图像后，setup/confirm 提交该 image_observation_id 和具体 reason；拒绝动作之前的图像、超过 120 秒的图像和缺失理由。确认不再偷偷拍另一张图作为先前判断的证据。视觉判断标记 codex_visual，机器反馈单独记录，不混写 human_operator 或力觉检测。
- 项目 AGENTS 和 `tasks/dice/CASE1_CODEX.md` 提供“执行 Case 1”的任务入口：Codex 自行调用工具、读图、保存 ID 和逐步推进，仅在不清楚或异常时请求现场协助。默认 setup 不读旧 case1 私有几何段；旧人工测量模式仅在显式 `--input-file` 时保留。
- 当前版本没有内置另一个视觉模型；判断由正在执行任务的 Codex 完成。完成状态为 passed_with_visual_evidence，autonomous_task_verified=false 表示未经过独立实机验收。视觉遮挡下不能确认盅内受力，不能把闭合完成当作力觉抓稳。
- 最终本地 `BRIGHT2_VENDOR_ROOT=/tmp/bright2-vendor .venv/bin/python -m unittest discover -s tests -v` 和 xr `BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" .venv/bin/python -m unittest discover -s tests -v` 均 **248 项通过、无跳过**。日志 `.build/case1-visual-validation/full-local.log`、`full-robot.log`。新增测试覆盖无 profile 的 CLI、旋转坐标下的水平 yaw、零偏移 xyz、完整视觉判断闭环、拒绝旧图/无图/失败判断；旧人工模式回归保留。首次整仓只因新增任务文档未登记目录清单失败，已修正后重跑通过。
- 已同步 xr 源码、AGENTS 入口和任务说明，逐文件校验 SHA256；备份 `.build/case1-visual-validation/before-sync.tar`。两端目录约束、生成能力文档及 diff 空白检查通过，本地编译检查通过。未改私有配置或部署 overlay；本轮尚未 commit/push。此次未启动机器人控制会话、定位、规划服务或实机动作。

## 2026-11-28：独立 home 零位微小越界修复

- 故障证据：xr `.build/home-robot/run-ldJ59F/home.json` 为 `executed=false`；厂商规划器 11:01:18 日志拒绝 `left_arm_joint2=-0.001342 rad`，模型下限为 0，返回 -26。不是升降命令失败。
- `tools/dev/home_robot.sh` 的顺序保持双臂回零 → 升降 0.40 m → 头部 pitch=0.24/yaw=0 → 空闲。只在该独立入口显式开启零位恢复；Agent home、ArUco 及普通运动入口不隐式放宽限制。
- 仅允许零位恰在有效限位边界、越界量不超过 `0.002 rad` 的起点恢复。有效限位仍是 URDF 与现有 EX001 命令限位的交集；该阈值是项目软件策略，不是厂商认可的标定误差。其余越界在规划前拒绝，报出关节、实测值、限位、越界量和阈值。
- 发给厂商规划器的相关起点投影到零边界；最终轨迹首点保留真实反馈，不跳到伪造的零位。首段用 Bernstein 控制点检查单调向合法区间恢复，首段末点及后续轨迹遵守原限位；原速度、加速度、TCP 速度和段间过冲检查保留。执行前额外检查全臂反馈漂移 ≤0.0002 rad，恢复关节不得进一步向外越界，否则拒绝发送轨迹。
- 成功和失败的 `home.json` 增加 `planning`：原始/规划起点、各关节限位、恢复项、拒绝项、当前校验阶段。规划失败时也保留证据，不再只显示错误码。
- 验证：基线 `2ccbabb` 加本次 7 个源码/测试文件的隔离快照 `.build/home-recovery-validation/baseline`，使用本地 `.venv/bin/python`、`BRIGHT2_VENDOR_ROOT=/tmp/bright2-vendor` 运行 `-m unittest discover -s tests -v`，217 项通过、无跳过；快照目录/能力文档检查通过。日志 `.build/home-recovery-validation/isolated-tests.log`。新增 9 项回归覆盖原始反馈、阈值两侧、上下零边界、真实轨迹首点、曲线单调恢复、后续严格限位、执行前漂移、失败证据和其他入口不隐式启用。
- xr `/home/xr/workspace/BRIGHT2` 已同步本次 7 个源码/测试文件并核对 SHA256；备份 `.build/home-recovery-validation/before-source-sync.tar`。在 xr 运行 `BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" .venv/bin/python -m unittest tests.unit.test_home_recovery tests.unit.test_home_robot tests.unit.test_aruco_reach tests.unit.test_smooth_trajectory tests.unit.test_keyboard_arm -v`：58 项通过、无跳过；本地和 xr 均保存 `robot-offline-tests.log`。
- 工作区并行发生 Case 1 契约改动；本地整仓一次检查为 244 项、14 failures/14 errors（Case 1 接口/几何和生成文档不一致），记录在 `local-tests.log`，不能宣称整个未提交工作区全部通过。本次没有覆盖或修复这些并行改动；以上 217 项结论限定于已提交基线加本次补丁。
- 本次仅离线验证，没有启动 ROS home/preview、调用真实规划服务、使能或驱动机器人，也没有安装/重启服务。厂商碰撞检查针对投影后的规划路径；恢复后的微小首段仅做离线几何/轨迹约束检查，尚无该首段的厂商碰撞复核或实机行为验收，不能宣称已实机修复通过。

## 本轮修正：删除测桌功能，Case 1 直接使用 neutral

- 根据用户纠正，Case 1 setup 不再调用 table.estimate，不再需要 table_id、survey_id、桌面边界、ArUco 或 T_neutral_table。沿用 PoseBridge 的 left_neutral 位姿；预抓偏移改为 pregrasp_offset_neutral_m。
- 提升/下降方向使用通过运动学链换算到 left_neutral 的 base_link Z，不能把 neutral Z 直接当竖直。支撑高度来自初始静置杯口位姿及明确人工水平支撑确认，不声称独立测得桌面。环境余量由现场人员核对。
- motion.plan_linear 直接接受 base_link/left_neutral、delta_m、calibration_id。旧 table 参数被严格拒绝。请求门禁、抓取模型偏移、轨迹/夹持反馈检查和逐步人工确认不变。
- 删除 table 能力模块、legacy.table_survey、实验程序、标记配置、启动脚本、专用测试/文档及共用代码里的测桌专用函数；清理 registry、context 和目录检查中的引用。v3 是当前完整契约快照，旧 v1 仅用于仍保留的接口回归。
- 最终整仓回归：本地 `BRIGHT2_VENDOR_ROOT=/tmp/bright2-vendor .venv/bin/python -m unittest discover -s tests -v` 与 xr `BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" .venv/bin/python -m unittest discover -s tests -v` 均为 **242 项通过、无跳过**，包含已合并的独立 home 修复；日志 `.build/case1-neutral-validation/full-local.log`、`full-robot.log`。旧测桌配置测试样例清理后额外运行 `tests.unit.test_settings`，6 项通过。本条是当前整个工作区的验证结果；上方 home 段保留的是当时并行修改期间的历史检查。
- `python3 tools/dev/check_layout.py`（13 个边界）、`python3 tools/dev/generate_capabilities.py --check`、`git diff --check` 在两端通过；本地 Python 编译、`bash -n tools/agent.sh` 通过。回归覆盖旋转 neutral 坐标下仍沿 base_link Z 提升、任意初始高度、不依赖测桌的 setup 和逐步人工闭环。
- 已向 xr `/home/xr/workspace/BRIGHT2` 同步本次 25 个文件并删除 7 个废弃文件，备份 `.build/case1-neutral-validation/before-cleanup.tar`；136 个源码、脚本、配置模板和测试文件 SHA256 两端一致。保留其他并行 home 修复和历史材料，未改私有配置、未安装或重启 overlay。
- xr `doctor`、`describe task.case1.start`、`case1 template` 通过；doctor 为 `executed=false`、`hardware_commands_sent=false`，容器仍为 v00.13.16_bright、活动 overlay settings_version=3。此次修正没有启动新控制会话、调用真实定位/规划服务或驱动硬件；下方 235 项及只读会话证据仅属于上一版。

## Case 1 实现（此前人工模式）

- Case 1 新增现场人工监督最小闭环：setup → 全路线只读 preview → 十二次单步 plan/execute/confirm。只覆盖抓盅、罩住白骰、垂直提起、放回原位；不实现摇骰、读点、13 点游戏。
- `dice.select_white` 保存现场白骰身份确认。杯口、骰子中心和抓取 TCP 使用显式模型偏移/刚体变换，拒绝把物体原点当抓取点。
- `cup.plan_grasp` / `cup.grasp` / `cup.cover_die` / `cup.reveal` / `cup.place` 已实现逐阶段规划和执行；`grasp.verify` 保存真实现场人员的抓稳/无滑脱声明。机器反馈与人工证据分别记录；`gripper.command` 仍不确认抓稳。
- 固定姿态直线使用局部 IK、原生规划服务、原重定时内核及整段插值检查；执行监视 TCP 路径和夹爪漂移。预检全路线不产生可执行计划，真实步骤仍重新规划。失败、场景变化、停止均阻止自动继续；没有恢复/重放或自动松手/home。
- 保留原单会话、一次性计划、请求去重、独占控制和支持物体后关闭的门禁。活动任务禁止基础运动入口绕过阶段。新增停止日志失败保护：先尝试硬件停止，任务记录写入失败不能阻止停止。
- 目前 28 个 available、8 个 not_implemented、5 个 legacy_entrypoint；v3 契约快照增加（v1 仅保留仍有效的原接口），v1 未涉及接口保持不变。目录边界不变，没有新增兼容层或实验导入。
- 根 `config.local.json` 支持主机专用 case1 几何段，未读取/改写现有私有配置；不会把该段发给 Wall-X overlay。

## 此前验证（移除 table 依赖前）

- 本地 `BRIGHT2_VENDOR_ROOT=/tmp/bright2-vendor .venv/bin/python -m unittest discover -s tests -v`：235 项通过、无跳过；日志 `.build/case1-validation/local-tests.log`。包含模拟完整十二步、真实规划函数的模拟 native planner 路径、错误坐标/过期观测/绕行/反馈偏离/失败支撑/只读门禁/错误执行器/计划重放/磁盘失败。
- `python3 tools/dev/check_layout.py`：13 个目录边界无差异；`python3 tools/dev/generate_capabilities.py --check`、Python 编译、shell 语法、无第三方依赖发现和 `git diff --check` 通过。
- xr `/home/xr/workspace/BRIGHT2` 已同步本轮源码/文档/测试，未提交 Git；同步前无未关闭 Agent 会话，未覆盖私有配置或安装/重启活动 overlay。同步前文件备份 `.build/case1-validation/before-source-sync.tar`。
- xr `BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" .venv/bin/python -m unittest discover -s tests -v`：235 项通过、无跳过；日志 `.build/case1-validation/robot-offline-tests.log`。本地与 xr 验证日志已保存在本地 `.build/case1-validation/`。
- 新源码真实只读会话 `s-f53e726a4117469bb0a44525`：doctor、start、robot.state（含 left_tcp_neutral）、采图和 close 通过，全部 executed=false；关闭 idle_confirmed=true、control_changed=false，未留下活动会话。记录 `.build/case1-validation/readonly.json`。client 仍为 v00.13.16_bright，原活动 Wall-X overlay settings_version=3 未变。
- 本轮未调用 PoseBridge 推理，未做实际场景 setup/九段路径 preview，也没有进行硬件运动、夹爪、带盅或接触试验。

## 真机入口与待验收（此前人工模式）

完整配置、命令和每步检查表见 [Case 1 测试手册](development/CASE1_TEST.md)。当前需要核对该现场的杯/骰模型几何、抓取变换、夹爪包络和误差预算；不再要求测桌边界或标记，不能用模板 null 或模拟测试数值上机。先填实测配置、只读预检全部九段路线，再做空手直线/停止试验，最后逐步带盅验收。

该版本是 operator_supervised，不是全自主视觉/力觉闭环；任务完成标记 autonomous_task_verified=false。外部障碍物可能不在厂商碰撞场景中，额外几何检查只覆盖工具/杯/骰子及初始杯口支撑高度参考，不包含桌边，现场人员必须检查全臂路径。没有力控接触或自动滑脱检测。完整 13 点业务和其他 Cases 仍未实现。
