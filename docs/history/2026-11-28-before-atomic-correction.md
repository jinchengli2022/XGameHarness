# 当前状态

更新日期：2026-11-28。真机代码目录：`/home/xr/workspace/BRIGHT2`。

## 2026-11-28：Agent 显式选择左臂或右臂

- 基础到点、点动、直线、J5 摇动规划及 gripper.command 必须传 arm=left/right；由 Agent 根据新图像、两臂状态、目标和路径规划选择。Case 1 start/setup 显式选臂，整条任务（含后续白骰绑定）沿用同一 arm。省略 arm 的旧调用会拒绝，执行仍只接收一次性 plan_id。
- 规划组、运动学、neutral/TCP 变换、12 关节轨迹采样列、到位反馈和夹爪控制器/话题按所选臂路由；另一臂保持。坐标系不匹配、计划选臂变化、持物切臂和 Case 1 中途换臂被拒绝。项目 home 仍为双臂回零，不支持单臂 home；未实现接口仍不执行。
- robot.state 增加双臂 TCP、grippers.left/right 和 selected_arm；原 gripper 表示当前所选侧。stop 保留两侧控制器，某侧夹爪停止失败仍尝试停臂；close 沿用支撑门禁并清理本会话激活的控制器。旧键盘入口保持左臂。
- 更新 AGENTS、Codex Case 1 入口、接口文档和 v4 契约快照；保留共享工作区同期的“先抓盅、后定位白骰”改动。没有添加兼容转发层。
- 最终本地 `BRIGHT2_VENDOR_ROOT=/tmp/bright2-vendor .venv/bin/python -m unittest discover -s tests -v` 与 xr `BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" .venv/bin/python -m unittest discover -s tests -v` 均为 **265 项通过、无跳过**。日志 `.build/arm-selection-validation/full-local.log`、`full-robot.log`。新增 14 项选臂专项覆盖右臂完整 Case 1 两种模式、点动/直线/J5、双臂 TCP 反馈、右夹爪控制器隔离、左右坐标/计划错配和停止失败路径；包含同期 Case 1 分段定位回归。
- 已向 xr `/home/xr/workspace/BRIGHT2` 同步 33 个源码/测试/文档文件并逐文件核对 SHA256，备份 `.build/arm-selection-validation/before-sync.tar`；最终记录另同步本节。两端目录约束、能力生成文件及 `git diff --check` 通过，本地 Python 编译和 shell 语法通过。未修改私有配置、安装/重启 overlay 或 commit/push。
- xr `describe motion.plan_target`、`describe task.case1.start` 和 doctor 通过；client 仍为 v00.13.16_bright、活动 overlay settings_version=3，doctor 为 hardware_commands_sent=false。源码 source_id=`f0fff30d6d7f4a810e02635d21e9b7aa72f1d7d75c7a1f40921abada0619774a`。
- 新只读会话 `s-d66ff6a792674c90ac698749` 初始化被 `stale joint state` 拒绝，记录 `.build/arm-selection-validation/readonly.json`：state=failed、executed=false、last_stop=null。未进入 robot.state 或夹爪/运动执行；未放宽反馈时效、强杀、重启或重试。因而本轮未完成真实双臂状态/双夹爪接口联调，需在反馈恢复后验证，不能将离线通过写成只读或实机通过。
- 此轮尚未进行实机运动、夹爪动作或带物体验收；接口实现与离线测试不代表右臂物理行为已验收。

## Case 1 分两段：先抓盅，再定位白骰

- 默认视觉模式 setup 只请求骰盅定位，不再请求或依赖白骰 observation。第一段 preview 只检查预抓、进近、提升三段运动。
- lift 读图确认后返回 next_action=locate_die；新增 case1 locate-die / task.case1.bind_die，以当前持盅反馈和动作后新图像登记白骰新定位，再预检罩骰/揭盅/归位六段运动。原始杯位和抓取朝向保持不变；原左右臂选择改动保留。
- 白骰定位失败不会自动松手、关闭持物会话或回滚抓盅；只有后半段等待定位。此改动不声称解决 PoseBridge 白骰 pose_unavailable 或相机/反馈过期。
- 验证与同步结果待补记；此次未启动实机动作。

## 2026-11-28：Codex 读图执行的简化 Case 1

- 按用户最新要求，默认不再要求尺寸表、T_cup_tcp 或固定人工确认。`case1 setup` 不传 `--input-file` 时自动取得 calibration_id 和 Pose3R/PoseBridge 位姿，直接以 xyz 为零偏移 TCP 抓取点，复用 `horizontal_target` 的水平 start-to-target yaw；不使用物体旋转。夹爪沿用原最大开度 1.526 rad 和闭合控制。
- 预抓沿抓取方向退让 6 cm，提升 6 cm；罩骰使用白骰水平位置和初始抓取高度，归位恢复原位置，持盅阶段保持姿态。它们是动作默认值，不是实测尺寸。简化模式明确 `geometry_clearance_verified=false`，仍保留原生规划、IK、关节限位、轨迹/反馈和请求门禁。
- `observation.capture` 保存有界的会话内图像证据索引。Codex 实际打开图像后，setup/confirm 提交该 image_observation_id 和具体 reason；拒绝动作之前的图像、超过 120 秒的图像和缺失理由。确认不再偷偷拍另一张图作为先前判断的证据。视觉判断标记 codex_visual，机器反馈单独记录，不混写 human_operator 或力觉检测。
- 项目 AGENTS 和 `tasks/dice/CASE1_CODEX.md` 提供“执行 Case 1”的任务入口：Codex 自行调用工具、读图、保存 ID 和逐步推进，仅在不清楚或异常时请求现场协助。默认 setup 不读旧 case1 私有几何段；旧人工测量模式仅在显式 `--input-file` 时保留。
- 当前版本没有内置另一个视觉模型；判断由正在执行任务的 Codex 完成。完成状态为 passed_with_visual_evidence，autonomous_task_verified=false 表示未经过独立实机验收。视觉遮挡下不能确认盅内受力，不能把闭合完成当作力觉抓稳。
- 最终本地 `BRIGHT2_VENDOR_ROOT=/tmp/bright2-vendor .venv/bin/python -m unittest discover -s tests -v` 和 xr `BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" .venv/bin/python -m unittest discover -s tests -v` 均 **248 项通过、无跳过**。日志 `.build/case1-visual-validation/full-local.log`、`full-robot.log`。新增测试覆盖无 profile 的 CLI、旋转坐标下的水平 yaw、零偏移 xyz、完整视觉判断闭环、拒绝旧图/无图/失败判断；旧人工模式回归保留。首次整仓只因新增任务文档未登记目录清单失败，已修正后重跑通过。
- 已同步 xr 源码、AGENTS 入口和任务说明，逐文件校验 SHA256；备份 `.build/case1-visual-validation/before-sync.tar`。两端目录约束、生成能力文档及 diff 空白检查通过，本地编译检查通过。未改私有配置或部署 overlay；本轮尚未 commit/push。此次未启动机器人控制会话、定位、规划服务或实机动作。

## 入口修正

- 已确认旧 worktree `/home/xr/.codex/worktrees/2406/BRIGHT2` 仍为 `5b1d956`，没有主目录中尚未提交的视觉模式改动。截图中尺寸模板和人工确认要求来自这个旧副本。
- 真机执行统一切到 `/home/xr/workspace/BRIGHT2`，重新读取该目录的 AGENTS 和 tasks/dice/CASE1_CODEX.md；不从旧 worktree 推断当前能力。读取入口后由 Codex 继续任务，不要求用户填写配置表。
- 旧人工模式与 home 修复的详细记录已移到 [历史记录](history/2026-11-28-before-entry-fix.md)。home 修复保留，真实硬件验证状态未改变。
- 此次只修正文档与工作副本入口，未执行机器人动作。此前两端 248 项离线测试通过；本次校验文档入口、能力生成文件与目录约束。
