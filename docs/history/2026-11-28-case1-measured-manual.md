# Case 1：旧版人工测量模式测试

默认入口已改为 [Codex 读图执行](../../tasks/dice/CASE1_CODEX.md)，无需本页的尺寸表。以下仅用于显式传入 `--input-file` 的旧版人工模式。

本页对应 2026-11-28 修正后的 **operator_supervised** 最小闭环：直接使用 PoseBridge 的 `left_neutral` 位姿，不需要 table 坐标系、ArUco 标记或桌面边界测量。代码实现、离线模拟通过不等于真机验收通过。当前未进行新代码的运动、夹爪、带盅和接触实测。仅适用于初始杯口向下、单个白骰的 Case 1；不摇骰、不读点、不记分。每次执行一个操作，现场人员确认后才允许下一步。

`tools/agent.sh case1` 是原子能力的薄封装，不启动另一个控制程序，不使用 Wall-X 推理替代缺失检查，不安装或重启 overlay。会话仍由现有执行引擎持有唯一控制权。需要现场人员能够观察并停止机器人，先结束其他控制入口，再从 mode 1 空闲启动。

## 1. 准备测量配置（不运动）

```bash
ssh xr
cd /home/xr/workspace/BRIGHT2
bash tools/agent.sh list
bash tools/agent.sh describe task.case1.start
bash tools/agent.sh describe motion.plan_linear
bash tools/agent.sh doctor
mkdir -p .build/case1
bash tools/agent.sh case1 template | python3 -c 'import json,sys; print(json.dumps(json.load(sys.stdin)["data"]["config"],indent=2))' > .build/case1/measured.json
```

模板里的 null 都必须填写；不能运行未经测量的示例坐标。该文件仅存几何，不放密钥。确认后的持久配置可放到已忽略、权限 0600 的根 `config.local.json` 的 `case1` 字段；不覆盖其他字段、不输出整个文件。当前只有显式 `--input-file .build/case1/measured.json` 才启用本页的人工几何模式；默认 setup 不读取旧 case1 配置。Wall-X 主机启动器不会把 `case1` 几何传给活动 overlay。

配置字段：

| 字段 | 如何取得与解释 |
|---|---|
| `calibration_id` | 本次 `robot.state` 返回的标定 SHA；不是自行填写的版本名 |
| `profile.T_cup_tcp` | 完整 4×4 刚体变换：把 TCP 坐标变换到 PoseBridge 的杯模型坐标。必须来自测量/示教的抓取姿态，不是直接把杯原点作为 TCP |
| `mouth_center_cup_m` / `opening_axis_cup` | 杯模型坐标中的杯口中心与朝外的单位向量；必须核对模型原点和轴，不假定杯底/杯口/中心一致 |
| `die_center_die_m` | 白骰模型原点到骰子几何中心的向量；只有核实模型原点就是中心后才填 `[0,0,0]` |
| `pregrasp_offset_neutral_m` | 从抓取 TCP 到预抓 TCP 的退让向量，用 left_neutral 表示，长度 30～120 mm；方向须与 base_link Z 垂直，不能把 neutral Z 当成竖直 |
| `cup_inner_radius_m` / `cup_outer_radius_m` | 实测杯口内、外半径，不能填直径 |
| `cup_inner_height_m` / `die_size_m` | 实测杯内净高、白骰边长 |
| `tool_radius_m` | 以 TCP 为中心、包住实际夹爪（含张开手指）的保守球半径。不能为了通过桌面检查而缩小 |
| `lift_m` | 杯口离桌的提升量，40～200 mm；还须超过骰子高度与配置余量 |
| `margin_m` / `position_uncertainty_m` | 几何余量 3～15 mm、实际标定/定位位置误差预算 1～8 mm。若实测误差超过范围，先修正标定，不能填写小值绕过 |

几何检查直接在 left_neutral 中计算。程序从机器人运动学链取得 base_link +Z 在 left_neutral 中的方向；杯口向下、提升、下降均使用这个方向，不引入另一个坐标系。支撑高度参考来自本次初始静置骰盅的杯口，放回使用原始杯位姿。

因此必须现场确认：杯口朝下静置，杯和白骰在同一水平支撑面上，支撑面与机器人 base_link XY 平行。`--horizontal-support-confirmed` 记录这个人工事实；它不是测桌标定，也不冒充独立平面估计。杯/骰中心高度不一致会拒绝任务。旧配置的 table_id、survey_id、boundary_points_m、pregrasp_offset_table_m 不再接受，请重新生成模板。

保留杯口容纳骰子的几何余量、工具包络与白骰/初始支撑高度参考的检查。**没有测量桌边，不能自动验证桌边余量**；由现场人员检查杯体和全臂路径。

`T_cup_tcp` 可由已测量的期望抓取 TCP 位姿计算：`inv(T_left_neutral_cup) @ T_left_neutral_tcp`。`robot.state` 新增 `data.left_tcp_neutral.matrix`，只有机器人已经在经人工检查的正确抓取姿态时，它才可以作为期望 TCP；普通启动姿态不能用于生成抓取偏移。相机位姿、杯位姿和 TCP 必须同一坐标系、同一标定、同一静止场景。人工示教/预定位是独立实机动作，不能与 Agent 会话争用控制器。

## 2. 只读会话，验证定位、几何和整条路径

先确认身体姿态 lift=0.40 m、head pitch=0.24 rad、yaw=0。准备场景：杯口向下放右侧、白骰在中央；取得本次定位后，机器人基座、支撑面和物体的位置不得随意变化。

```bash
bash tools/agent.sh session start
SID='填本次返回的data.session_id'
bash tools/agent.sh call robot.state --session "$SID" --request-id c1-state-001
bash tools/agent.sh call observation.capture --session "$SID" --request-id c1-image-001
```

用状态返回的 `calibration_id` 完成几何文件。现场确认双手空载、白骰身份、路径没有额外障碍物后：

```bash
bash tools/agent.sh case1 setup --session "$SID" \
  --input-file .build/case1/measured.json --operator xr \
  --scene-confirmed --hands-empty --white-confirmed --horizontal-support-confirmed
TASK='填本次返回的data.task_id'
```

该命令依次真实 PoseBridge 定位杯/白骰 → 登记人工白骰身份检查 → 建立任务，不调用测桌接口。每个结果通过才继续，全程不驱动硬件。定位必须深度验收通过，且任务建立时仍未过期；顺序推理耗时导致首个观测过期也会拒绝，不会自动扩大超时或重用旧位姿。已有新鲜定位可同时提供 `--cup-observation` 和 `--die-observation`。

```bash
bash tools/agent.sh case1 preview --session "$SID" --task "$TASK" \
  --operator xr --scene-unchanged
bash tools/agent.sh case1 status --session "$SID" --task "$TASK"
```

`preview` 用虚拟起点逐段预检九段机械臂路线，仍调用真实只读规划服务；不开闭夹爪、不使能、不发轨迹。必须返回 `status=observed`、`data.segments=9`、`data.executable=false`，并在任务中登记 `preflight`。查看返回 artifact 的轨迹和几何，确认包括机械臂本体在内的全部路径与现场障碍物有余量。预检不生成可执行 `plan_id`，每次真机操作还要从实际反馈重新规划。

运动部分保留厂商规划器的碰撞检查；桌面与外部物体可能不在其场景中，额外实现的是相对初始杯口支撑高度的夹爪包络和带盅几何检查，不能声称已经实现全臂环境碰撞检测。直线段每 ≤10 mm 求局部固定姿态 IK、调用原规划器、保留并重定时轨迹，再检查整个插值路径。路径偏差、逆解、限位或 240 秒单操作时长检查失败时拒绝执行，不放宽约束。

只读检查结束：

```bash
bash tools/agent.sh session close "$SID" --request-id c1-readonly-close-001
```

不要执行只读会话的计划，也不要把它升级成运动会话。

## 3. 实机测试顺序

建议分两轮：先空手做已知无障碍区域的小距离直线与停止测试；再做 Case 1。空手测试使用独立 `--allow-motion` 会话，读取 `robot.state` 的 calibration_id 为 CAL，然后：

```bash
# CAL 是本会话 calibration_id；沿 base_link +Z 上移 5 mm，仅规划。
bash tools/agent.sh call motion.plan_linear --session "$SID" --request-id linear-plan-001 \
  --input "{\"frame\":\"base_link\",\"calibration_id\":\"$CAL\",\"delta_m\":[0,0,0.005]}"
# 确认空手、轨迹、现场和当前执行授权后，PLAN 取上一步真实 plan_id。
bash tools/agent.sh call motion.execute --session "$SID" --request-id linear-move-001 \
  --execute --input "{\"plan_id\":\"$PLAN\"}"
```

空手直线测试只接受 1～20 mm 位移。观察 FK 到位和实际方向，验证停止响应后关闭该测试会话。不要用它跳过 Case 1 的抓持或支撑检查。

正式 Case 1 新建会话：

```bash
bash tools/agent.sh session start --allow-motion
SID='填新运动会话ID'
# 重新运行上面的 case1 setup 与 case1 preview，取得新的 TASK。
```

下面三段必须逐条运行。**不是整段复制执行的自动循环，也不能把人工确认写成 for 循环。**

先确认场景自上次检查以来没有移动、当前步骤的全部路径无障碍，然后规划下一步：

```bash
bash tools/agent.sh case1 plan --session "$SID" --task "$TASK" \
  --operator xr --scene-unchanged
```

检查 `status=planned`、`data.summary.step`、`required_check`、轨迹 artifact，以及执行能力名称。保存本次 `plan_id`。60 秒内执行；过期则重新规划：

```bash
PLAN='填本次已检查的plan_id'
# 每个实际操作使用独立且可记住的 request_id；不要重复下面的编号执行新步骤。
bash tools/agent.sh case1 execute --session "$SID" --plan "$PLAN" \
  --request-id c1-open-001 --execute
```

只执行一个操作，结束后任务停在 `awaiting_confirmation`。现场检查通过后，按返回的当前 step/check 确认。例如第一步：

```bash
bash tools/agent.sh case1 confirm --session "$SID" --task "$TASK" \
  --step open --check empty_gripper_open --operator xr --passed
```

确认会记录实际人工身份、时间、新图像和静止反馈，再允许下一步。`--operator` 必须代表真正进行现场检查的人，Agent 不得自己填写通过声明。检查失败用同一 step/check 加 `--failed`，任务进入 blocked，不继续运动。画面遮挡或看不清不能填 passed。

| 顺序/step | 实际操作 | 现场通过时必须核对的 `--check` |
|---|---|---|
| 1 `open` | 张开空夹爪 | `empty_gripper_open` |
| 2 `pregrasp` | 到预抓姿态，允许非直线路径 | `approach_corridor_clear` |
| 3 `approach` | 固定姿态直线进近抓取位 | `fingers_correctly_aligned` |
| 4 `close` | 闭合夹爪，不自动提起 | `cup_secure` |
| 5 `lift` | 沿 base_link Z提起 | `cup_lifted_without_slip` |
| 6 `transfer` | 固定姿态移到白骰上方 | `mouth_above_white_die` |
| 7 `cover` | 沿 base_link Z下降罩住，不做力控下压 | `die_covered_not_pressed` |
| 8 `reveal` | 沿 base_link Z垂直提起 | `vertical_reveal_die_undisturbed` |
| 9 `return` | 回到原停放位上方 | `above_original_parking` |
| 10 `lower` | 降至记录的原始停放位，不自动松手 | `cup_supported_at_original_parking` |
| 11 `release` | 只有上一步确认支撑后才张开 | `cup_released_stable` |
| 12 `retreat` | 沿原进近方向反向撤离 | `gripper_clear_cup_at_original_parking` |

每一步重复“plan → 检查 → execute → 现场检查 → confirm”。`close` 与 `lift` 的 confirm 封装实际调用 `grasp.verify`，证据明确是 `human_operator`，不伪装成力觉/视觉抓持传感器。

闭合遇到物体时可能返回 `unknown` + `gripper_status=close_not_fully_reached`（保存在反馈中）。**只有原请求已终结、任务确实为 `awaiting_confirmation` 且是 `close` 步骤时**，才可通过现场 `grasp.verify` 解决“是否抓稳”的未知。运输超时、会话 fault、其他 unknown 都不能这样放行；先查原请求并停止/检查。闭合接口仍不报告 `grasp_confirmed=true`。

轨迹 TCP 参考限速 0.01 m/s、关节 0.08 rad/s；规划全路径线偏差 ≤1 mm、保持姿态 ≤0.75°，执行反馈监视线偏差 ≤3 mm、姿态 ≤1°；夹爪相对检查点漂移 >0.03 rad 会阻止继续。它们是 FK/夹爪反馈检查，不是独立外部量测，也不是经过实机认证的精度承诺。

## 4. 中断、失败与结束

```bash
# 例：执行请求断线后查原 ID，不能换 ID 重做。
bash tools/agent.sh request status "$SID" c1-open-001
bash tools/agent.sh session status "$SID"
bash tools/agent.sh case1 status --session "$SID" --task "$TASK"
# 必要时停止并检查 idle_confirmed。
bash tools/agent.sh session stop "$SID" --request-id c1-stop-001
```

停止会阻断任务、保留夹爪控制器，不自动松手/home。状态查询在 fault 后仍可读。失败后不自动恢复、不接受后续普通运动，不重启进程或删除会话目录来重试。

完成第十二步人工确认后，`case1 status` 应为 `state=complete`、`task_success=true`、`verification_source=human_operator_plus_robot_feedback`、`autonomous_task_verified=false`，`checks.task=passed_with_operator_evidence`。这表示本次人工监督闭环检查完成，不自动颁发裁判分数。

```bash
# 正常完成且已释放夹爪的会话：
bash tools/agent.sh session close "$SID" --request-id c1-close-001
# 异常保留闭合意图时，仅在物体确实由现场支撑后使用：
# bash tools/agent.sh session close "$SID" --request-id c1-close-supported-001 --object-supported
```

新 Agent 会话退出不会自动回零。需要 home 时另行确认双手空载，执行项目 home 的规划/检查/执行；不要将旧 Wall-X 的 home_on_stop 流程套到这里。

## 5. 保存本轮验收材料

主机 `.build/agent/sessions/<SID>/` 保留请求记录和导出的 artifacts；任务状态在 `artifacts/executions/<TASK>/task.json`，每个执行和人工确认都带证据引用。容器原始材料在 `/tmp/bright2-agent-<SID>/`。`case1 status` 可再次导出最新任务记录；导出失败不是动作失败，不得据此重做动作。

每轮记下：SID/TASK、代码 source_id、calibration_id、物体几何配置、水平支撑人工确认、九段路径预检、每步 request_id/plan_id、十二次人工结论和图像、异常/停止结果。按 Case 1 的四项评分核验抓起、罩住且不压、垂直提起、归位；在 STATUS 记录实际结果，不把离线模拟或仅调用成功当作评分证据。
