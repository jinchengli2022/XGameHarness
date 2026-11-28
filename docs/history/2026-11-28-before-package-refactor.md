# 当前状态与开发交接

记录日期：2026-11-28，Asia/Shanghai。

## 最新：2026-11-28 Agent 原子能力入口、持续会话与骰子 SOP

- 用户要求先整合已有原子能力、给缺失能力留接口，使后续 Codex 在机器人主机仓库中读文档、发现能力并逐步调用；本轮不要求完成整局。新增 `bright2/agent/` 和 `tools/agent.sh`，不改厂商安装目录、不安装/重启 overlay，原键盘、定位、home 和 Wall-X 入口保留。
- 机器可读清单包含 **14 个 available、17 个 not_implemented、6 个 legacy_entrypoint**。已接入真实状态/头部采图、PoseBridge 骰盅或白骰定位、同一候选标定的坐标换算、左臂绝对点/小步/J5 摇动/项目 home 规划、一次性计划执行、左夹爪、会话/请求查询和停止/关闭。`available` 是代码接入状态，不等于新适配层的运动实机验收。双关节、平移往复、ArUco 到点、桌面/相机标定和 Wall-X 独立试验保留原入口，明确不能通过通用 call 偷偷启动。
- 新服务端持有原共用锁，持续保留同一个 ROS/夹爪上下文；CLI 通过 Unix socket 发结构化请求，不再依赖 TTY 按键。默认只读；实际动作需运动会话、显式 execute 和请求 ID。单请求、不排队；请求执行前持久写入日志，同 ID 同参数复用结果，冲突拒绝；计划 60 秒有效且一次性消费，绑定状态/起点/夹爪/标定。源码、候选标定或厂家关节限值变化会阻止旧会话执行。超时/客户端退出返回 unknown，禁止新 ID 重放未确认动作。
- 停止与关闭分离：stop 尝试取消/切空闲，保留夹爪控制器，不张开、不 home，并使会话不可继续运动；必须查看 idle_confirmed。有闭合意图时 close 要求物体支撑声明，关闭可能停用本会话激活的夹爪控制器。关闭反馈丢失返回 CLOSE_UNCONFIRMED/unknown，不能报告无副作用。没有实测新入口中断后的负载保持和停止延迟。原 Wall-X `home_on_stop=true`/mode 11 退出回零不变。
- PoseBridge 新入口显式选择 `dice_cup` / `white_die`，原 shell 默认杯行为不变。采用同会话 begin/finish 时间戳监视，避免在保持夹持时另起要求 mode 1 的旧 worker；默认要求 `pose_validation.status=accepted`，核验新帧、同步反馈、静止/时效/对象/刚体和标定，始终不配置抓取 TCP 偏移。杯中心/开口方向按响应保留并校验；没有读点结果。重复观测 ID 明确是历史结果；中断的同 ID 不重新调用外部推理。本轮只做适配与离线测试，未通过新入口发真实 PoseBridge 推理，mode 29 夹持中取观测仍待实机联调。
- 抓取、抓稳、扶正、桌面几何、白红身份、罩骰、贴桌摇、垂直揭盅、放置、读点、合规、账本/策略/播报/恢复均保留明确 schema 和阻塞原因，调用返回 `NOT_IMPLEMENTED`/退出码 4，零硬件副作用。新增 `docs/AGENT_API.md`、`docs/DICE_SOP.md`，更新 AGENTS/README/ARCHITECTURE。SOP 覆盖六个 case 和逐步证据；≤7 必须继续、13 必须停止，8～12 策略和爆分处理尚需定义，不用随机骰点作为评分。
- 离线验证：本地 `BRIGHT2_VENDOR_ROOT=/tmp/bright2-vendor .venv/bin/python -m unittest discover -s tests -q` 和 xr `BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" .venv/bin/python -m unittest discover -s tests -q` 各 **201 项通过，无跳过**。新增 34 项覆盖发现无副作用、严格输入、未实现接口、白骰选择兼容、一次性/过期计划、重复/冲突请求、执行中查询与停止、夹持关闭前置、关闭不确定性、坐标往返/标定与身体门禁、定位深度/对象/时效、通信超时和观测重放。真实 socket 测试使用假的运动 backend，不是实机动作验证。Python 语法、shell 语法、文档链接、两端 diff 空白检查通过；最终 22 个改动文件逐项同步核对。
- xr 只读联调：会话 `s-1e71c005d8144321a915b156`，`allow_motion=false`，真实 robot.state、头部 JPEG/同步状态采集、head_camera↔left_neutral 往返（数值误差约 8.33e-17 m）通过；左 J5 +0.2° **仅规划**通过，相同 request_id 返回同一 plan_id。随后 stop/close 成功，`control_changed=false`、`idle_confirmed=true`、`gripper_cleanup.deactivation_needed=false`，最终记录 closed/mode 1，独立复核锁已释放。坐标往返是数学自洽性，不是物理定位精度。记录在 xr `.build/agent-refactor/` 与 `.build/agent/sessions/<session_id>/`，本地副本 `.build/agent-refactor/xr-evidence/`。
- 仓库同步前核对 xr 最新 HEAD `4ffdfd5`（期间原工作已合并提交），逐文件比较，未覆盖并发改动；修改前文件备份到 xr `.build/before-agent-capabilities-20261128-100328/`。本轮不读出/修改根密钥文件、不发机器人运动/夹爪命令、不调用 Wall-X 云端。`doctor` 核对镜像仍为 `v00.13.16_bright`，活动手动 overlay 为 `/opt/bright2/releases/42c00cdeeee420fbc171/python`、settings version 3，与主机 version 4 仍不一致；新原子层独立运行，不代表旧手动入口已完成升级。
- 补充本次阅读时发现的既有运行证据：键盘 `run-qyIDWw` 已有绝对到点、开合及两次三周期摇动记录，闭合为 `close_not_fully_reached`、`grasp_confirmed=false`；独立 `run-iEDfYX` 已有项目 home 成功，ArUco `run-aeJWsS` 已有完整顺序成功。它们更新旧条目“待实测”的局部状态，但不证明杯口贴桌、夹稳、骰子未飞出或完整任务成功；本轮没有重新执行这些动作。


## 最新：2026-11-28 朝向沿起终点水平连线，夹爪保持水平

- 用户明确只约束夹爪朝向沿起点到终点的水平连线，不要求移动轨迹为直线。已将默认 `--target-orientation auto` 从自由选向改为固定几何规则：每次 `g` 读取当前 state，以当前 TCP→输入目标 XYZ 的 **base_link XY 投影**确定航向，夹爪上方向保持 base_link +Z，目标 XYZ/Z 不变。Pose3R/PoseBridge 的物体旋转不参与；本次规划中目标朝向固定，不按运动途中残余位移重新转向。
- 只读核对现有 EX001 G 夹爪 URDF：`left_gripper_connector` 无旋转，指尖沿 link6 +X，两指在 XY 平面开合；采用 link6 +X 前向、+Z 上向。目标夹爪旋转三列为 `[d, Z×d, Z]`，再乘固定 TCP 旋转偏置形成 TCP 目标；当前 TCP 偏置旋转近单位阵，但实现和测试仍处理非单位旋转。水平参考不是外部测量的桌面法线。
- `target_orientation.horizontal_target` 分离构造理想目标；`solve` 同时约束完整位置和旋转，候选须 ≤1 mm / 0.5° 模型误差，不会为可达而换朝向。仍保留原关节 2° 余量、J5 摆幅余量、转轴倾斜及真实规划器检查。水平距离不足 1 mm（含纯竖直移动）时明确拒绝，指定朝向无合格逆解也拒绝；`keep` 仍可显式使用原保持朝向策略。预览增加航向，日志记录起点/方向向量/理想目标与实际 IK；到位相对理想水平目标按原 10 mm / 3° 检查。
- 本地与 xr 各 **167 项测试通过，无跳过**：`BRIGHT2_VENDOR_ROOT=/tmp/bright2-vendor .venv/bin/python -m unittest discover -s tests -v`；xr 对应 `BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" .venv/bin/python -m unittest discover -s tests -v`。更新原自动朝向测试，新增四象限/目标高度不改变航向、非单位 TCP 旋转、水平距离退化/起点改变重算、真实 EX001 关节模型可达样例等覆盖。新增 `tests/fixtures/ex001_left_arm.urdf` 为只读 URDF 的六关节摘录，记录原文件 SHA256；该模型样例得到水平前向目标，位置误差约 1e-11 m、角误差约 3e-6°，不当作物理测量。diff 检查通过。
- 真实只读命令 `bash tools/dev/keyboard_left_arm.sh --target-left-neutral 0.307464 -0.115959 -0.092778` → **run-l6veqs**：当前 TCP→目标的水平距离约 147.494 mm、航向 −50.617°。在现有关节及余量约束下最佳候选位置误差显示 0.00 mm，但朝向误差 **1.76° > 0.5°**、J5 倾斜 4.57°，故 `status=failed`、`executed=false`，未进入完整路径规划，夹爪无需停用。这是拒绝证据，不能记为该实际目标可达或运动通过；未放宽误差或回退到旧自由朝向使其通过。
- 已同步代码、测试、说明到 xr，旧文件备份 `.build/before-horizontal-heading/`。重新启动原键盘命令生效；仍 `g` 预览 / `y` 执行。未增加直线轨迹或全程水平约束，途中仍可按 MoveIt 路径旋转。未使能/切模式/驱动机械臂或夹爪，未调用云端 API、安装或重启服务；带盅实际姿态和运动仍未验证。

## 最新：2026-11-28 绝对到点自动选择朝向

- 用户要求到目标点时计算合适朝向，不再一直保持原始朝向。新增纯计算 `bright2/target_orientation.py`，键盘绝对目标默认 `--target-orientation auto`，`g` 规划后仍需 `y` 执行。目标保持左夹爪 TCP 中心、`left_neutral` 米坐标、零偏移、不自动夹取。`--target-orientation keep` 保留旧位置优先逆解及相对起始朝向最多 10° 的策略；小步平移、关节点动、PoseBridge 和独立 ArUco 入口未改。
- 自动逆解使用活动 URDF/完整 TCP 偏置，以位置和第 5 轴接近基座竖直为目标，最多 10 个确定性初值有界求解。候选模型位置误差 ≤1 mm，轴倾斜 ≤共享摇动门限减去 3° 朝向到位容差（当前 10−3=7°）；各关节留 2° 限位余量，J5 另留本次 `--shake-amplitude-deg` 双向摆幅。合格候选中按相对当前关节变化范数选择，不约束总朝向变化为 10°，不保证全局最优。无解拒绝，无静默回退；目标路径继续通过 MoveIt 及原全曲线重定时检查。预留摆幅仅检查关节界，后续 `k` 仍需检查完整扫掠。
- 自动目标保存并显示所选 RPY(base_link)、相对起始旋转角、目标转轴倾斜及 IK 质量。到位检查改为 10 mm / 相对**已选目标朝向** 3°，同时检查实际 FK 的 J5 倾斜 ≤共享门限，稳定 0.2 秒，超时停止不重试。keep 仍为相对起始朝向 10°；小步门限、0.02 m/s TCP / 0.10 rad/s 关节限速、120 秒最长绝对轨迹未改。
- 同步到 xr 后真实只读命令 `bash tools/dev/keyboard_left_arm.sh --target-left-neutral 0.307464 -0.115959 -0.092778` → **run-i29crE**，`preview_ready`、`executed=false`。当前反馈已接近零姿态；规划距离约 179.9 mm、时长 37.271 s，目标朝向相对当前改变 21.747°、RPY约 [-1.16,5.85,-20.03]°，目标 J5 倾斜 5.965°，模型位置误差约 0.0255 mm，10 个合格候选。整条轨迹右臂命令变化为 0，夹爪无需停用。该记录是实际 ROS 只读规划成功，不是实机运动/到位成功。
- 旧夹盅姿态快照的离线复算得到约 30.4° 朝向变化、3.85° 倾斜和 0.022 mm 模型误差；与本轮新反馈不同，不混作当前结果。开发中 `run-ycExlM` 采用初版固定 5° 候选门限而拒绝；最终候选门限按共享 10° 减到位容差得 7°，摇动本身的 10° 门限未再放宽。
- 本地 `BRIGHT2_VENDOR_ROOT=/tmp/bright2-vendor .venv/bin/python -m unittest discover -s tests -v` 与 xr `BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" .venv/bin/python -m unittest discover -s tests -v` 各 **164 项通过，无跳过**。新增 4 项覆盖可旋转超过 10°、坐标/TCP 偏置、关节和摆幅余量、到位相对新朝向、无解及无效输入拒绝；旧 keep/交互确认/点动/夹爪/摇动回归通过。diff 检查通过。
- 本次代码/测试/说明已同步 xr，备份 `.build/before-auto-orientation/`。无需安装或服务重启，重新启动键盘脚本生效。没有发运动或夹爪命令、没有使能/切模式/调用云端 API。朝向依据可达性和摇动轴选取，没有物体朝向/夹取面/杯柄信息，不是自动抓取姿态规划；带盅旋转、桌面/杯口接触及实机到位精度仍未验证，规划场景也未自动附加骰盅模型。

## 最新：2026-11-28 单轴摇动转轴倾斜门限放宽到 10°

- 用户明确要求在当前已夹住骰盅的位置直接摇，不再为 5° 姿态门限调整位置。共享 `bright2/wrist_shake.py` 新增 `WRIST_AXIS_TILT_LIMIT_DEG=10`，键盘 `p`/`k` 与 `tools/dev/test_wrist_shake.sh` 的单 J5 入口一致。超出 10° 仍拒绝；报告记录实际倾斜和允许值，键盘 `p` 显示门限。运动幅度、频率、速度/加速度、关节/路径检查和夹爪控制未变。
- `horizontal_geometry` 支持显式 `max_tilt_deg`，独立 J1/J5 双轴试验明确传 5°，避免此次单轴放宽隐式扩大其他实机试验范围；未改变双轴波形、28 ms 同步补偿或验收条件。
- 使用上一轮只读复制的当前会话 `bright2-keyboard-s2Tdd5` 末次拒绝事件、活动 URDF 做离线复算：实际轴倾斜 **6.544960470273°**，在新 10° 门限下通过。该复算未调用机器人规划服务，不代表完整扫掠规划或带盅摇动通过。当前运行中的 Python 仍持有旧版代码，未修改其内存、发送信号或终止会话；需要用户先托稳骰盅后退出、重启原键盘命令，重新 `c` → `k` → `y`。退出不主动回零，但原清理流程不保证夹持力。
- 本地 `BRIGHT2_VENDOR_ROOT=/tmp/bright2-vendor .venv/bin/python -m unittest discover -s tests -v` 与 xr `BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" .venv/bin/python -m unittest discover -s tests -v` 各 **160 项通过，无跳过**。新增边界覆盖 6.54°/6.57°/10° 通过、10.01° 拒绝，以及显式 5° 仍拒绝；既有共享轨迹、限速、会话和双轴测试通过。diff 检查通过。
- 已同步源码、测试和按段文档更新到 xr；原文件备份 `.build/before-wrist-tilt10/`。当前客户端仍为 `v00.13.16_bright`。本轮无使能/切模式/机械臂运动/夹爪命令、无云端 API、无安装/服务重启。10° 是用户要求的姿态容许范围，不是厂家负载保证；带盅抓稳、倾斜摆动的上下位移和桌面接触仍未验证，未实现贴桌力控。

## 最新：2026-11-28 J1/J5 空手双轴摇动与同步补偿实测

- 用户指定 J1 ±3°、J5 ±5° 同向同步，先空手悬空验证；首轮后确认幅度/节奏合适，要求先处理同步误差。新增独立 `bright2/two_joint_shake.py`、`tools/dev/test_two_joint_shake.sh`、`tests/test_two_joint_shake.py` 与 `docs/TWO_JOINT_SHAKE.md`。默认左臂、1.3 Hz、3 周期、只读预览，`--execute` 实际运动；尚未接入键盘 `k`，不改其单 J5 共享实现。
- 原同相指令 `run-14XEaG` 两轴都完成三周期，实测巡航约 1.3 Hz，但最大归一化同步误差 **0.3558 > 0.35**，因此如实记失败并确认空闲。J5 两次巡航正向过零比 J1 落后 27.55/27.81 ms，RMS 同步误差 0.1677。未放宽验收或持续失步门限。
- 新增 `--joint1-delay-ms`（0～40 ms），当前默认 **28 ms**：延后跟随较快的 J1 指令，各轴波形/幅度/频率不变，保持同一条轨迹和 C2 起停。重构时间节点并校验连续关节位置/导数边界；补偿不再沿原 3:5 指令直线，所以重新逐段调用真实规划器检查完整补偿路径，拒绝绕路和其他关节移动。443 个时间区间内 441 条非零边通过，每区间关节运动上界 ≤0.005 rad；是离散数值检查，不保证连续时间或未建模外部物体无碰撞。
- 本独立空手试验预算：J1/J5 速度均 1.2 rad/s，加速度分别 4.0/6.5 rad/s²，与厂家/URDF 限制取小并留 10% 余量；独立 TCP 预算 0.4 m/s 并留 10% 余量，补偿后采样峰值约 0.321 m/s。未修改厂商运动参数或其他入口默认预算。保留转轴 ≤5°、标定指纹、状态/模式新鲜度、起点、身体和其他关节保持检查及共用互斥锁。
- 补偿只读预览 `run-VC3kLZ` 成功，`executed=false`。实机 `bash tools/dev/test_two_joint_shake.sh --joint1-delay-ms 28 --execute` → `run-M58Gyi`，**coupled_shake_complete**：J1 −3.054°～+3.032°，J5 −5.049°～+5.071°，各三周期；实测巡航 1.3000/1.2991 Hz，两个过零时差降至 **1.85/2.37 ms**。最大同步误差 **0.1384**，RMS **0.0551**（下降约 67%）；结束偏差 −0.066°/−0.459°，其他关节最大漂移 0.002685 rad。841 条关节反馈与 845 条控制器状态已记录；控制器 feedback 过零时差约 1.87/2.50 ms，reference/output 确认命令错开约 28 ms。未把时序补偿效果推断为具体驱动故障原因。
- 结束确认 mode 1 ready。独立只读停止复核最后一秒 251 条反馈，双臂各关节范围均 0 rad。两轮原始结果、`sync-analysis.json`、`stop-readback.json` 在本地/xr `.build/two-joint-shake/`；未经补偿首轮的停止和约 79.6 mm TCP 水平跨度分析也保留，跨度来自候选 TCP 模型而非杯口测量。
- 本地 `BRIGHT2_VENDOR_ROOT=/tmp/bright2-vendor .venv/bin/python -m unittest discover -s tests -q` 与 xr `BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" .venv/bin/python -m unittest discover -s tests -q` 各 **159 项通过，无跳过**；shell 语法和 diff 空白检查通过。覆盖连续限位、轨迹比例、双轴验收、持续失步、失败清理、精确延时/C2 起停及补偿路径绕路拒绝。最终默认 28 ms 已保存并同步 xr；实际成功运行使用的显式参数与默认相同。
- 本轮实际运动仅为空手双轴摇动，没有夹爪指令、云端 API、安装 overlay 或服务重启。28 ms 是当前左臂姿态/1.3 Hz 的实测补偿，其他姿态/频率/负载/右臂仍待验证；尚未实现夹盅贴桌摇骰、骰子点数识别或完整任务规划。

## 最新：2026-11-28 两个摇动入口共用参数与运动实现

- 用户要求键盘摇动与 `bash tools/dev/test_wrist_shake.sh --execute` 保持一致，并考虑独立脚本后续会变化。已撤销上一轮键盘专用的 0.5 Hz / 0.5 rad/s / 1.0 rad/s² 和较窄参数范围，统一到 `bright2/wrist_shake.py`。当前共享默认：左 J5 ±7°、请求 1.2 Hz、3 周期，速度/加速度预算 1.2 rad/s、6.5 rad/s²，仍与厂家/URDF 上限取小并保留 10% 余量。当前范围统一为 1～20°、0.2～1.5 Hz、2～8 周期。既有厂家限位和水平转轴门禁未放宽。
- 新增共享 `add_motion_arguments`、`validate_settings`、`prepare_motion`，独立执行和键盘都经过同一默认参数、几何/扫掠、`build`/`wave`、重定时及 ROS 轨迹构造。`assess_motion`、`feedback_complete` 统一完成判定；`moving_joints` 报告契约供两个适配层判断非活动关节，当前仍仅 J5，未实现多关节摇动。键盘只承担已有会话/夹爪监测，不再维护独立运动预算或复制轨迹组装。
- 键盘新增同义显式预算 `--shake-max-velocity-rad-s`、`--shake-max-acceleration-rad-s2`；其余参数使用 `--shake-*`，独立入口使用去掉该前缀的同名参数。显式覆盖只针对当前运行，不持久保存为另一入口的默认值。两 shell 注释和文档已指向共享实现：以后改默认参数/波形/完成判定改 `wrist_shake.py`，不要只在一个 shell 硬编码。启动脚本复制一次源码，更新后需要重新启动键盘会话，不热加载。未来若改变接口或动作类型，应一起维护共享规划报告和反馈契约并跑两入口回归。
- 交互仍为 `c` → 现场确认夹稳 → `k` → `y`。运动正常完成后键盘保持当前会话和夹爪命令；独立入口仍按原流程切空闲。异常退出清理未改变。轨迹一致仅指相同状态/参数/限制下的控制指令，不证明负载下实测运动效果一致。
- 本地 `BRIGHT2_VENDOR_ROOT=/tmp/bright2-vendor .venv/bin/python -m unittest discover -s tests -v`、xr `BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" .venv/bin/python -m unittest discover -s tests -v` 各 **151 项通过，无跳过**。比较了键盘轨迹与独立共享生成器逐点的位置/速度/加速度/时间及限制指标；测试变更共享默认值后两 CLI 同步、调用共享规划器、显式预算传递、厂家低限，以及既有闭合/取消/正常保留会话/中断路径。shell 语法与 diff 检查通过。
- 已核对修改前 xr 的独立源码与脚本指纹，备份到 `.build/before-shared-shake/`，同步本次代码、测试、脚本注释及按段文档更新，保留其他工作。无需安装或重启服务。本轮没有调用机器人规划服务、发运动/夹爪命令或云端 API；没有新实机摇动证据。上轮当前姿态 5.63° 的真实只读拒绝记录仍见 `run-WGvN6a`，本轮未重新测量。带盅负载、夹稳、贴桌、实际摇骰效果仍未验证，原小步跟踪问题仍未解决。

## 最新：2026-11-28 第 1 + 第 5 关节配合摇动，只读可行性比较

- 用户提出加入机械臂基座水平旋转，扩大摆幅并加快节奏。本轮将“基座关节”解释为左臂第 1 关节（不是底盘），只读采集活动 URDF、关节状态、控制模式及厂家关节限值，未规划/发送双关节控制轨迹，未使能/切模式/运动，未修改生产源码或限制参数。
- 新采集时模式 1/ready=true，左臂已改变姿态，关节约 `[-0.70926,2.15502,-0.54935,-1.50740,0.72499,-0.05245]` rad。第 1 轴相对基座竖直偏差 0°，第 5 轴偏差 5.6305°，超过现有甩腕入口 5° 门限；当前姿态不能直接沿用旧水平甩腕运行条件。
- 用活动 URDF 和既有假设 TCP 参数做 FK 比较，保留原正弦相位起停；按 Bernstein 界计算关节速度/加速度、留 10% 余量，密集采样计算夹爪中心轨迹。仅为研究假设设第 1 轴速度预算 1.2 rad/s、加速度预算 4.0 rad/s²（厂家上限 4.188），第 5 轴 1.2/6.5（厂家上限 6.77）；这些多关节预算没有接入执行，原整臂参数未改。
- 在当前姿态模型中：仅 J5 ±7° 为约 1.1067 Hz、水平两端总行程 61.68 mm；J1 ±3° + J5 ±5° 同向为 1.3 Hz、97.69 mm；J1 ±4° + J5 ±7° 同向为 1.1067 Hz、132.83 mm；J1 ±2° + J5 ±3° 同向为 1.5 Hz、62.36 mm。以上频率只检查关节导数约束，不代表真实跟踪或获准执行速度；尤其 ±3°/±5° 组合的 TCP 采样峰值约 0.400 m/s，尚未做该速度预算验收，不能绕过原整臂 TCP 限速直接执行。
- 反向等角度配合（J1 ±3°、J5 ∓3°）在本姿态下末端朝向最大变化约 0.295°，水平总行程 32.97 mm；有利于保持朝向，但不是同向扩大行程的效果。±4°/∓4° 为约 1.1485 Hz、43.94 mm、朝向变化约 0.393°。两轴并非严格平行，不能宣称完全抵消姿态变化。
- 比较文件保存在本地及 xr `.build/two-joint-analysis/`：`snapshot.json`、`robot.urdf`、`analyze.py`、`comparison.json`。6 个候选均通过该分析的整段关节位置/导数界检查；没有新增生产代码或运行整库测试。夹爪 TCP 采用未独立测量的既有偏置，未得到骰盅中心/杯口的真实轨迹。
- 结论：双关节配合有潜力在较小单轴摆角下兼顾更大末端行程与更高频率，同向组合适合先研究放大摆动；不能仅将两条单轴命令同时启动。尚需双轴同一时间轴、完整路径/碰撞检查、真实桌面几何、末端速度/加速度与负载/力矩/跟踪验证。新姿态第 5 轴倾斜也需先处理。尚未进行双关节实机测试或带盅摇骰子验证。

## 最新：2026-11-28 键盘会话内左腕试摇

- 用户要求调位、夹住骰盅后直接在键盘程序内摇。新增 `bright2/keyboard_shake.py`，`k` 从当前反馈预览、`y` 执行；需本会话完成 `c`，之后若 `o` 张开需重新 `c`。不会自动抓取；闭合被物体阻挡但命令完成也可进入预览，仍需现场确认夹稳。正常完成保留 mode 29、当前夹爪闭合命令及键盘会话，不调用独立甩腕脚本，不 idle、不回零、不自动松爪；下一次重新规划。取消预览留在原会话。
- 会话入口采用较低的未实测负载试验参数：默认 J5 ±7°、请求 0.5 Hz、3 周期；允许 1～7°、0.2～0.5 Hz、2～3 周期。速度/加速度预算 0.5 rad/s、1.0 rad/s²，再与当前厂家/URDF 限制取较小值；保留全插值曲线界、10% 余量、水平转轴 ≤5°、MoveIt 单关节扫掠检查。原独立空手甩腕默认值不变。启动脚本只读复制厂家关节限制并保存，未修改厂家配置或服务。
- 执行前核对起点、左夹爪 fresh/active；执行中保存关节/夹爪反馈，检查非 J5 臂关节漂移 ≤0.015 rad、左夹爪相对变化 ≤0.05 rad；结束验证观测周期数及腕角误差 ≤2°。只监测位置，不能证明抓稳或无滑脱。异常/空格/q/Esc/Ctrl+C 仍取消、切空闲、清理本工具激活的夹爪控制器，不承诺中断或退出后的夹持力，不自动重试。
- 已同步代码、测试、入口和说明到 xr `/home/xr/workspace/BRIGHT2`，无需安装/重启服务，重新启动键盘脚本生效。原相关文件备份在 xr `.build/before-keyboard-shake/`；文档按段更新，保留其他工作。
- 本地 `BRIGHT2_VENDOR_ROOT=/tmp/bright2-vendor .venv/bin/python -m unittest discover -s tests -v` 和 xr `BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" .venv/bin/python -m unittest discover -s tests -v` 各 **149 项通过，无跳过**。新增 8 项测试覆盖试验预算/厂家低限、仅 J5 轨迹、闭合前置条件、取消与重复预览、摇完再张开、位置漂移/周期不足/中断，以及不会在正常摇完时 idle 或改夹爪命令；补充原夹爪测试的闭合意图状态断言。shell 语法与 diff 检查通过。
- xr 当前镜像仍为 `v00.13.16_bright`。真实只读命令 `bash tools/dev/keyboard_left_arm.sh --preview-shake` 记录 `run-WGvN6a`：当前第 5 轴倾斜约 **5.63°**，超过原 5° 门限，按预期拒绝；`status=failed`、`executed=false`、无事件、夹爪无需停用。只确认真实姿态门禁生效，**不能记为完整轨迹规划或实机摇动通过**。需用户调姿后按 `p` 检查，再 `k` / `y`；未自动移动或放宽门限。
- 本轮未发机械臂轨迹/夹爪命令、未调用云端 API。带盅负载、实际开合/夹持、摇动效果、现场停止响应仍未实测；无骰盅附加碰撞体和杯口贴桌力控。原键盘小步跟踪偏差仍未解决。见 `docs/KEYBOARD_ARM.md`。

## 最新：2026-11-28 键盘左夹爪张开/闭合

- 用户要求补上张开、闭合。新增 `bright2/left_gripper.py` 和对应测试，键盘工具加入 `o` 张开、`c` 闭合、`p` 显示左夹爪反馈；位置运动和绝对目标不隐式开合夹爪。开合期间双臂/身体保持，右夹爪反馈可用时也纳入漂移检查；按键不排队，完成后返回同一键盘界面。已同步 xr，无需 install 或重启服务，重新启动键盘脚本生效。
- 只读核对当前 `v00.13.16_bright`：原生 `/left_gripper_controller/commands` 为单元素 `Float64MultiArray`；`/left_gripper/joint_states` 为关节 `left_arm_gripper` 的位置/速度/effort。控制器 `normalize_command=false`、限位 0～1.53、启用时自动归位 false，close_check 的命令阈值为 0.001，保持力矩为负方向。采用原始角度闭合 0 / G 夹爪张开 1.526，不套用 API 的归一化开合方向。启动及每次开合前核对参数/反馈/控制器，异常拒绝。
- 第一次开合键复用现有 STOP/CLOSE、使能、mode 29 流程；按需只激活 `left_gripper_controller`，右夹爪控制器不写。命令从反馈位置以 0.8 rad/s 渐变、约 40 ms 更新一次，不追赶调度延迟；此为命令变化率，不是实机速度保证。目标 ±0.05 rad 内稳定 0.2 秒确认位置到位，渐变后等待最多 3 秒；未改厂家力矩/刚度/阻尼参数。
- 闭合遇物体无法到 0 时记录 `close_not_fully_reached`，保留明确请求的闭合目标、使用原厂限矩，提示未确认夹稳并允许用户按 `o` 张开，不自动加力/反复补发。到零也不记为抓稳，所有开合记录 `grasp_confirmed=false`。张开超时/反馈失联/漂移则退出。中断未完成开合时先尝试发送新鲜实测位置保持，再切空闲；不猜失联位置，不自动张开。若本工具额外激活夹爪控制器，退出后核对并停用（包括启用回复丢失的情况）；不承诺退出后持续夹持力。
- xr 新入口只读检查 `run-RKZxX2` 通过：`preview_ready`、`executed=false`，左夹爪反馈约 0.000191 rad，控制器 inactive，`gripper_cleanup.deactivation_needed=false`。本轮未实际开合、未抓物体、未执行机械臂轨迹，也未调用云端 API。
- 本地 `BRIGHT2_VENDOR_ROOT=/tmp/bright2-vendor .venv/bin/python -m unittest discover -s tests -v` 与 xr `BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" .venv/bin/python -m unittest discover -s tests -v` 各 141 项通过，无跳过。新增 11 项覆盖原始接口/限位拒绝、闭合负噪声和反馈失联、命令范围与渐变、张开阻挡/闭合未到位区分、停止保持、只激活/停用左控制器、启用回复丢失清理，以及键盘开合不发臂轨迹/中断不执行下一键。旧源码/键盘测试/文档备份在 xr `.build/before-keyboard-gripper/`；diff/shell 语法检查通过。
- 未验证：实际开合方向与到位、启停响应、接触物体后的夹持力、退出后的负载保持、带盅摇动。原有小步跟踪偏差仍未解决。夹住物体后应先放稳再退出；不要把新增开合或闭合位置到位当成带盅甩腕通过。

## 最新：2026-11-28 左臂输入绝对坐标目标，零偏移到 TCP 点

- 用户提出将 `request_object_pose.sh` 输出的 `left_neutral` XYZ 输入键盘控制工具，并明确选择“直接到输入的坐标点（不自动抓取）”。新增 `--target-left-neutral X Y Z`（米）：默认只读规划；`--execute` 下先按 `g` 从当前反馈规划，显示目标/距离/耗时/到位标准，再按新输入的 `y` 才执行，其他普通键取消。执行后返回键盘微调界面，退出保持位置，不自动 home 或抓取。
- 显式将输入解释为 left_neutral 系的左夹爪 TCP 中心，使用 `base_to_arm @ kin.zero` 进行参考系转换，逆解使用完整 link6→TCP 偏置，不混用相机/右臂/法兰点。目标不加偏移、不使用骰盅朝向控制夹爪，不读取/重放旧 PoseBridge 轨迹。数值是人工固定目标，不自动追踪目标移动。
- 大范围到点复用已有 `inverse_tcp` 位置优先求解、MoveIt 左臂规划和五次重定时；沿用项目绝对到点的 10 mm / 相对起始朝向 10° 验收，并在预览打印。原 5 mm 点动的 ≤2 mm / 1° 检查不变。两者限速均为 TCP 0.02 m/s、关节 0.10 rad/s；绝对目标允许最多 120 秒轨迹，不套用单步 5 秒和 0.105 rad 范围。右臂轨迹、头部/升降保持，无夹爪命令。规划是关节路径，不承诺 TCP 直线或场景外桌面/骰盅无碰撞。
- 用户提供的点 `[0.486096,-0.150752,-0.088895]` 已在 xr 真实只读规划通过，记录 `run-KbWAu8`：`preview_ready`、`executed=false`，距当前 TCP 约 310.5 mm，轨迹预计 40.4 秒；生成轨迹右臂最大变化为 0。逆解计算误差接近数值精度，不代表外部定位/实机精度。
- 实际 SSH TTY 验证 `g` 规划→`n` 取消→`q` 退出，记录 `run-qWToiX`，未按执行键、未使能/切模式/运动。验证了用户看到完整预览后可以取消，未自动执行或重复旧命令。
- 本地 `BRIGHT2_VENDOR_ROOT=/tmp/bright2-vendor .venv/bin/python -m unittest discover -s tests -v`、xr `BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" .venv/bin/python -m unittest discover -s tests -v` 各 130 项通过、无跳过；新增覆盖 neutral/TCP 转换、零偏移、非法输入、绝对到点验收标准、只读/取消/无确认不使能、确认后执行并继续微调、未设置目标的行为。`git diff --check` 和 shell 语法通过，代码/说明已同步，无需 install/重启。
- 未验证：绝对坐标实机运动、物理定位精度和负载/接触。上一条键盘点动跟踪偏差尚未修复，新增模式不应被描述为该问题已解决；失败诊断和停止机制保留。现场物体/身体移动后需重新获取坐标，不能继续使用示例旧点作为实时观测。

## 最新：2026-11-28 键盘首次实机到位失败，补充停止前诊断

- 用户运行 `run-18ORg7`，按 `w` 请求前移 5 mm，约 1.326 秒轨迹执行后在独立到位检查失败，已确认空闲。实机尝试来自用户，本轮未主动执行任何运动。旧日志事件停留在 `executing`，没有保存到位等待期间的实际误差。
- 用该次 URDF、TCP 标定及退出后的关节反馈离线重建：实际相对启动 XYZ 变化约 `[+4.221,-0.904,-5.453]` mm，距目标 5.582 mm，朝向误差 1.080°；第 4 关节目标差 1.306°（0.02280 rad）。这是编码器 FK 推算，不是外部量测；退出反馈在切空闲后取得，不能将这些数值直接当作等待期间误差。
- 复用 `Robot.execute` 的关节到位检查允许 0.03 rad（约 1.72°），键盘 `wait_arrival` 另要求 TCP ≤2 mm（5 mm 步长时）、朝向 ≤1°，连续满足 0.2 秒，最多等待 3 秒；两级验收解释了执行结束后仍会停止。只读核对当前控制器 `open_loop_control=true`，命令接口 position，镜像仍为 `v00.13.16_bright`；未改变控制器或 safety_controller 参数。关节残差的硬件原因尚未确认，不能断言为 deadband 或单纯延迟。
- 新增 `arrival_sample` 和 `ArrivalNotReached`：保存切空闲前约 20 Hz 的有时间戳到位样本、最后一次样本、XYZ 残差、朝向误差、逐关节残差和门限；失败事件记为 `arrival_failed`，终端打印实际值/允许值/最大偏差关节，然后照常停止清理、不自动补步。未放宽原验收标准、未改速度/步长/轨迹或其他任务执行器。源码已同步 xr，旧版备份在 `.build/before-keyboard-arrival-diagnostics/`，无需 install/重启。
- 本地及 xr 各 126 项完整测试通过、无跳过，新增覆盖失败样本与数值提示、朝向/单关节区分、稳定到位采样，以及失败证据写入后只清理一次且不执行下一按键。验证命令仍为本地 `BRIGHT2_VENDOR_ROOT=/tmp/bright2-vendor .venv/bin/python -m unittest discover -s tests -v`、xr `BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" .venv/bin/python -m unittest discover -s tests -v`。没有新实机运动验证，实际点动偏差尚未解决。

## 最新：左臂键盘点动工具，已同步 xr 并完成只读验证

- 用户要求键盘控制左臂，先摆到合适位置再接续摇骰子。新增 `bright2/keyboard_arm.py`、`tools/dev/keyboard_left_arm.sh`、`tests/test_keyboard_arm.py`、`docs/KEYBOARD_ARM.md`，README 增加入口。已核对 xr 主容器仍为 `v00.13.16_bright`，复用模块指纹一致；保留其他未提交开发及私有配置。
- 默认只读检查，`--preview-key r` 等只读规划；`--execute` 要求 TTY，第一个运动键才使能。`w/s` 前后、`a/d` 左右、`r/f` 上下，默认 5 mm；`1`～`6` 选左臂关节，`[`/`]` 减/加 1°。平移使用 base_link 和完整 TCP，局部逆解每轴变化 ≤0.10 rad、目标朝向变化 ≤0.5°；无解拒绝。步长可选 1～10 mm、0.2～2°。
- 复用 MoveIt 规划、五次插值重定时和双臂 Action；右臂轨迹保持、头部/升降保持、不发夹爪命令。TCP 参考限速 0.02 m/s、关节 0.10 rad/s、加速度沿用 0.50 rad/s²，单步 ≤5 秒。检查曲线关节界、数值采样的路径/朝向、非活动关节漂移、反馈新鲜度、模式、起点变化和小步到位，失败不自动补步。
- 每步完成后松键再按，规划/执行期间丢弃运动键，输入静默 0.3 秒后才接收新键，不排队。空格/`q`/Esc/Ctrl+C 停止退出，SIGTERM/SIGHUP/检测到 EOF 同样清理；复用 Action 取消和确认空闲。退出不回零以保留摆位，不改变推理会话的 `home_on_stop=true`。`p` 显示反馈位置与第 5 轴水平甩腕方向检查；退出后另行运行现有甩腕入口，不自动摇动。
- xr 真实只读预览成功：`run-Ax3MTX` 第 5 关节 +1°（约 0.884 s）、`run-MyDlSF` 向上 5 mm（约 0.939 s）、`run-A8hTbS` 向左 5 mm（约 1.612 s）；均 `executed=false`，生成轨迹右臂最大变化为 0。`run-WyikYD` 向后 5 mm 被拒绝：局部解位置误差约 0.02 mm、朝向变化 1.27° 超过 0.5°，未运动；部分方向需先单关节微调。
- 实际 SSH TTY 交互仅按 `p`、`q`：`run-5MxUgM` 状态 `stopped`、`executed=false`、`events=[]`，未使能、切模式或运动。记录在 xr `.build/keyboard-arm/run-*/`。本轮没有实际点动、甩腕或 API 请求，也没有 install/重启。
- 本地 `BRIGHT2_VENDOR_ROOT=/tmp/bright2-vendor .venv/bin/python -m unittest discover -s tests -v`、xr `BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" .venv/bin/python -m unittest discover -s tests -v` 各 123 项通过，无跳过。新增 13 项覆盖坐标/TCP、局部无解/限位、路径/时长拒绝、漂移/起点变化、输入丢弃/EOF、运动中停止取消、未运动不误报到位、只读/TTY 边界、使能/执行失败清理和保留位置退出。shell 语法与 `git diff --check` 通过。
- 未验证：键盘实机点动的方向、精度和停止响应；带盅负载/抓稳、杯口接触桌面及骰子翻滚仍未验证。现有高速甩腕仍仅为空手悬空验证。本工具不是贴桌力控，规划场景未必含桌面/骰盅；SSH/ROS 异常下软件停止不保证即时，需现场急停兜底。

## 最新：保持至少 ±7°，开放预算参数并只读核算现有约束

- 用户询问能否更快及修改运动参数，并明确选择“保持至少 ±7°，先看现有约束下能提多快”。本轮只计算、测试、同步代码及真机只读预览，没有使能、切模式、运动或修改厂商配置；未继续缩小摆幅。
- `bright2/wrist_shake.py` 新增 `--max-velocity-rad-s`、`--max-acceleration-rad-s2`，默认仍为 1.2 rad/s、6.5 rad/s²，原 ±7° / 请求 1.2 Hz / 3 周期默认不变。显式参数必须正且有限，超过厂家/URDF 对应上限拒绝；未显式指定时仍采用原默认与厂家限制较小值。修复厂家 NaN 限值可能被 min 隐藏的问题。报告增加请求预算、厂家上限、生效预算、各项重定时倍率及当前瓶颈。
- 机器人预览命令：`bash tools/dev/test_wrist_shake.sh --amplitude-deg 7 --frequency-hz 1.5 --max-velocity-rad-s 6.77 --max-acceleration-rad-s2 6.77`。结果 `run-Vs98cs` 为 `preview_ready` / `executed=false`，厂家配置均 6.77，当前瓶颈 acceleration；重定时倍率 1.32818，实际计划巡航 1.12936 Hz，3 周期含起停 3.74182 s。角速度界 0.86726 rad/s、加速度界 6.15455 rad/s²，保留 10% 余量。相对现默认约 1.10669 Hz，仅增加约 2.05%；本档未做实机运动验证。
- 以上为当前正弦/相位起停波形的受限结果，不是硬件物理最大能力或全波形最优解。±7° 正弦的 `a_peak=A*(2*pi*f)^2`：1.5 Hz 需约 10.8522 rad/s²、2 Hz 需 19.2928 rad/s²，未计起停和余量，均超过当前厂家 6.77。未因用户询问参数就提高厂家文件上限或绕过检查。
- 新增测试覆盖显式预算、厂家/URDF 更低上限、超限/NaN/非正参数拒绝、速度上限增大仍受加速度约束，以及无效厂家配置不被本地限值隐藏。本地 `BRIGHT2_VENDOR_ROOT=/tmp/bright2-vendor .venv/bin/python -m unittest discover -s tests -q`、xr `BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" .venv/bin/python -m unittest discover -s tests -q` 各 110 项通过、无跳过；`git diff --check` 通过。源码、测试、文档已同步；旧源码/测试备份在 xr `.build/before-wrist-tuning/`。无需 install/重启或 API。
- 未解决：保持幅度并显著加快仍需进一步评估波形及厂家允许的加速度/负载/跟踪能力。带盅、接触桌面和摇骰子效果仍未验证。

## 最新：PoseBridge 骰盅单次定位接入，只读坐标和目标预览通过

- 按用户选定范围新增 `bright2/posebridge.py`、`posebridge_settings.py`、`object_pose.py`、`object_pose_preview.py`、`tools/dev/request_object_pose.sh`、`tests/test_posebridge.py` 及 `docs/POSEBRIDGE.md`。主机复用 `/home/xr/code/PoseBridge_OneTime/scripts/request_pose.py`，每次新图/新请求；容器临时 worker 使用现有 ROS、标定、IK 和平滑轨迹代码。没有执行选项，不使能、不切模式、不发 Action、不回零、不操作夹爪，不修改厂商源码或安装/重启 overlay。
- 默认 `bash tools/dev/request_object_pose.sh` 输出骰盅模型原点在 `head_camera`、`left_neutral`、`right_neutral` 中的 XYZ/完整矩阵/RPY，TCP 目标状态 `not_configured`。显式 `--arm left|right --target-offset-object X Y Z` 才预览一个物体坐标偏移对应的单臂 TCP 位置目标；物体朝向仅旋转偏移，工具仍位置优先、相对起始朝向最多 10°。没有把骰盅原点默认当作抓取点。
- 复用现有运动/规划互斥锁；要求 mode=1/ready=true、身体在 lift=0.40/head pitch=0.24/yaw=0。等待及规划时持续处理 ROS 反馈，双臂相对开始变化超过 0.015 rad、身体偏离、反馈/模式失联均拒绝。匹配本次采集时间的 CameraInfo 与关节/neutral 反馈（最多 80 ms），核对内参、光学系、尺寸及厂商源参数指纹。严格检查结果状态、刚体矩阵、有限值、请求时间戳；默认 15 秒时效门限，规划完成后复核，失败目标失效，不复用旧响应。
- 根目录 `config.local.json` 支持可选 `posebridge` 段；省略时采用模板默认值。本次未输出或修改私有配置内容，保留已有密钥和参数。新感知入口只校验自己的配置，不要求 Wall-X Key 或其他 Wall-X 参数正确；手动入口发送配置前过滤主机专属段，v4 overlay 无需重装。
- 本地 `BRIGHT2_VENDOR_ROOT=/tmp/bright2-vendor .venv/bin/python -m unittest discover -s tests -q` 和 xr `BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" .venv/bin/python -m unittest discover -s tests -q` 均 **108 项通过，无跳过**。新增测试覆盖矩阵方向/完整位姿往返、物体偏移旋转、未知/失败/过期响应、无目标不复用、时间戳/内参匹配、状态漂移、只读方法拒绝运动、默认不规划及结束过期失效、HTTP 503/超时/非法 JSON、错误正文不透传、私有配置隔离及旧手动参数兼容。配置检查、shell 语法和 diff 检查通过。
- xr 真实感知 `run-zvjp_quz`：状态 `observed`，请求 `029044aee1104beabea1dab6da6136e3`；采集到结果约 1.461 秒，调用到结果约 2.362 秒；预览结束观测年龄 1.681 秒，最大采集/反馈时间差 1.858 ms。头部 XYZ 为 [-0.017784,-0.093886,0.667732] m；双臂转换已输出；TCP 目标未配置。
- xr 显式零偏移几何诊断 `bash tools/dev/request_object_pose.sh --arm left --target-offset-object 0 0 0`，`run-e1u_iwmh`：状态 `preview_ready`，请求 `4cf925b2c24c416680ee7a870172bc0c`；采集到结果约 1.343 秒，调用到结果约 2.163 秒；预览结束观测年龄 2.018 秒，最大时间差 1.794 ms。左臂逆解及单段轨迹规划通过，预计 8.21 秒。该零偏移只用于诊断，未写入持久配置，也不表示抓取点已定义。两个运行均 `executed=false`；所记录全部关节起末最大变化约 0.0003815，未发送运动命令。
- 真实调用的是 PoseBridge，两次请求结果为不同观测；未确认场景在两次请求间静止，不能据此声称位置重复性或模型尺度/朝向精度已验证。未调用 Wall-X、未验证物理到位、右臂真实规划、抓盅、带盅甩腕或读点。模型原点/轴向/尺度/对称性、抓取偏移、现实障碍和物理精度仍需后续确认；15 秒时效是只读预览初始门限，不授权实机执行。
- 另外发现 xr 已有根配置不能通过 Wall-X 的 embodiment 检查；使用同步前备份的原版 `session_settings.py` 同样复现，属于已有配置问题。本次未更改该字段；视觉入口已独立读取自己的配置并实测通过，不把这个既有失败当作手动模式回归通过。
- 源码/说明已同步 xr，无需 install；被修改旧文件备份在 xr `.build/before-posebridge/`。本次记录位于 `.build/posebridge/run-*/`，包含原始成功响应、只读预览、客户端源码哈希及非秘密子配置；保留原有未提交实验改动，未创建 Git 提交。

## 最新：第 5 关节水平甩腕提速，默认 ±7° / 请求 1.2 Hz

- 用户已确认第 5 轴方向正确，连续要求再快一些。本轮保留空手悬空、仅第 5 轴运动，其他关节/身体保持。先将独立腕部加速度预算 5.0→6.5 rad/s²；每次仍读取厂家第 5 轴上限 6.77 并取较小值，保留 10% 重定时余量。未改变原整臂限速、控制器配置、厂家文件或追踪/停止检查。
- 第一档 ±10° / 请求 1 Hz：只读预览 `run-KOXbMU`、实机 `run-lkf47p` 成功。规划巡航 0.92607 Hz、含起停 4.51935 s；反馈过零间隔估算 0.92600 Hz，相比上一轮 `run-xp2jFK` 的 0.81209 Hz 约快 14%。1143 样本确认 3 周期，反馈 −9.8138°～+9.8793°，终点 −0.6338°，其他关节最大漂移 0.0003834 rad；结束确认空闲。
- 用户仍要求更快，已说明加速度接近配置上限、需缩小摆幅来加快节奏。最终 CLI 默认改为 ±7°、请求 1.2 Hz、3 周期；加速度预算保持 6.5，不再提高。新的角速度峰值不比 ±10° 档更高，这次提高的是往复频率。
- 最终只读预览 `run-MPLUg3`、实机 `run-Vv5TGf` 通过。规划巡航 1.10669 Hz、含起停 3.81439 s；反馈连续两次巡航上升过零间隔估算 1.10624 Hz，比上一档约快 19.5%。967 个反馈样本确认 3 周期，反馈 −6.8412°～+6.9068°，终点 −0.6776°，其他关节最大漂移 0.0003834 rad（约 0.022°）。状态 `wrist_shake_complete`，结束已确认空闲；没有自动 home。上述频率估计来自编码器反馈，不是外部运动测量。
- 两档报告均保存在 `.build/wrist-shake/run-*/wrist_shake.json`，另存 `speed-comparison.json`。第一档前的源备份在 `.build/before-wrist-speedup/`。源码、测试及 `docs/WRIST_SHAKE.md` 已同步；原命令 `bash tools/dev/test_wrist_shake.sh --execute` 使用新默认值；`--amplitude-deg 10 --frequency-hz 1` 可重现较大幅度档位。无需 install/重启或 API。
- 新增测试验证提高本地预算后仍服从更低厂家上限，以及减幅后频率提高、连续曲线加速度限值和其他关节保持。首档本地/xr 各 95 项通过；最终完整测试命令本地 `BRIGHT2_VENDOR_ROOT=/tmp/bright2-vendor .venv/bin/python -m unittest discover -s tests -q` 当时 106 项通过，xr `BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" .venv/bin/python -m unittest discover -s tests -q` 当时 107 项通过，均无跳过；仓库其他开发同时新增测试，以各次实际输出为准。`git diff --check` 通过。
- 未验证：用户对最新节奏的主观评价、夹持骰盅后的负载/抓持力/杯口轨迹、桌面接触和骰子翻滚。仅凭空手快摆不能宣称已能摇骰子。

## 最新：用户指定水平甩腕，默认改为第 5 关节并完成空手实测

- 用户否定第 6 关节滚转，明确要求倒数第二个关节快速运动，实现水平甩腕。`bright2/wrist_shake.py` 的轨迹、扫掠规划、厂商/URDF 限值索引及反馈统计统一改为第 5 关节；保持第 1～4、6 关节、另一臂和头部/升降。未提高此前的幅度/频率或限值，旧第 6 关节实测不能当作用户目标已满足。
- 新增基于当前活动 URDF、身体姿态和前级臂关节角的转轴方向核验：第 5 关节转轴相对 base_link 竖直方向超过 5° 时拒绝，不自动搬动手臂。报告保存方向向量和偏差。此检查针对基座水平，不代表已标定真实桌面法线。
- 机器人只读预览 `run-TyFwMJ` 通过。延续用户已确认的空手悬空测试，实机 `run-xp2jFK` 完成：只动 `left_arm_joint5`，指令 ±10°、3 周期；受限后巡航 0.8122 Hz、含起停 5.1248 s。当前轴偏离基座竖直 0.0751°。1294 个反馈样本确认 3 周期，实际编码器偏移 −9.6826°～+9.7919°，最终误差 −0.7650°，其他 11 个臂关节最大漂移 0.0003834 rad（约 0.022°）。状态 `wrist_shake_complete`，确认空闲，未自动回 home。
- 测试同步切换至第 5 关节，覆盖只动第 5 轴且第 6 轴保持、正确选取其限位/速度/加速度、反馈统计和绕行拒绝；新增当前旋转轴倾斜超限拒绝测试。本地 `BRIGHT2_VENDOR_ROOT=/tmp/bright2-vendor .venv/bin/python -m unittest discover -s tests -q`、xr `BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" .venv/bin/python -m unittest discover -s tests -q` 各 94 项通过，无跳过；shell 语法和 `git diff --check` 通过。
- `tools/dev/test_wrist_shake.sh` 入口不变，默认预览，`--execute` 实际运动；源码和 `docs/WRIST_SHAKE.md` 已同步，无需 install/重启，未调用 API。原第 6 轴版本备份在 xr `.build/before-wrist-joint5/`。
- 当前仅空手水平摆腕及控制反馈通过，用户对本次动作视觉效果尚未反馈；带骰盅、接触桌面、骰子翻滚和揭盅读点仍未验证。

## 最新：按用户纠正改为单独第 6 关节甩腕，空手实测通过

- 用户的最终场景是 1 颗 16 mm 骰子、口径 70 mm 骰盅朝下罩住后摇动。用户先要求空手悬空验证，随后明确纠正：要只动末端、甩手腕，不是整臂平移；不得将先前平移结果视为满足用户要求。
- 新增 `bright2/wrist_shake.py`、`tools/dev/test_wrist_shake.sh`、`tests/test_wrist_shake.py`、`docs/WRIST_SHAKE.md`。仅驱动第 6 关节，前 5 个关节、另一臂和头/升降保持启动位置。URDF 第 6 轴为局部 X（沿前臂滚转），第 5 轴为局部 Z，后者未驱动。默认只读预览；`--execute` 才实机执行，退出切空闲，不自动 home。
- 正弦角度配合平滑相位起停；换向保持非零加速度，无额外停留。厂家规划器检查完整单关节角度范围，若需要其他关节移动就拒绝。控制器五次插值的 Bernstein 界检查腕角/速度/加速度并统一放慢，留 10% 余量；实际频率明确打印，不把请求频率当实测。
- 只读核对 `/xr_moveit_server_node` 的 `moveit_config_package=ex001_moveit_config`，配置在 `ex001-moveit_servo-1:/opt/xr/bot/ex001_moveit_config/share/ex001_moveit_config/config/joint_limits.yaml`；厂家第 6 关节速度/加速度上限均 6.77（rad/s、rad/s²）。新入口每次读取并保存配置指纹，额外将本空手测试限制为 1.2 rad/s、5.0 rad/s²，仍与厂家/URDF 取较小值。原整臂平移的速度/加速度配置未修改，未改控制器配置或厂商源码。
- 执行复用模式/反馈新鲜度、Action 和取消机制；新增其他 11 个臂关节漂移超过 0.015 rad 即中止。反馈需观测正负幅度及返回才能计周期，最后腕角误差须不超过 2°。同现有入口共用互斥锁。
- 真实只读预览 `run-CAeYGX` 通过。用户确认空手悬空并纠正动作后实机运行 `run-qYFmtV`：左腕 ±10°、请求 1 Hz、3 周期；受限后巡航频率 0.8122 Hz，轨迹含起停 5.1248 s，速度界 0.8907 rad/s、加速度界 4.5455 rad/s²。1293 个反馈样本确认 3 周期，偏移约 −9.5296°～+9.5296°，最终误差 −0.8306°，其他臂关节记录中的最大变化为 0；Action 成功、空闲反馈确认，状态 `wrist_shake_complete`。这些是编码器反馈，不是外部量测；用户对视觉效果尚未反馈。
- 本地 `BRIGHT2_VENDOR_ROOT=/tmp/bright2-vendor .venv/bin/python -m unittest discover -s tests -q`、xr `BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" .venv/bin/python -m unittest discover -s tests -q` 均 93 项通过，无跳过；shell 语法和 `git diff --check` 通过。新增测试覆盖时间反转、波形导数/起停、整段限值、其他关节保持、规划绕行拒绝、反馈周期、运行中非活动关节漂移和默认预览不使能/失败清理。源码已同步，无需 install/服务重启。本次没有调用真实 API。
- 保留本轮早先误解下的平移入口 `bright2/reciprocate.py`、`tools/dev/test_reciprocate.sh`、测试及 `docs/RECIPROCATE.md`，不作为后续摇骰子方案。平移 `run-tflROk` 10 mm/4 s/3 次执行完成，反馈范围 −3.23～13.21 mm，用户反馈幅度小、速度慢。首次停止测试的外部监视器将 flock 父进程也计为目标，因此未发信号，`run-0zFima` 正常结束；限定 Python 进程后，`run-XxFLDQ` 在执行约 3 s 发送 SIGINT，日志 `interrupted`、`cleanup_idle_confirmed=true`。独立 3 s 只读复查 mode=1/ready=true，末 1 s 的 250 个关节反馈最大范围 0.0003815 rad，记录 `stop-readback.json`。这是平移入口的中断验证；甩腕入口尚未单独实测中断，复用相同取消/空闲路径。
- 未验证：夹持骰盅的惯量/抓稳、杯口轨迹、桌面接触、骰子是否翻滚、自动揭盅或读点。不能把空手甩腕通过等同于带盅摇骰子通过；先观察实际滚转方向是否符合用户预期，再决定后续幅度/频率和夹持测试。

## 最新：用户确认可用，保存当前版本

- 用户现场运行后反馈“可以用了”，要求提交当前版本。记录为用户确认当前功能可用；本次未额外执行机器人运动，未将该反馈扩大为独立量测的定位精度或逐项日志验收。
- 保存本轮相机坐标转换/采集求解、候选标定参数、ArUco 双臂顺序到位、平滑轨迹和项目 home，以及对应测试与文档。当前配置为 TCP 参考速度 10 cm/s、到位位置门限 10 mm、位置优先且到位朝向变化最多 10°。
- 本地与机器人端上一轮完整 80 项测试通过，真实只读四段规划通过；本次提交不包含密钥、`.build` 运行记录或其他独立实验改动。

## 最新：改为 TCP 位置优先，允许到位朝向小幅调整

- 用户执行 `run-r6eS7D` 在逆解阶段停止，`executed=false`，未发生运动。旧日志没有保存求解前目标和失败臂，无法精确还原当次观测。新增观测日志后只读复现 `run-V06wNr`：左臂最优候选位置误差约 0.256 mm、朝向误差 0.701°，第 4 关节达到客户端下限 -1.57 rad，不满足原 1 mm / 0.5° 的逆解接受条件。同一观测离线检查右臂也不满足，属于目标姿态约束问题，与轨迹速度修改无关。
- 用户明确选择“位置优先，允许夹爪小幅调整朝向”。新增 `inverse_tcp`：直接约束夹爪中心的 XYZ（使用完整 TCP 偏置），提高位置权重，同时尽量保持各臂起始朝向；解算位置误差必须小于 1 mm，到位朝向变化最多 10°。仍遵守原关节限位；不会因转动工具而把法兰位置误当作 TCP 位置。该朝向上限针对目标姿态，未增加全路径姿态约束。
- 执行阶段维持 TCP 反馈误差不超过 10 mm，并新增到位朝向变化不超过 10° 的反馈检查。平滑五次样条、10 cm/s TCP 参考限速、home 定义及四阶段顺序不变。
- `observation.json` 在求解前保存目标、采样点、关节和 neutral 反馈，逐臂持久化求解结果；失败保存最佳候选误差和接近限位的关节。两臂均检查再报告，无合格解不发运动命令。
- 本地及 xr 完整 80 项测试通过，包含偏置工具转动时约束真实 TCP 中心、允许小幅转动、超出朝向上限拒绝、坐标变换和非法朝向上限检查。`git diff --check` 通过。
- 实际只读完整预览 `run-81GZxr` 成功：目标 head XYZ 约 [0.039653,-0.042261,0.684358] m；左臂计算 TCP 误差约 0.001 mm、朝向调整 0.50°，右臂约 0.011 mm / 3.85°；四段预计 10.4 / 10.3 / 9.2 / 9.2 秒。这些为模型计算，不是物理定位精度或实机运动耗时。
- 已同步代码和文档；本轮没有使能、切模式或实际运动。用户可重跑 `bash tools/dev/test_aruco_reach.sh --execute`；完整实机运动仍待验证。

## 最新：平滑通过中间轨迹点，保留速度和加速度

- 用户要求平滑运动到目标。新增 `bright2/smooth_trajectory.py`：保留规划器中间点的速度和加速度，起终点归零，以五次样条连接；按整个曲线统一缩放时间、速度、加速度，取消逐点速度清零和旧的 2 倍重定时。`ArmKinematics` 新增 TCP 平移雅可比及 URDF 速度限值读取。独立 home 的双臂回程共用新实现，头部/升降接口未改变。
- 默认规划器速度/加速度倍率为 20%/10%，TCP 参考限速保持 0.10 m/s，关节速度 0.50 rad/s、加速度 0.50 rad/s²。以 Bernstein 系数凸包界检查整段关节位置、速度和加速度；额外拒绝会超出相邻点关节范围的插值。TCP 每段至少 10 个采样区间且关节变化界每区间不超过 0.01 rad，用雅可比求速度并留 10% 余量。该 TCP 检查是数值采样估计，不是严格连续时间笛卡尔速度证明，也不是实机测量。
- 只读核实当前控制器 `interpolation_method=splines`、不允许终点非零速度；执行前新增参数核验。ROS 2 文档说明位置/速度/加速度输入对应五次样条。现有状态失联、模式变化、关节容差、TCP 10 mm 到位检查和阶段间 2 秒停留保留。
- 对用户此前 `run-tePFXE` 的同一左臂起点/目标只读重新规划，原保存执行轨迹 45.65 秒，新轨迹预计 9.01 秒；4001 点独立重建采样得到 TCP 峰值 0.09092 m/s、关节速度峰值 0.43448 rad/s、加速度峰值 0.15447 rad/s²。对比资料在本地 `.build/smooth-motion/`；这是轨迹计算，不是实机耗时。
- 本地及 xr 完整 78 项测试通过；新增雅可比有限差分校验、控制器曲线重建/连续性与起终点静止、整段速度/加速度及 TCP 检查、插值过冲拒绝、无效输入和 URDF 限速覆盖。`git diff --check` 通过。
- 实际当前目标的只读完整预览 `run-vMYPne` 成功，四段预计 12.476 / 10.342 / 10.772 / 10.777 秒，均有 49 个非零速度中间点，反馈门限仍 10 mm。日志 `sequence[].motion` 记录耗时、倍率、关节界及 TCP 采样峰值。独立 home 的 `--preview`（`run-1CKqUL`）也通过，当前位置已接近零位，臂轨迹约 0.8 秒。
- 已同步源码和文档，无需 install。旧源码备份在 xr `.build/before-smooth-motion/`。本轮没有使能、切换模式或执行运动；新速度下真实跟踪、到位误差和平滑程度仍待现场验证。执行命令保持 `bash tools/dev/test_aruco_reach.sh --execute`。

## 最新：双臂 TCP 参考速度调整为 10 cm/s

- 按用户要求将 `prepare_trajectory` 的 `max_tcp_speed` 从 0.05 改为 0.10 m/s。ArUco 左右目标、回程以及独立 `home_robot.sh` 的双臂回零共用此参数；下一次启动生效，无需 install。
- 关节参考限速 0.10 rad/s、规划器速度/加速度倍率 3%、重定时余量、TCP 到位门限 10 mm 保持不变；实际速度可能低于 10 cm/s，不能保证耗时减半。头部及升降速度未修改。
- 本地及 xr ArUco 相关测试各 9 项通过，diff 检查通过，代码 SHA256 两端一致。说明同步更新。本次没有执行实机运动，新速度的实际运行耗时待验证。

## 最新：左右臂 TCP 到位门限放宽至 10 mm

- 用户运行 `run-tePFXE`，左目标阶段反馈换算 TCP 误差 5.2 mm，超过原 5 mm 门限，故左 home、右目标和最终双臂 home 尚未执行。按用户要求，将 `bright2/aruco_reach.py` 中左右臂共用的到位门限改为 `TCP_TARGET_TOLERANCE_M=0.010`；误差不超过 10 mm 时允许继续既定顺序，超过仍停止。
- 门限写入 `reach.json` 的 `tcp_target_tolerance_m`，失败提示显示实际误差及门限。目标移动检查（5 mm）、关节容差、状态失联/模式检查和速度均保持原值；放宽检查不改变标定精度，也不保证其他检查不会中止。
- 本地完整 72 项测试、xr ArUco 相关 9 项测试及 diff 检查通过；代码已同步，SHA256 两端一致。没有执行实机运动。若仍停在左目标姿态，先运行 `bash tools/dev/home_robot.sh` 成功回零后，再运行 `bash tools/dev/test_aruco_reach.sh --execute`。

## 最新：独立 home_robot.sh 改为项目零位

- 用户要求独立脚本使用我们的零位。`tools/dev/home_robot.sh` 默认实际执行：先双臂 12 关节全零，再 lift=0.40 m，最后 head pitch=0.24 rad/yaw=0，反馈确认后空闲。不再调用厂商 mode 11；手动推理会话的 `home_on_stop` 路径仍保持原实现。
- 新增 `bright2/desktop_home.py`，复用已验证接口的 MoveIt 双臂轨迹规划/执行，从当前关节状态规划，臂运动期间保持初始头部/升降。双臂到位后使用用户提供的 lift absolute controller + Float64MultiArray 和 HeadPanTiltControl 接口顺序归位。无需可见标记、API Key 或 install；TCP 重定时参数仍读取仓库现有标定 JSON 并校验源文件指纹。
- 增加身体连续 0.5 秒到位确认、关节反馈和模式新鲜度保护、失败停止后续步骤及清理；与 ArUco 测试共用互斥锁。头部归位速度为 0.24 rad/s；升降速度由现有绝对位置控制器配置决定。双臂维持 TCP 参考 5 cm/s、关节 0.10 rad/s 和保守重定时。
- `--dry-run` 仅版本预检；`--preview` 真实只读规划/接口预检；无参数实际回零。结果保存在 `.build/home-robot/run-*/home.json`。原入口备份在 xr `.build/before-project-home/`。
- 验证：本地及 xr `BRIGHT2_VENDOR_ROOT=... .venv/bin/python -m unittest discover -s tests -q` 完整 72 项通过；覆盖阶段失败阻断后续运动、初始身体非 home 的保持检查、反馈超时/漂移、预览不执行和失败清理。shell 语法、diff 检查通过。现有容器 `--dry-run` 通过；最终 `--preview` 的 `run-eLM9CT` 成功，包含实际 ROS 请求字段类型和服务/控制器存在性核验。
- 已同步代码和文档。没有使能、切换控制器或发送实机运动；新版完整回零及停止行为仍待现场执行验证。独立命令：`bash tools/dev/home_robot.sh`。

## 最新：实机左臂已到码，修复 1 Hz 状态超时误判

- 用户执行 `.build/aruco-reach/run-lkYwns`，左到目标约 106 秒，Action 成功且反馈换算 TCP 误差 3.932 mm，用户观察“基本对准”。左 home 开始约 12 秒后报 `control mode changed or status stale`；右臂未执行，左臂尚未回零。
- 只读应用日志：22:52:14.897 左目标成功，22:52:16.935 接受回程，22:52:28.622 收到本脚本取消，22:52:28.641 本脚本切空闲。在取消之前未观察到外部模式切换。当前模式 1/ready=true，轨迹控制器 inactive，安全控制器 active。
- 发现明确缺陷：状态流实测 1 Hz（22 条间隔约 0.99986～1.000144 s），原门限也是 1 s，正常抖动会误触发。旧错误没有分别记录 mode/ready/age，无法还原当时具体触发值；结合日志，此门限是本次误停的主要解释。
- 修复 `MODE_STATUS_TIMEOUT_S=3.0`，保留模式变化/未就绪立即停止、状态失联停止、关节反馈和 Action 容差检查；启动等待新收到的 mode 29 ready。执行前、轨迹中、到位和阶段间都核对。日志细分原因，增加阶段、消息年龄、模式历史、失败关节值及切空闲请求结果。
- 新增 `bash tools/dev/test_aruco_reach.sh --home-only [--execute]`，从实时关节反馈规划双臂全零，保持 lift=0.40、head pitch=0.24/yaw=0；不要求看见码，不限制双臂必须已在 home。未带 execute 仍只读。原 `home_robot.sh` 未改，仍是厂商 mode 11 所有设备回零，不能保证保留本测试身体零位。
- 本地及 xr 完整 68 项测试通过，包含 150 秒模拟 1 Hz 抖动不误停、真实 mode/ready 变化及 3 秒失联仍拒绝、无相机且非零起点恢复规划。真实当前姿态的 home-only 只读规划 `run-CtTFaV` 成功。修复已同步；本轮没有使能、切模式、实际回零或重试运动。

## 最新：末端参考速度调整为 5 cm/s

- 按用户要求将 `bright2/aruco_reach.py` 的 `max_tcp_speed` 默认值从 0.01 改为 0.05 m/s。关节限速 0.10 rad/s、规划器速度/加速度倍率 3% 和重定时余量保持原值，实际速度可能低于 5 cm/s；不能将旧参数约 8 分钟的预览耗时套用到新参数。
- 同步机器人脚本及说明；下次调用生效，无需 install。本次不执行机器人运动。
- 验证：`.venv/bin/python -m unittest discover -s tests -p test_aruco_reach.py -q` 的 6 项测试通过，`git diff --check` 通过，远端源码核对默认值为 0.05。

## 最新：ArUco 零偏移双臂顺序测试入口

- 用户明确要求夹爪中心到码中心、零偏移；顺序左臂到目标→左 home→右臂到同目标→双臂 home。用户指定身体零位：lift=0.40 m，head pitch=0.24 rad/yaw=0；厂商 MoveIt SRDF `ik_homing` 的 12 臂关节为 0。新流程保持头部/升降，不复用整机 mode 11 回零。
- 新增 `bright2/arm_kinematics.py`、`bright2/aruco_reach.py`、`tools/dev/test_aruco_reach.sh`、`tests/test_aruco_reach.py` 和 `docs/ARUCO_REACH.md`。默认仅识别/逆解/规划；显式 `--execute` 才使能并进入 mode 29 MoveIt 执行轨迹。无需 install、密钥或推理。
- 核实 `/trajectory_planning` 的纯规划响应和 dual_arm FollowJointTrajectory 接口；读取活动 robot_description，URDF FK 相对 q=0 的位姿与同步 neutral 反馈达到数值精度一致。用关节轨迹执行避免把 neutral PoseStamped 当作未经确认的 base_link 指令。FK/IK 数学一致性不等于手眼/TCP 物理准确性。
- 保持起始工具朝向，逆解受 URDF/EX001 客户端限位约束，四段预先全部规划，非活动臂保持检查；低速重定时、Action 容差与超时、头/升降状态监控、每段到位检查、目标 TCP 反馈检查和最终 home 核对。失败取消并切空闲，不强行完成剩余阶段或失败回零。
- 本地和 xr 完整 65 项测试通过；本地最终源版本再次 65 项通过。真实只读规划多次通过，最新 `.build/aruco-reach/run-Oyv1SZ/` 目标头部 XYZ `[-0.057512,-0.087633,0.632246]` m；四段均有轨迹，执行服务类型及 Action 存在性检查通过。首轮 `run-k0Sf0C` 记录约 89/89/147/148 秒，整个流程约 8 分钟。所有这些运行都未带 `--execute`，没有驱动、使能、模式切换或回零。
- 当前图像中码在瓶子/骰盅前。规划场景未确认包含桌面/支撑物，运行零偏移真实测试前必须现场确认夹爪和手臂路径空间；不能把“规划成功”当作现实无碰撞保证。未实测真正机械到位、回程或停机效果，手眼/TCP 仍是厂商假设与本轮候选映射。

## 最新：12 位置联合求解，结果持久保存

- 用户完成 `session-20261127-222046-819201`：12 位置各 5 帧，9 个拟合位置、3 个完整留出位置。新增 `bright2/solve_camera_pairs.py` 和 `tools/dev/solve_camera_pairs.sh`，固定内参，按正确针孔/鱼眼模型进行左右独立的多帧联合重投影优化；每帧标记姿态为优化变量，稳健损失且按位置均衡权重。验证位置不参与求解，无样本排除。
- 持久文件 `/home/xr/workspace/BRIGHT2/calibration/head-camera-pairs-20261127.json`，本地同名副本；SHA256 `27265e0444a8c2f3f54e0ef0b810bb5ce5c81aa6d472218b14f5b53b6e14e596`。分析目录 `.build/camera-pair-solutions/session-20261127-222046-819201-final/` 保留逐帧指标、源哈希和验证图。
- 独立验证头→腕角点 RMSE 平均左 0.768、右 0.622 px，最大 1.663/1.463 px。腕→头平均 1.290/3.689 px，最大 1.843/8.683 px。独立单目 PnP 中心三维分歧平均左 1.478、右 4.470 mm，最大 2.442/9.457 mm；不是机器人到位精度或外部真值精度。
- 输出还记录复用厂商手眼/TCP 参数得到的 `robot_mapping_candidate`，`executable=false`。只有当前臂姿态的相机互通被验证，动态手眼、TCP 和控制器坐标尚未完成物理验证。未覆盖厂商标定或接入运动。
- 实机只读核对：活动双臂 Cartesian 控制器 base_frame_id=base_link、末端 link6、is_use_relative_pose_command=false；客户端发布 PoseStamped 不填 frame_id，反馈使用 neutral。尚未确认内部转换语义，不能直接混用。用户明确想做真机运动测试，后续应核实命令坐标并接入单臂原位保持/5～10 mm 点动，再做运动后相机链和目标悬停验证。流程见 `docs/CAMERA_PAIR_SOLUTION.md`。
- 验证：本地完整 59 项测试通过；现有容器显式运行 `tests/opencv_camera_pairs.py` 的 4 项测试通过，包含已知混合镜头几何恢复、留出数据不影响解算、样本不足拒绝、候选机械臂映射方向。修复 Python 3.10 不支持下标内 starred unpack 的语法后复验通过；真实数据解算成功。没有实机运动、回零、推理或服务重启。

## 最新：空格/回车多位置采集入口

- 新增 `tools/dev/capture_camera_pairs.sh` 和宿主机标准库模块 `bright2/capture_camera_pairs.py`。空格/回车立即采一组，默认 5 帧；每第 4 个位置留出验证，v 切换用途，u 排除上一记录，q 保存退出。没有运动、推理、安装、重启或退出回零。
- 每帧保存原图、观测角点、内参、状态和时间戳；会话 manifest 原子保存，记录失败/中断/排除及左右各自有效样本。同步、新鲜度、标定及内参变化、头/升降/双臂参考姿态检查失败的样本不计有效；一侧至少 3/5 帧有效才计为该侧有效位置。检测可见性并不证明标定精度。
- `inspect_frames.sh` 新增 `BRIGHT2_FRAME_OUTPUT` 独立输出目录支持（不覆盖），`inspect_frames.py` 保存独立观测角点。已有单次调用入口继续可用。详见 `docs/CAMERA_PAIR_CAPTURE.md`。
- 本地及 xr 各 59 项测试通过；shell 语法和 diff 检查通过。真实交互终端验证空格采集、v 切换、回车采集、u 排除、q 保存退出。只读 smoke 会话 `.build/camera-pair-sessions/smoke-keyboard-20261127` 使用 1 帧测试参数：首组无标记正确不计有效，次组三路检测成功，随后按 u 排除；不是正式多位置标定数据。后续用户正常运行默认仍为每组 5 帧、至少 3 帧。
- 当前只提供采集，不自动联合拟合或应用标定。用户本阶段只需移动码，不需要移动机械臂；动态手眼关系/TCP/运动精度另行验证。

## 最新：第二个位置验证上一轮固定变换

- 用户重新放置标记后，采集 8 组三路完整检测的同步图像，清单 xr `.build/frame-inspection/pair-validation-20261127-221326.json`。离线固定使用上一轮 `batch-20261127-220737/camera_pairs.json` 中的相机变换，没有重新拟合新位置。实验脚本 `.build/camera-pair-analysis/validate_fixed_pair.py`，结果 `validation-20261127-221326/validation.json`，记录源文件 SHA256 和每帧观测。
- 标记中心相对上一轮平均位置移动约 63.0 mm（头部坐标分量约 +14.9/-16.2/+59.1 mm）。上一轮测量变换在新位置上的角点 RMSE 平均左 1.665、右 0.499 px，最大左 1.910、右 0.670 px；原有标定链平均左 92.763、右 96.672 px。
- 使用各相机独立 PnP 后比较标记中心三维位置，平均分歧左 2.89、右 8.18 mm，右侧最大 12.73 mm；这些是估计之间的分歧，不是外部真值精度。右侧像素投影小并不证明三维准确。
- 内参及厂商标定文件 SHA 相同，双臂反馈构造的相机变换未变；头部反馈有约几百分之一度的小变化，逐帧写入结果，没有强行宣称完全固定。原先 0.0001 rad 的严格检查被触发，核对后改为报告实际变化；没有据此宣称整机标定通过。
- 本轮没有修改生产代码/标定、安装、重启、推理或驱动机器人。已完成第二个位置的有限交叉验证；还需要更大范围、多深度/朝向的观测，以及手眼/TCP/控制坐标的独立验证。

## 最新：三路共同标记采样及离线相机对测量

- 用户将码放到左侧后，三路都能检测到完整 ID 0。连续采集 8 组同步图像，原始目录清单为 xr `.build/frame-inspection/pair-batch-20261127-220737.json`，没有控制机器人运动。
- 新增 `bright2/camera_pair_analysis.py`：从保存的图像独立检测角点，按针孔/鱼眼模型去畸变再做 IPPE，用前 4 组估计当前手腕姿态下的相机间变换，后 4 组检查跨视角投影。针孔、鱼眼两组合成已知位姿恢复验证通过；运行使用现有容器依赖，无安装。
- 结果 `.build/camera-pair-analysis/batch-20261127-220737/camera_pairs.json`：现有链路角点偏差约左 96、右 99 px；测得变换的留出样本平均误差左 0.463、右 0.571 px，最大 1.061、0.643 px。
- 单次摆放不足以完成标定：右侧估计的平移各轴标准差约 `[7.93,13.96,9.26]` mm，最大旋转偏差 3.58°；左侧约 `[3.17,3.20,2.16]` mm、1.29°。低像素误差不等于毫米级定位精度。测量相对旧链路的差异（左 85.6 mm/11.45°、右 71.0 mm/12.26°）也不能直接解释为机器人末端误差或用于补偿。
- 结果仅为当前姿态的独立测量，未替换厂商参数或接入运动。下一步移动标记到另一个可共同观察的位置，保持头部和双臂不动，做空间独立验证；之后才考虑多臂姿态手眼核对、TCP 和控制坐标验证。

## 最新：固定头部相机下的全坐标互通（只读）

- 用户将目标明确为头部相机、双手相机、双臂及 TCP 坐标互通，头相机与双臂基座固定。新增 `coordinate_frames.py`，固定外参配合时间同步的末端位姿，提供三维点/位姿转换和 TCP 几何目标预览，不执行运动。
- 新增 `tools/dev/inspect_frames.sh`，无需 install，读取同步三路图像与双臂状态，使用头部 PnP 结果预测手腕鱼眼图像中的同一 50 mm ArUco ID 0，并记录独立检测及角点误差。不会将缺少手腕观测或头部自重投影成功误报为跨视角验证成功。
- 本地/xr 53 项测试通过，覆盖全部帧转换闭环、移动左手只改变左侧动态帧、TCP 补偿、错误时间/矩阵/帧名拒绝及 RPY 奇异点。实景只读快照 `.build/frame-inspection/snapshot-M5xK6B` 成功：头部检测到码，左右手腕均未检测到完整码，跨视角物理验证仍待进行。
- 当前标记和工具仍为 `unverified_geometry_only`、`motion_authorized=false`。本轮未启动机器人、回零、发送 API 推理、修改厂商标定或重启服务。下一步需要让同一码分别同时被头部及一只手腕相机完整看到，做多位置交叉验证；之后才核对 TCP/控制指令和做低速运动。详见 `docs/COORDINATE_FRAMES.md`。
- 投影图人工复核发现左腕预测框与实际可见的部分标记明显错位；尚无完整手腕角点，不能给精确误差。当前转换链不可直接用于运动，需进一步核对历史标定姿态/neutral/图像模型等。右腕遮挡，不报告独立实测误差。

## 最新：50 mm ArUco 桌面坐标只读标定

- 用户确认黑边 50×50 mm、码面高于桌面 5 mm；字典兼容 DICT_4X4_50、ID 0。新增 `experiments/calibration/config/table-marker.json`、`bright2/table_calibration.py`、`tools/dev/calibrate_table.sh` 和几何测试。直接运行、不需安装，不修改原厂标定或运动配置。
- 头部相机内参取当前 CameraInfo，30 帧 IPPE_SQUARE 位姿估计；建立码中心下方 5 mm 的物理桌面原点，叠加 50 mm 网格和坐标轴。记录同步的双臂 neutral 状态、头部/升降状态和源文件 SHA256。按厂商历史投影公式计算候选 TCP/双臂变换，但未授权用于运动。
- 本地/xr 48 项测试通过；真实 OpenCV 合成姿态验证通过。只读实景完成两轮各 30 帧。最新 `/home/xr/workspace/BRIGHT2/.build/table-calibration/survey-hDnCvH/`：平移标准差 `[0.054,0.118,0.567]` mm、最大姿态偏差 0.317°、标记重投影 RMSE 均值 0.071 px。这些指标不代表机械臂绝对精度。
- 结果为 `draft_read_only`、`motion_authorized=false`，没有机器人运动、回零、API 调用或服务重启。现有手眼/TCP 的真实抓取中心关系仍待验证，不能据此宣称机械臂已能准确到达桌面目标。使用说明和限制见 `docs/TABLE_CALIBRATION.md`。

## 最新：独立回零脚本（2026-11-27）

- 新增 `tools/dev/home_robot.sh` 和自包含 `bright2/home_robot.py`。宿主机直接执行脚本，把程序传给现有容器运行，不依赖已安装 overlay，无需 install、密钥或推理启动。
- 核对当前厂商 infer_session.py SHA 与已审阅版本一致。复用 `_Services` 的 STOP/CLOSE、遥操作关闭、空闲、硬件使能及 home；全关节 mode 11，等待 FINISH 后回 mode 1。清理/前置失败不回零，回零失败/中断尝试切空闲；返回失败而不误报完成。检测到现有启动器或手动 gate 时拒绝，避免退出自动回零竞争。
- 本地 44 项测试全部通过，覆盖操作顺序、失败/中断、活动会话拒绝、厂商版本变化拒绝和 dry-run 不创建 ROS 服务。本轮没有执行实际回零。
- 已同步到 xr 项目；xr 44 项测试全部通过，真实容器 `bash tools/dev/home_robot.sh --dry-run` 通过，未调用 ROS/API 或启动运动。没有安装 overlay、重启服务或修改私有配置。直接运行 `bash /home/xr/workspace/BRIGHT2/tools/dev/home_robot.sh` 即可实际回零。

## 最新：按用户要求退出回零（2026-11-27）

- 用户已安装上一轮修复，开始本轮时活动 release 是 `42c00cdeeee420fbc171`。
- 新增持久配置 `home_on_stop: true`，默认启用，允许设为 false；退出摘要显示 mode 11 全关节范围。配置支持版本升为 4。本轮更新代码后需安装一次，以后改此配置不需安装。
- 复用当前厂商 launcher 的 `--home-on-stop`：START 成功且收到退出信号后执行 STOP/CLOSE；两者均成功才调用 home，进入 mode 11、等待 FINISH、再切 mode 1。包括推理失败后由终端触发的退出；清理失败不回零。不是 mode 9 仅双臂回零，`return_body=false` 不限制此流程。
- 退出等待上限从 150 秒扩至启用回零时 420 秒，容纳厂商各服务和回零等待；超时不误报成功。未新增自行生成的回零轨迹。
- 快照及源码指纹新增厂商 `scripts/infer_session.py`，保证部署前校验这一回零流程。真实启动器 run 函数使用模拟服务验证 START/STOP/CLOSE 失败跳过回零、成功顺序、禁用开关及回零失败返回错误。
- 本地 40 项测试通过，无跳过。本轮只做开发和离线/配置验证，不执行实际回零。
- 已同步 xr 项目，原源码备份 `.build/before-exit-homing-20261127-211546`；根目录私有配置仅增加 `home_on_stop=true`，其他字段保留，权限 0600。xr 40 项测试、`--check-config`、容器 `tools/dev/deploy_manual.py --check` 均通过。预备 release `a02fedba007c80e4329e`，本轮未安装/重启服务，需安装一次使本功能生效。

## 最新：实机首轮失败排查与修复（2026-11-27）

以下最新记录优先于下文按开发阶段保留的“未安装/未调用 API”等历史描述。

- 用户已安装 release `1347d7c982a46f4d7d3c` 并运行手动实机会话。只读检查容器内 `/tmp/bright2-session-l9412fpw.log` 和推理日志：20:52:32 首轮在 `execution_prefix` 抛出 `ValueError: G gripper outside [0, 1.526]: follow1_pos`，发生于 API 返回之后、执行器调用之前。此前会话同类失败。
- 正常同步执行日志出现闭合夹爪约 `-0.0223`、`-0.0063`。厂商 `gripper_command.py` 明确控制器允许下限 `-0.1`；解码第 0 行来自实测状态。旧校验错误地把名义零点作为硬下限。旧错误日志没有记录失败响应的具体行/值，不能确定该次是锚点还是预测点越界。
- 修复：保留 G 夹爪上限 `1.526`，下限对齐控制器 `-0.1`；不裁剪、不修改锚点/预测。整段 32 步仍检查形状、有限值、双臂一致性与范围，执行前 N 步；异常直接展示本地校验的臂、锚点/预测步和数值，日志补充范围。厂商任意异常只展示类型，避免透传密钥或服务端原文。
- 第二处故障：手动循环先调用 EX001 `safe_stop()` 释放 dispatcher/publisher，后续 STOP/CLOSE 暂停时再发布 reset，日志报 `RosPublisher is already shut down` 和 `cleanup:pause_workers`。改为 gate 通知终端之前先 `pause_for_remote_control()`，完整资源释放留给 CLOSE；状态机在 finally 中清理手动会话，即使 STOP 返回 false 或抛错也尝试 CLOSE，继续使用同一 client 锁防止并发清理替换后的会话。
- 去除重复机型配置摘要；配置支持版本升为 3，防止新版主机脚本继续使用旧节点。源码指纹新增 dispatcher 与夹爪限制模块，共 9 个。
- 本地验证：`BRIGHT2_VENDOR_ROOT=/tmp/bright2-vendor .venv/bin/python -m unittest discover -s tests -q`，39 项通过、无跳过；离线脚本 3 轮全部成功。新增覆盖负值锚点/预测、边界外拒绝（含丢弃尾部）、退出通知必须等待暂停、错误提示不泄漏任意异常文本，以及真实厂商 pause/safe_stop/shutdown 函数的模拟 I/O 生命周期。
- 已同步修复到 xr `/home/xr/workspace/BRIGHT2`，原文件备份 `.build/before-manual-fix-20261127-205738`，私有配置未动。xr 39 项测试也全部通过；`python3 tools/dev/deploy_manual.py --check` 通过真实容器导入及厂商 dry-run，预备 release `42c00cdeeee420fbc171`。活动服务仍为旧 release；本轮没有安装/重启，运行前需 `python3 tools/dev/deploy_manual.py --install`。
- 本轮未重放抓取指令、未调用真实 API 或启动动作。修复版需重新安装后实测，离线通过不代表实机 STOP/CLOSE 和动作执行已经验证。

## 已完成且有证据的工作

- 阅读用户提供的 52 页《Wallx API + 推理教程》，提取全文并查看第 25 至 28 页的图片参数表。PDF 中部分表格右侧原本就有截断，不能据此补猜缺失内容。
- 登录 `xr-msi-ex001-450`，核对 Docker 容器、启动命令和硬件配置。
- 主机 `/home/xr/workspace/bot_configs/config/hardware_config.yaml` 中，`robot_type=ex001`，左右臂 `end_effector_type=g_gripper`，`slave_type=ex001_6dof_hy_1.0`，`gripper_type=rm001_g1_dvt1`。
- 查看安装客户端的启动入口、API 编解码、状态转换、WebSocket 请求响应处理、同步执行与 RTC 相关代码。
- 在真实 client 容器执行过同步模式 `--dry-run`：`quanta_x1_pro/gripper-g`、`normalization=provided`、双臂模式、32 帧、5 ms 控制周期、7 倍插值、任务 `pick up the dice`。使用占位 API Key。
- 输出明确为 `dry-run: config valid; no ROS services called`。解析后的配置自动补齐 `api_schema=public_v2`、`use_history=true`、`image_wire_format=jpeg`、`camera_resize_align=32`。
- 整理知识到本仓库，保留原始 PDF、可搜索文本和关键源码指纹。
- 2026-11-27 补充 API 输入输出速览及三类历史维护说明，再次只读核对 Task B 自动历史默认值和按连接周期的 reset_history 条件；补充新局、子目标切换、上游重连和任务状态持久化的开发建议。此次只修改文档。

## 2026-11-27：可选手动单步同步模式

按用户要求实现，当前范围仅开发与离线验证：

- `bright2/` 提供配置校验、终端交互、Unix socket 单轮门控、同步客户端适配、32→8 模型步截取及离线模拟器。
- 每轮人工输入后才采样；空回车只复用 instruction，首次空输入拒绝；支持 `/new` 和 `/quit`。完整响应先验证，再保留状态锚点 + 8 预测点，剩余 24 步丢弃。
- 原采样/推理/执行器复用；手动模式每轮只尝试一次 API 请求，错误不自动重试。断开、STOP、控制或连接代次变更时不继续执行旧响应。
- 新一局显式重置历史，处理首次显式重置与厂商自动重置标记的衔接；不改常规请求的会话字段。
- 用 `tools/dev/prepare_overlay.py` 生成独立 `x2robot_infer` 适配副本。只对明确启用的任务选择手动子类；无配置/禁用时保留原 client 和同步循环。生成前核对 7 个源码指纹。
- 安装版的可维护上游 checkout 尚未找到，因此扩展、生成器和版本指纹放在 BRIGHT2 管理；没有直接改容器安装源码。

验证命令（xr 主机 `/home/xr/workspace/BRIGHT2`）：

```bash
BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" \
  .venv/bin/python -m unittest discover -s tests -v
.venv/bin/python -m bright2.check bright2/adapters/wallx/config/manual-sync.example.json
.venv/bin/python -m bright2.offline \
  --script bright2/adapters/wallx/config/offline-demo.txt --trace .build/offline-demo-trace.json
.venv/bin/python tools/dev/prepare_overlay.py \
  --vendor-root .build/vendor-snapshot --output .build/manual-overlay
```

结果：24 项测试全部通过，无跳过；配置检查通过；3 次模拟请求/执行通过；独立 overlay 生成和语法校验通过。已在本地 Python 3.10 与 xr Python 3.12 验证。真实厂商解码/插值/执行准备函数在模拟 I/O 下确认：手动 9 行→57 控制点，到预测第 8 步；普通同步 33 行→225 点，到第 32 步。记录见 [离线验证摘要](references/MANUAL_OFFLINE_VALIDATION.txt)。

产物包括 xr 项目下的 `.venv`、`.build/vendor-snapshot`、`.build/manual-overlay` 和离线 trace，均不入 Git。xr 系统缺 `ensurepip`，通过独立 venv 和 pip wheel 完成依赖准备，没有安装系统包或改生产 Python。

**尚未部署或启用到运行中服务；没有真实 API 调用、ROS 控制服务调用、机器人启动/动作/回零，也没有重启容器。** 完整 ROS 接入、控制保持与中断、API 历史兼容性仍待后续验证。操作见 [MANUAL_SYNC.md](MANUAL_SYNC.md)。

## 尚未验证

### 后续：实机启动入口已准备

用户要求“直接上实机，给出运行指令”。新增 `tools/dev/deploy_manual.py`（`--check`、`--install`、`--restore`）、`tools/dev/run_manual_robot.sh`、`bright2/live_node.py` 和 `bright2/robot_session.py`。安装命令会备份并替换节点入口、加载独立 release、重启推理服务；运行命令验证活动节点的 overlay/PID/启动代次后隐藏读取密钥并启动交互会话。原 launcher 在退出时收到 SIGINT，执行 STOP/CLOSE，不回零。

实际执行 `python3 tools/dev/deploy_manual.py --check` 成功：当前容器中真实导入了 overlay 的状态机，厂商启动器输出 `dry-run: config valid; no ROS services called`；API Key 输出为掩码。预检文件位于容器 `/opt/bright2/releases/`，但没有修改活动节点入口、重启服务、发起真实 API 推理或启动硬件。新增 4 项入口测试，完整测试共 28 项。实机命令见 [MANUAL_SYNC.md](MANUAL_SYNC.md)。

### 后续：持久配置与可配置执行步数

用户要求保存密钥、执行步数及 history，并明确配置与代码库同层。新增根目录 `config.example.json`，实际配置为 `config.local.json`（0600，Git 忽略）。默认按仓库路径读取，不依赖 cwd，不再每次询问密钥或参数；主机通过 stdin 给容器传递本轮私有快照，退出后删除临时文件。原 home 目录默认文件已迁移至根目录，不覆盖用户已有文件。

`execute_steps` 可配 1～32，默认 8；`prediction_steps` 仍校验 32。配置值贯穿原生参数、动作裁切、终端提示和完成统计。`use_history` 显式传入 API 配置；`--dry-run` 使用占位密钥。旧版活动节点会在启动硬件之前被拒绝，更新程序需安装一次；以后改 JSON 不需要安装或重启。

验证：完整 35 项测试通过（本地及 xr）；覆盖私有文件不覆盖、权限、密钥不输出/不经 argv、临时副本清理、history=false、6 步端到端及真实厂商 1/6/32 步插值。复验时发现 Unix socket 文件创建早于 listen 的短暂竞态，已加入有限连接重试及测试。当前容器真实导入和厂商默认配置 dry-run 通过。没有因本次配置开发重启服务或驱动机器人。

验证命令：`bash tools/dev/run_manual_robot.sh --check-config`；`BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" .venv/bin/python -m unittest discover -s tests -q`；`python3 tools/dev/deploy_manual.py --check`。配置/API/实机验证仍分开：上述结果不证明真实 Key、云端历史或机械动作效果。

### 云端与硬件仍待实测

配置补充：用户询问机器人类型，已把 `robot_type=ex001` 和 `embodiment=quanta_x1_pro/gripper-g` 加入根目录配置及模板，启动摘要展示机型，API 本体从配置传递；当前仅支持此组合，其他机型/夹爪在硬件启动前拒绝。私有配置只补缺失字段，不覆盖密钥或用户设置。配置支持版本升为 2，旧活动节点须更新一次。35 项测试复验通过，覆盖错误机型、错误夹爪和本体参数透传。本次未重启或启动机器人。

- 没有提供或验证真实 Wall-X API Key。
- 没有连接 API 获取 metadata，没有实测响应、网络延迟或服务端当前模型版本。
- 服务端历史窗口、保存字段、保留期限、session_id 隔离、新局重置和重连行为均未做云端验证。
- 没有运行 `--check`、正式同步推理或 RTC 推理。
- 没有检查实时三路图像质量、相机同步情况、末端/TCP 标定或夹爪端点映射。
- 没有驱动机械臂、夹爪、底盘、头或升降，没有执行回零。
- 没有实现 WebSocket 代理 harness、骰子检测、业务任务状态机、成功判定、录制或回放程序。手动客户端适配和离线模拟器已实现，但尚未做真实运行验证。

`--dry-run` 通过只证明配置构建与校验通过，不证明 API 可达、密钥有效、传感器正常或任务可完成。

## 下一步开发建议

1. 明确第一个骰子任务和完成标准，例如抓取、投掷或读取点数。确认工作台布置、骰子尺寸与可用视角；当前对话没有给出这些条件。
2. 在已有执行环境中提供 API Key，以 `--check` 验证鉴权、协议和延迟，记录实际 metadata。该检查使用合成观测，不代表真实场景效果。
3. 增加只采集/显示真实观测的入口，核对三路图像、左右臂绝对位姿、RPY 与夹爪量程。
4. 在后续用户授权部署时，将已离线验证的手动模式 overlay 接入推理节点，确认实际导入路径、STOP/CLOSE 和启动器退出协同。不能只给未接入的原服务传 `bright2_manual` 参数。
5. 在实际任务允许进行实机调试时验证基础动作，再增加任务状态机、骰子识别、失败恢复和实验记录。
6. 同步链路确认后再接 RTC，复用 client 的轨迹队列与延迟估计，避免自己重复维护两套动作时间轴。

## 当前仓库状态

交接文档已提交。本次在项目中新增手动模式代码、测试、配置示例、overlay 生成器及说明，未创建 Git 提交；没有修改容器安装源码、配置、镜像或服务。提交记录以 `git log` 为准。

后续 agent 应在此处追加实际完成情况，同时更新已过时的描述，不要把本节的建议标为完成。

## 2026-11-28：提交前验证

- 汇总 PoseBridge 单次定位、左臂键盘摆位与夹爪控制、绝对目标朝向、同会话试摇，以及往复/双关节/甩腕工具和对应文档、测试。
- 本机与机器人源码逐文件核对一致；保留本机文档中已有的用户确认记录。
- 本机 `BRIGHT2_VENDOR_ROOT=/tmp/bright2-vendor .venv/bin/python -m unittest discover -s tests -v`：167 项通过；机器人使用 `.build/vendor-snapshot` 的同一测试命令：167 项通过，均无跳过。
- 本次仅离线验证与版本提交，不代表新增实机验证；私有配置与运行产物不纳入提交。
