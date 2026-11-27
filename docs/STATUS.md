# 当前状态与开发交接

记录日期：2026-11-27，Asia/Shanghai。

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
- 已同步代码和文档；本轮没有使能、切模式或实际运动。用户可重跑 `bash tools/test_aruco_reach.sh --execute`；完整实机运动仍待验证。

## 最新：平滑通过中间轨迹点，保留速度和加速度

- 用户要求平滑运动到目标。新增 `bright2/smooth_trajectory.py`：保留规划器中间点的速度和加速度，起终点归零，以五次样条连接；按整个曲线统一缩放时间、速度、加速度，取消逐点速度清零和旧的 2 倍重定时。`ArmKinematics` 新增 TCP 平移雅可比及 URDF 速度限值读取。独立 home 的双臂回程共用新实现，头部/升降接口未改变。
- 默认规划器速度/加速度倍率为 20%/10%，TCP 参考限速保持 0.10 m/s，关节速度 0.50 rad/s、加速度 0.50 rad/s²。以 Bernstein 系数凸包界检查整段关节位置、速度和加速度；额外拒绝会超出相邻点关节范围的插值。TCP 每段至少 10 个采样区间且关节变化界每区间不超过 0.01 rad，用雅可比求速度并留 10% 余量。该 TCP 检查是数值采样估计，不是严格连续时间笛卡尔速度证明，也不是实机测量。
- 只读核实当前控制器 `interpolation_method=splines`、不允许终点非零速度；执行前新增参数核验。ROS 2 文档说明位置/速度/加速度输入对应五次样条。现有状态失联、模式变化、关节容差、TCP 10 mm 到位检查和阶段间 2 秒停留保留。
- 对用户此前 `run-tePFXE` 的同一左臂起点/目标只读重新规划，原保存执行轨迹 45.65 秒，新轨迹预计 9.01 秒；4001 点独立重建采样得到 TCP 峰值 0.09092 m/s、关节速度峰值 0.43448 rad/s、加速度峰值 0.15447 rad/s²。对比资料在本地 `.build/smooth-motion/`；这是轨迹计算，不是实机耗时。
- 本地及 xr 完整 78 项测试通过；新增雅可比有限差分校验、控制器曲线重建/连续性与起终点静止、整段速度/加速度及 TCP 检查、插值过冲拒绝、无效输入和 URDF 限速覆盖。`git diff --check` 通过。
- 实际当前目标的只读完整预览 `run-vMYPne` 成功，四段预计 12.476 / 10.342 / 10.772 / 10.777 秒，均有 49 个非零速度中间点，反馈门限仍 10 mm。日志 `sequence[].motion` 记录耗时、倍率、关节界及 TCP 采样峰值。独立 home 的 `--preview`（`run-1CKqUL`）也通过，当前位置已接近零位，臂轨迹约 0.8 秒。
- 已同步源码和文档，无需 install。旧源码备份在 xr `.build/before-smooth-motion/`。本轮没有使能、切换模式或执行运动；新速度下真实跟踪、到位误差和平滑程度仍待现场验证。执行命令保持 `bash tools/test_aruco_reach.sh --execute`。

## 最新：双臂 TCP 参考速度调整为 10 cm/s

- 按用户要求将 `prepare_trajectory` 的 `max_tcp_speed` 从 0.05 改为 0.10 m/s。ArUco 左右目标、回程以及独立 `home_robot.sh` 的双臂回零共用此参数；下一次启动生效，无需 install。
- 关节参考限速 0.10 rad/s、规划器速度/加速度倍率 3%、重定时余量、TCP 到位门限 10 mm 保持不变；实际速度可能低于 10 cm/s，不能保证耗时减半。头部及升降速度未修改。
- 本地及 xr ArUco 相关测试各 9 项通过，diff 检查通过，代码 SHA256 两端一致。说明同步更新。本次没有执行实机运动，新速度的实际运行耗时待验证。

## 最新：左右臂 TCP 到位门限放宽至 10 mm

- 用户运行 `run-tePFXE`，左目标阶段反馈换算 TCP 误差 5.2 mm，超过原 5 mm 门限，故左 home、右目标和最终双臂 home 尚未执行。按用户要求，将 `bright2/aruco_reach.py` 中左右臂共用的到位门限改为 `TCP_TARGET_TOLERANCE_M=0.010`；误差不超过 10 mm 时允许继续既定顺序，超过仍停止。
- 门限写入 `reach.json` 的 `tcp_target_tolerance_m`，失败提示显示实际误差及门限。目标移动检查（5 mm）、关节容差、状态失联/模式检查和速度均保持原值；放宽检查不改变标定精度，也不保证其他检查不会中止。
- 本地完整 72 项测试、xr ArUco 相关 9 项测试及 diff 检查通过；代码已同步，SHA256 两端一致。没有执行实机运动。若仍停在左目标姿态，先运行 `bash tools/home_robot.sh` 成功回零后，再运行 `bash tools/test_aruco_reach.sh --execute`。

## 最新：独立 home_robot.sh 改为项目零位

- 用户要求独立脚本使用我们的零位。`tools/home_robot.sh` 默认实际执行：先双臂 12 关节全零，再 lift=0.40 m，最后 head pitch=0.24 rad/yaw=0，反馈确认后空闲。不再调用厂商 mode 11；手动推理会话的 `home_on_stop` 路径仍保持原实现。
- 新增 `bright2/desktop_home.py`，复用已验证接口的 MoveIt 双臂轨迹规划/执行，从当前关节状态规划，臂运动期间保持初始头部/升降。双臂到位后使用用户提供的 lift absolute controller + Float64MultiArray 和 HeadPanTiltControl 接口顺序归位。无需可见标记、API Key 或 install；TCP 重定时参数仍读取仓库现有标定 JSON 并校验源文件指纹。
- 增加身体连续 0.5 秒到位确认、关节反馈和模式新鲜度保护、失败停止后续步骤及清理；与 ArUco 测试共用互斥锁。头部归位速度为 0.24 rad/s；升降速度由现有绝对位置控制器配置决定。双臂维持 TCP 参考 5 cm/s、关节 0.10 rad/s 和保守重定时。
- `--dry-run` 仅版本预检；`--preview` 真实只读规划/接口预检；无参数实际回零。结果保存在 `.build/home-robot/run-*/home.json`。原入口备份在 xr `.build/before-project-home/`。
- 验证：本地及 xr `BRIGHT2_VENDOR_ROOT=... .venv/bin/python -m unittest discover -s tests -q` 完整 72 项通过；覆盖阶段失败阻断后续运动、初始身体非 home 的保持检查、反馈超时/漂移、预览不执行和失败清理。shell 语法、diff 检查通过。现有容器 `--dry-run` 通过；最终 `--preview` 的 `run-eLM9CT` 成功，包含实际 ROS 请求字段类型和服务/控制器存在性核验。
- 已同步代码和文档。没有使能、切换控制器或发送实机运动；新版完整回零及停止行为仍待现场执行验证。独立命令：`bash tools/home_robot.sh`。

## 最新：实机左臂已到码，修复 1 Hz 状态超时误判

- 用户执行 `.build/aruco-reach/run-lkYwns`，左到目标约 106 秒，Action 成功且反馈换算 TCP 误差 3.932 mm，用户观察“基本对准”。左 home 开始约 12 秒后报 `control mode changed or status stale`；右臂未执行，左臂尚未回零。
- 只读应用日志：22:52:14.897 左目标成功，22:52:16.935 接受回程，22:52:28.622 收到本脚本取消，22:52:28.641 本脚本切空闲。在取消之前未观察到外部模式切换。当前模式 1/ready=true，轨迹控制器 inactive，安全控制器 active。
- 发现明确缺陷：状态流实测 1 Hz（22 条间隔约 0.99986～1.000144 s），原门限也是 1 s，正常抖动会误触发。旧错误没有分别记录 mode/ready/age，无法还原当时具体触发值；结合日志，此门限是本次误停的主要解释。
- 修复 `MODE_STATUS_TIMEOUT_S=3.0`，保留模式变化/未就绪立即停止、状态失联停止、关节反馈和 Action 容差检查；启动等待新收到的 mode 29 ready。执行前、轨迹中、到位和阶段间都核对。日志细分原因，增加阶段、消息年龄、模式历史、失败关节值及切空闲请求结果。
- 新增 `bash tools/test_aruco_reach.sh --home-only [--execute]`，从实时关节反馈规划双臂全零，保持 lift=0.40、head pitch=0.24/yaw=0；不要求看见码，不限制双臂必须已在 home。未带 execute 仍只读。原 `home_robot.sh` 未改，仍是厂商 mode 11 所有设备回零，不能保证保留本测试身体零位。
- 本地及 xr 完整 68 项测试通过，包含 150 秒模拟 1 Hz 抖动不误停、真实 mode/ready 变化及 3 秒失联仍拒绝、无相机且非零起点恢复规划。真实当前姿态的 home-only 只读规划 `run-CtTFaV` 成功。修复已同步；本轮没有使能、切模式、实际回零或重试运动。

## 最新：末端参考速度调整为 5 cm/s

- 按用户要求将 `bright2/aruco_reach.py` 的 `max_tcp_speed` 默认值从 0.01 改为 0.05 m/s。关节限速 0.10 rad/s、规划器速度/加速度倍率 3% 和重定时余量保持原值，实际速度可能低于 5 cm/s；不能将旧参数约 8 分钟的预览耗时套用到新参数。
- 同步机器人脚本及说明；下次调用生效，无需 install。本次不执行机器人运动。
- 验证：`.venv/bin/python -m unittest discover -s tests -p test_aruco_reach.py -q` 的 6 项测试通过，`git diff --check` 通过，远端源码核对默认值为 0.05。

## 最新：ArUco 零偏移双臂顺序测试入口

- 用户明确要求夹爪中心到码中心、零偏移；顺序左臂到目标→左 home→右臂到同目标→双臂 home。用户指定身体零位：lift=0.40 m，head pitch=0.24 rad/yaw=0；厂商 MoveIt SRDF `ik_homing` 的 12 臂关节为 0。新流程保持头部/升降，不复用整机 mode 11 回零。
- 新增 `bright2/arm_kinematics.py`、`bright2/aruco_reach.py`、`tools/test_aruco_reach.sh`、`tests/test_aruco_reach.py` 和 `docs/ARUCO_REACH.md`。默认仅识别/逆解/规划；显式 `--execute` 才使能并进入 mode 29 MoveIt 执行轨迹。无需 install、密钥或推理。
- 核实 `/trajectory_planning` 的纯规划响应和 dual_arm FollowJointTrajectory 接口；读取活动 robot_description，URDF FK 相对 q=0 的位姿与同步 neutral 反馈达到数值精度一致。用关节轨迹执行避免把 neutral PoseStamped 当作未经确认的 base_link 指令。FK/IK 数学一致性不等于手眼/TCP 物理准确性。
- 保持起始工具朝向，逆解受 URDF/EX001 客户端限位约束，四段预先全部规划，非活动臂保持检查；低速重定时、Action 容差与超时、头/升降状态监控、每段到位检查、目标 TCP 反馈检查和最终 home 核对。失败取消并切空闲，不强行完成剩余阶段或失败回零。
- 本地和 xr 完整 65 项测试通过；本地最终源版本再次 65 项通过。真实只读规划多次通过，最新 `.build/aruco-reach/run-Oyv1SZ/` 目标头部 XYZ `[-0.057512,-0.087633,0.632246]` m；四段均有轨迹，执行服务类型及 Action 存在性检查通过。首轮 `run-k0Sf0C` 记录约 89/89/147/148 秒，整个流程约 8 分钟。所有这些运行都未带 `--execute`，没有驱动、使能、模式切换或回零。
- 当前图像中码在瓶子/骰盅前。规划场景未确认包含桌面/支撑物，运行零偏移真实测试前必须现场确认夹爪和手臂路径空间；不能把“规划成功”当作现实无碰撞保证。未实测真正机械到位、回程或停机效果，手眼/TCP 仍是厂商假设与本轮候选映射。

## 最新：12 位置联合求解，结果持久保存

- 用户完成 `session-20261127-222046-819201`：12 位置各 5 帧，9 个拟合位置、3 个完整留出位置。新增 `bright2/solve_camera_pairs.py` 和 `tools/solve_camera_pairs.sh`，固定内参，按正确针孔/鱼眼模型进行左右独立的多帧联合重投影优化；每帧标记姿态为优化变量，稳健损失且按位置均衡权重。验证位置不参与求解，无样本排除。
- 持久文件 `/home/xr/workspace/BRIGHT2/calibration/head-camera-pairs-20261127.json`，本地同名副本；SHA256 `27265e0444a8c2f3f54e0ef0b810bb5ce5c81aa6d472218b14f5b53b6e14e596`。分析目录 `.build/camera-pair-solutions/session-20261127-222046-819201-final/` 保留逐帧指标、源哈希和验证图。
- 独立验证头→腕角点 RMSE 平均左 0.768、右 0.622 px，最大 1.663/1.463 px。腕→头平均 1.290/3.689 px，最大 1.843/8.683 px。独立单目 PnP 中心三维分歧平均左 1.478、右 4.470 mm，最大 2.442/9.457 mm；不是机器人到位精度或外部真值精度。
- 输出还记录复用厂商手眼/TCP 参数得到的 `robot_mapping_candidate`，`executable=false`。只有当前臂姿态的相机互通被验证，动态手眼、TCP 和控制器坐标尚未完成物理验证。未覆盖厂商标定或接入运动。
- 实机只读核对：活动双臂 Cartesian 控制器 base_frame_id=base_link、末端 link6、is_use_relative_pose_command=false；客户端发布 PoseStamped 不填 frame_id，反馈使用 neutral。尚未确认内部转换语义，不能直接混用。用户明确想做真机运动测试，后续应核实命令坐标并接入单臂原位保持/5～10 mm 点动，再做运动后相机链和目标悬停验证。流程见 `docs/CAMERA_PAIR_SOLUTION.md`。
- 验证：本地完整 59 项测试通过；现有容器显式运行 `tests/opencv_camera_pairs.py` 的 4 项测试通过，包含已知混合镜头几何恢复、留出数据不影响解算、样本不足拒绝、候选机械臂映射方向。修复 Python 3.10 不支持下标内 starred unpack 的语法后复验通过；真实数据解算成功。没有实机运动、回零、推理或服务重启。

## 最新：空格/回车多位置采集入口

- 新增 `tools/capture_camera_pairs.sh` 和宿主机标准库模块 `bright2/capture_camera_pairs.py`。空格/回车立即采一组，默认 5 帧；每第 4 个位置留出验证，v 切换用途，u 排除上一记录，q 保存退出。没有运动、推理、安装、重启或退出回零。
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
- 新增 `tools/inspect_frames.sh`，无需 install，读取同步三路图像与双臂状态，使用头部 PnP 结果预测手腕鱼眼图像中的同一 50 mm ArUco ID 0，并记录独立检测及角点误差。不会将缺少手腕观测或头部自重投影成功误报为跨视角验证成功。
- 本地/xr 53 项测试通过，覆盖全部帧转换闭环、移动左手只改变左侧动态帧、TCP 补偿、错误时间/矩阵/帧名拒绝及 RPY 奇异点。实景只读快照 `.build/frame-inspection/snapshot-M5xK6B` 成功：头部检测到码，左右手腕均未检测到完整码，跨视角物理验证仍待进行。
- 当前标记和工具仍为 `unverified_geometry_only`、`motion_authorized=false`。本轮未启动机器人、回零、发送 API 推理、修改厂商标定或重启服务。下一步需要让同一码分别同时被头部及一只手腕相机完整看到，做多位置交叉验证；之后才核对 TCP/控制指令和做低速运动。详见 `docs/COORDINATE_FRAMES.md`。
- 投影图人工复核发现左腕预测框与实际可见的部分标记明显错位；尚无完整手腕角点，不能给精确误差。当前转换链不可直接用于运动，需进一步核对历史标定姿态/neutral/图像模型等。右腕遮挡，不报告独立实测误差。

## 最新：50 mm ArUco 桌面坐标只读标定

- 用户确认黑边 50×50 mm、码面高于桌面 5 mm；字典兼容 DICT_4X4_50、ID 0。新增 `config/table-marker.json`、`bright2/table_calibration.py`、`tools/calibrate_table.sh` 和几何测试。直接运行、不需安装，不修改原厂标定或运动配置。
- 头部相机内参取当前 CameraInfo，30 帧 IPPE_SQUARE 位姿估计；建立码中心下方 5 mm 的物理桌面原点，叠加 50 mm 网格和坐标轴。记录同步的双臂 neutral 状态、头部/升降状态和源文件 SHA256。按厂商历史投影公式计算候选 TCP/双臂变换，但未授权用于运动。
- 本地/xr 48 项测试通过；真实 OpenCV 合成姿态验证通过。只读实景完成两轮各 30 帧。最新 `/home/xr/workspace/BRIGHT2/.build/table-calibration/survey-hDnCvH/`：平移标准差 `[0.054,0.118,0.567]` mm、最大姿态偏差 0.317°、标记重投影 RMSE 均值 0.071 px。这些指标不代表机械臂绝对精度。
- 结果为 `draft_read_only`、`motion_authorized=false`，没有机器人运动、回零、API 调用或服务重启。现有手眼/TCP 的真实抓取中心关系仍待验证，不能据此宣称机械臂已能准确到达桌面目标。使用说明和限制见 `docs/TABLE_CALIBRATION.md`。

## 最新：独立回零脚本（2026-11-27）

- 新增 `tools/home_robot.sh` 和自包含 `bright2/home_robot.py`。宿主机直接执行脚本，把程序传给现有容器运行，不依赖已安装 overlay，无需 install、密钥或推理启动。
- 核对当前厂商 infer_session.py SHA 与已审阅版本一致。复用 `_Services` 的 STOP/CLOSE、遥操作关闭、空闲、硬件使能及 home；全关节 mode 11，等待 FINISH 后回 mode 1。清理/前置失败不回零，回零失败/中断尝试切空闲；返回失败而不误报完成。检测到现有启动器或手动 gate 时拒绝，避免退出自动回零竞争。
- 本地 44 项测试全部通过，覆盖操作顺序、失败/中断、活动会话拒绝、厂商版本变化拒绝和 dry-run 不创建 ROS 服务。本轮没有执行实际回零。
- 已同步到 xr 项目；xr 44 项测试全部通过，真实容器 `bash tools/home_robot.sh --dry-run` 通过，未调用 ROS/API 或启动运动。没有安装 overlay、重启服务或修改私有配置。直接运行 `bash /home/xr/workspace/BRIGHT2/tools/home_robot.sh` 即可实际回零。

## 最新：按用户要求退出回零（2026-11-27）

- 用户已安装上一轮修复，开始本轮时活动 release 是 `42c00cdeeee420fbc171`。
- 新增持久配置 `home_on_stop: true`，默认启用，允许设为 false；退出摘要显示 mode 11 全关节范围。配置支持版本升为 4。本轮更新代码后需安装一次，以后改此配置不需安装。
- 复用当前厂商 launcher 的 `--home-on-stop`：START 成功且收到退出信号后执行 STOP/CLOSE；两者均成功才调用 home，进入 mode 11、等待 FINISH、再切 mode 1。包括推理失败后由终端触发的退出；清理失败不回零。不是 mode 9 仅双臂回零，`return_body=false` 不限制此流程。
- 退出等待上限从 150 秒扩至启用回零时 420 秒，容纳厂商各服务和回零等待；超时不误报成功。未新增自行生成的回零轨迹。
- 快照及源码指纹新增厂商 `scripts/infer_session.py`，保证部署前校验这一回零流程。真实启动器 run 函数使用模拟服务验证 START/STOP/CLOSE 失败跳过回零、成功顺序、禁用开关及回零失败返回错误。
- 本地 40 项测试通过，无跳过。本轮只做开发和离线/配置验证，不执行实际回零。
- 已同步 xr 项目，原源码备份 `.build/before-exit-homing-20261127-211546`；根目录私有配置仅增加 `home_on_stop=true`，其他字段保留，权限 0600。xr 40 项测试、`--check-config`、容器 `tools/deploy_manual.py --check` 均通过。预备 release `a02fedba007c80e4329e`，本轮未安装/重启服务，需安装一次使本功能生效。

## 最新：实机首轮失败排查与修复（2026-11-27）

以下最新记录优先于下文按开发阶段保留的“未安装/未调用 API”等历史描述。

- 用户已安装 release `1347d7c982a46f4d7d3c` 并运行手动实机会话。只读检查容器内 `/tmp/bright2-session-l9412fpw.log` 和推理日志：20:52:32 首轮在 `execution_prefix` 抛出 `ValueError: G gripper outside [0, 1.526]: follow1_pos`，发生于 API 返回之后、执行器调用之前。此前会话同类失败。
- 正常同步执行日志出现闭合夹爪约 `-0.0223`、`-0.0063`。厂商 `gripper_command.py` 明确控制器允许下限 `-0.1`；解码第 0 行来自实测状态。旧校验错误地把名义零点作为硬下限。旧错误日志没有记录失败响应的具体行/值，不能确定该次是锚点还是预测点越界。
- 修复：保留 G 夹爪上限 `1.526`，下限对齐控制器 `-0.1`；不裁剪、不修改锚点/预测。整段 32 步仍检查形状、有限值、双臂一致性与范围，执行前 N 步；异常直接展示本地校验的臂、锚点/预测步和数值，日志补充范围。厂商任意异常只展示类型，避免透传密钥或服务端原文。
- 第二处故障：手动循环先调用 EX001 `safe_stop()` 释放 dispatcher/publisher，后续 STOP/CLOSE 暂停时再发布 reset，日志报 `RosPublisher is already shut down` 和 `cleanup:pause_workers`。改为 gate 通知终端之前先 `pause_for_remote_control()`，完整资源释放留给 CLOSE；状态机在 finally 中清理手动会话，即使 STOP 返回 false 或抛错也尝试 CLOSE，继续使用同一 client 锁防止并发清理替换后的会话。
- 去除重复机型配置摘要；配置支持版本升为 3，防止新版主机脚本继续使用旧节点。源码指纹新增 dispatcher 与夹爪限制模块，共 9 个。
- 本地验证：`BRIGHT2_VENDOR_ROOT=/tmp/bright2-vendor .venv/bin/python -m unittest discover -s tests -q`，39 项通过、无跳过；离线脚本 3 轮全部成功。新增覆盖负值锚点/预测、边界外拒绝（含丢弃尾部）、退出通知必须等待暂停、错误提示不泄漏任意异常文本，以及真实厂商 pause/safe_stop/shutdown 函数的模拟 I/O 生命周期。
- 已同步修复到 xr `/home/xr/workspace/BRIGHT2`，原文件备份 `.build/before-manual-fix-20261127-205738`，私有配置未动。xr 39 项测试也全部通过；`python3 tools/deploy_manual.py --check` 通过真实容器导入及厂商 dry-run，预备 release `42c00cdeeee420fbc171`。活动服务仍为旧 release；本轮没有安装/重启，运行前需 `python3 tools/deploy_manual.py --install`。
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
- 用 `tools/prepare_overlay.py` 生成独立 `x2robot_infer` 适配副本。只对明确启用的任务选择手动子类；无配置/禁用时保留原 client 和同步循环。生成前核对 7 个源码指纹。
- 安装版的可维护上游 checkout 尚未找到，因此扩展、生成器和版本指纹放在 BRIGHT2 管理；没有直接改容器安装源码。

验证命令（xr 主机 `/home/xr/workspace/BRIGHT2`）：

```bash
BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" \
  .venv/bin/python -m unittest discover -s tests -v
.venv/bin/python -m bright2.check config/manual-sync.example.json
.venv/bin/python -m bright2.offline \
  --script config/offline-demo.txt --trace .build/offline-demo-trace.json
.venv/bin/python tools/prepare_overlay.py \
  --vendor-root .build/vendor-snapshot --output .build/manual-overlay
```

结果：24 项测试全部通过，无跳过；配置检查通过；3 次模拟请求/执行通过；独立 overlay 生成和语法校验通过。已在本地 Python 3.10 与 xr Python 3.12 验证。真实厂商解码/插值/执行准备函数在模拟 I/O 下确认：手动 9 行→57 控制点，到预测第 8 步；普通同步 33 行→225 点，到第 32 步。记录见 [离线验证摘要](references/MANUAL_OFFLINE_VALIDATION.txt)。

产物包括 xr 项目下的 `.venv`、`.build/vendor-snapshot`、`.build/manual-overlay` 和离线 trace，均不入 Git。xr 系统缺 `ensurepip`，通过独立 venv 和 pip wheel 完成依赖准备，没有安装系统包或改生产 Python。

**尚未部署或启用到运行中服务；没有真实 API 调用、ROS 控制服务调用、机器人启动/动作/回零，也没有重启容器。** 完整 ROS 接入、控制保持与中断、API 历史兼容性仍待后续验证。操作见 [MANUAL_SYNC.md](MANUAL_SYNC.md)。

## 尚未验证

### 后续：实机启动入口已准备

用户要求“直接上实机，给出运行指令”。新增 `tools/deploy_manual.py`（`--check`、`--install`、`--restore`）、`tools/run_manual_robot.sh`、`bright2/live_node.py` 和 `bright2/robot_session.py`。安装命令会备份并替换节点入口、加载独立 release、重启推理服务；运行命令验证活动节点的 overlay/PID/启动代次后隐藏读取密钥并启动交互会话。原 launcher 在退出时收到 SIGINT，执行 STOP/CLOSE，不回零。

实际执行 `python3 tools/deploy_manual.py --check` 成功：当前容器中真实导入了 overlay 的状态机，厂商启动器输出 `dry-run: config valid; no ROS services called`；API Key 输出为掩码。预检文件位于容器 `/opt/bright2/releases/`，但没有修改活动节点入口、重启服务、发起真实 API 推理或启动硬件。新增 4 项入口测试，完整测试共 28 项。实机命令见 [MANUAL_SYNC.md](MANUAL_SYNC.md)。

### 后续：持久配置与可配置执行步数

用户要求保存密钥、执行步数及 history，并明确配置与代码库同层。新增根目录 `config.example.json`，实际配置为 `config.local.json`（0600，Git 忽略）。默认按仓库路径读取，不依赖 cwd，不再每次询问密钥或参数；主机通过 stdin 给容器传递本轮私有快照，退出后删除临时文件。原 home 目录默认文件已迁移至根目录，不覆盖用户已有文件。

`execute_steps` 可配 1～32，默认 8；`prediction_steps` 仍校验 32。配置值贯穿原生参数、动作裁切、终端提示和完成统计。`use_history` 显式传入 API 配置；`--dry-run` 使用占位密钥。旧版活动节点会在启动硬件之前被拒绝，更新程序需安装一次；以后改 JSON 不需要安装或重启。

验证：完整 35 项测试通过（本地及 xr）；覆盖私有文件不覆盖、权限、密钥不输出/不经 argv、临时副本清理、history=false、6 步端到端及真实厂商 1/6/32 步插值。复验时发现 Unix socket 文件创建早于 listen 的短暂竞态，已加入有限连接重试及测试。当前容器真实导入和厂商默认配置 dry-run 通过。没有因本次配置开发重启服务或驱动机器人。

验证命令：`bash tools/run_manual_robot.sh --check-config`；`BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" .venv/bin/python -m unittest discover -s tests -q`；`python3 tools/deploy_manual.py --check`。配置/API/实机验证仍分开：上述结果不证明真实 Key、云端历史或机械动作效果。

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
