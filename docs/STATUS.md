# 当前状态

更新日期：2026-11-29。当前副本 `/home/xr/code/harness`。

## 同帧白骰定位的 SAM 3 客户端解释器修正

`case3-4ae67d66c212537b9b3bd777fe926e55` 首轮已成功读出 5 点，但随后两次分割客户端调用
均以非零退出码结束，尚未进入盖回规划。原代码只记录“分割失败”，未保存客户端 stderr。
检查启动配置和依赖目录发现，网页将 harness 虚拟环境放在 PATH 前端，该环境没有 Pillow，
而 `/usr/bin/python3` 的系统包中有 PIL；新增 SAM 3 调用使用了受 PATH 影响的 `python3`。
现固定使用 `/usr/bin/python3`，复用客户端已有的私有 NumPy 依赖加载方式。
每次调用保存 `cover-die-<提示词标签>.client.json` 的命令、退出码、stdout 和 stderr，
失败消息带客户端最后一行错误。未重跑历史图片、回测或发送真机动作。

## Case 3–6 盖回采用本轮读点图中的白骰位置

读点帧通过现有 PoseBridge RGB-D 采集器保存 RGB、配对深度和内外参；读点服务、
Codex 兜底和后续位置识别共用该 RGB。位置识别复用现有 SAM 3 客户端，先 `white dice`，
失败后同帧 `dice`；可用时用已计分的读点框作提示，结合掩码内同帧深度计算三维位置。
不新拍位置识别图片，不增加置信度或位移阈值。

Case 3/4、Case 5 快速模式后续轮及网页/独立 Case 6 的持盅盖回，以新白骰位置调整杯口
X/Y，保留原盖放高度、杯轴方向与自由绕轴规划。Case 5 侧放后重新抓盅的罩骰也使用
同一读点帧里的白骰位置，骰盅仍按原流程连续观测后选臂重抓。停投规则不变。
原图、深度、掩码、定位提示词尝试及盖回目标写入本轮记录。
未新增防御性阈值，未运行测试、回测、语法检查、静态校验、服务探测或真机动作。

## Case 5 放盅允许绕杯轴旋转

`case5.seat_cup` 沿用桌面平面和杯沿几何计算落盅高度，保持当前杯心 X/Y，
通过 `motion.plan_replace_cup(target_cup_center_base_m=...)` 复用现有自由杯轴逆解。
目标约束杯心位置和当前杯轴方向，绕杯轴角度由逆解选择；只给厂商规划器一个放盅目标，
替换原先固定完整 TCP 朝向的直线下降。普通模式每轮及快速模式首轮的侧放共用此实现，
调用 `seat_cup` 的原有收尾分支也使用同一逻辑。

沿用共享逆解现有关节权重，不新增限位代价、防御性阈值或起点修正；松爪后的撤离与复位沿用原流程。
未运行测试、回测、语法检查、静态校验、服务探测或真机动作。下一次启动 Case 5 自动加载。

## Case 5 可选快速模式

评测界面选择 Case 5 后显示“快速模式（仅首轮放盅重抓）”，默认关闭。
`POST /api/case-start` 将布尔值 `fast_mode` 传入启动器，开启时使用 `--fast-mode`；
`run.json` 与容器 `job.json` 保存模式。普通模式沿用原流程。

快速模式首轮继续执行侧放、单臂复位、等待 5 秒、Pos3R 骰盅稳定检测及重新选臂抓取，
随后完整移中、侧向重抓并摇第二轮。从第二轮起复用 Case 3 的掀盖、读点和持盅盖回，
默认侧倾 45°，继续时直接摇骰，不再放盅、等待稳定、重新抓取或重复移中。
累计超过 7 时保持开盅姿态，沿用 Case 5 的结束规则。
未新增防御性阈值，未运行测试、回测、语法检查、静态校验或真机动作。

## 摇骰移中改为抬升后等高水平移动

公共移中规划从当前 TCP 位姿上抬 4 mm（`CENTER_LIFT_M=0.004`）后，仅改变 X/Y，整个平移段的目标保持
同一 base_link Z 高度和当前朝向，不再加入桌面坡度乘水平位移的 Z 补偿。
`transfer_height_policy=constant_base_z` 记录该策略。Case 2–6 共用此实现，
目标仍为中轴线上、双臂基座连线前方 500 mm；共享阶段 03 的移中同样使用等高平移。
到达后的独立落盅仍按原桌面几何计算，随后继续松爪、重抓和摇骰。侧向重抓后的摇骰前抬升仍为 5 mm（`SHAKE_LIFT_M=0.005`）。
未新增防御性阈值，未运行测试、回测、语法检查、静态校验、服务探测或真机动作。

## Case 2–6 摇骰移中目标统一为前方 500 mm

将 0.500 m 默认值集中到公共入口 `case2.shake_covered_die`，移除 Case 3 专用距离和
按任务名称选择距离的分支。Case 2、3、4、5 及旧 Case 6 命令行入口均复用此入口；
网页 Case 6 继续运行 Case 3。Case 5 在干扰后重新抓盅时，也移到同一摇骰位置。
杯口中心目标为双臂中轴线上、距双臂基座连线向前 500 mm，到达后的落盅高度计算及摇骰动作沿用
现有实现。Case 1 没有摇骰步骤。未新增防御性阈值，未运行测试、回测、语法检查、
静态校验、服务探测或真机动作。新启动的 Case 自动加载更新。

## 网页 Case 6 直接复用 Case 3 入口

评测页面保留 Case 6 场景选项，但启动请求改为 `task: "case3"`，直接运行
`ZYT_Cases/case3.py`，使用 Case 3 的动作、计分、500 mm 移中目标及终局归还流程。
页面待启动状态也按该执行任务处理；Case 3/6 共用流程说明，超过 7 后放回骰盅并报总分。
运行编号、状态、日志和恢复记录均按 Case 3 保存，不增加独立 Case 6 执行分支。
旧 `case6.py` 命令行入口和历史回放保留。本次只改静态网页和文档，刷新页面加载，
无需重启服务。未运行测试、回测、语法检查、服务探测或真机任务。

## Case 3 移中终点固定在基座连线前方 500 mm

Case 3 初次罩骰、自然落桌并原位夹紧后，移中终点同时指定横向与前后位置。
杯口中心的水平目标为“双臂安装基座连线中点 + 机器人前方单位向量 × 0.500 m”，
即位于双臂中轴线上，距基座连线的水平垂直距离为 500 mm。到达后的落盅高度仍沿用桌面平面与
当前抓握关系，移中按抬起 4 mm、等高水平拖动、落桌、侧向重抓和摇骰的顺序执行。

共享 `motion.plan_center_cup` 提供可选 `forward_distance_m`；Case 2–6 现通过公共摇骰入口
统一传 0.500。正常流程及恢复到移中阶段使用同一入口。
计划记录具体杯口水平目标、前向方向和距离；终端及网页显示 500 mm 目标。
500 mm 是动作目标，不作数值验收。未新增防御性阈值，未运行测试、回测、语法检查、
静态校验、服务探测或真机动作。

## Case 1–6 开局观测前上抬双臂

已将 `/home/xr/workspace/go_home/go_up_home.py` 复制到 `tools/go_up_home.py`。
各 Case 的共享 `prepare_task_mode` 在停止外部控制、切换空闲模式后，调用脚本的
`move_arms_up`，把双臂 TCP 移到各自原 Home 正上方 0.30 m，保持 Home 朝向，
之后才自动选臂和拍照定位。五个实际容器打包入口都携带该脚本，覆盖 Case 1–6、
网页入口和 Case 4 独立倒扣入口。Case 4 倒扣前及挑战重新观测前分别执行。

调用复用 Case 当前 ROS 控制会话，串行完成后回到空闲模式，并根据移动后的反馈
更新非活动臂保持姿态。原脚本的独立命令行入口保留，支持 `ZYT_HARNESS_ROOT`。
恢复、续读入口以及任务中持盅读点不重复开局动作；上抬记录写入 `case-up-home.json`。
动作目标和已有到位免重复逻辑沿用原脚本；移植时将执行后的到位阈值等待改为记录实测
误差，按控制器完成回执继续，以遵守 AGENTS.md。没有新增防御性数值门槛。
本次只复制、适配和接入源码，未运行测试、回测、语法检查、静态校验或真机动作。

## Case 1 展示后直接返回并同时摆正

取消展示后的原地归正及返回前再次上抬 0.10 m。展示结束后直接使用
`motion.plan_replace_cup(target_position_base_m=...)`，将返回初始杯位上方与恢复
展示前朝向合并为一次厂商规划。目标 TCP 高度采用展示结束时的当前高度，水平目标
由初始杯心和落桌后抓握关系计算；到达后按实测朝向计算放盅位置，再下放、释放、
空手撤离和回零。段内路径仍由厂商决定。

展示后的 `--resume-from` 使用同一返回方式；展示前中断仍保留原有抬起再返回。
结果将返回抬升记为 skipped，朝向恢复记为 completed_during_return。
共享返回函数及恢复能力的默认行为保留，Case 3/6 不启用此次合并返回。
未新增防御性阈值，未运行测试、回测、语法检查、静态校验、服务探测或真机动作。

## Case 1 自由杯轴逆解与三个关键目标

此前运行 `case1-adaaf104d031e921d658a8a253d5946f` 的罩骰被拆成 53 个原生小段，
每段末端速度归零，执行耗时 37.254 秒。Case 1 现在只给出抬起、骰子上方、罩骰
三个关键目标，每个目标调用一次厂商规划，不再按 1 cm／4° 插点。
展示后的返回摆正、下降及撤离也各自使用一次原生规划，正常与展示后恢复入口一致。
段内沿用厂商生成的路径和速度，不承诺严格直线或全程固定杯轴。

罩骰采用 `orientation_policy=free_cup_axis`：本地逆解只拟合杯口中心位置及杯轴方向，
释放绕杯轴旋转，不再预先按距离指定水平朝向。抬起点保持原杯轴方向，其余两点对齐
桌面法向；杯口位置通过当前 TCP 与骰盅的抓握变换计算。逆解使用当前姿态和范围中点
两个初值，先用关节运动代价偏好较近姿态，再只拟合任务误差，按任务误差与运动量排序。
按用户追加要求，J4 平方位移代价为 1.5，其余为 1.0；不锁定 J4，也不增加转角门槛。

`--lift-height-m` 默认 0.10 m，用于罩骰抬起、展示和放盅后的空手撤离。松爪自然落桌、重抓、
展示和放回原位的步骤继续使用。计划及结果记录任务目标、选定 TCP 位姿、段数和关节权重。
其它 Case 的共享接口默认行为保留；`interpolate_cartesian=false` 仅由 Case 1 返回显式启用。

未新增防御性阈值，未运行测试、回测、语法检查、静态校验、服务探测或真机动作。
新启动的 Case 1 自动打包更新后的代码。

## Case 1 J4 大幅转动的运行记录

运行 `case1-7e85fd443cc9a72a88f1870c0ce5b0e6` 的罩骰计划使用 `face_die`，
搬运 0.3306 m 时要求相对初始方位转 -130.81°。J4 计划从 -81.25° 到 +69.61°，
净变化 150.87°，轨迹点累计转动 162.23°；J3 从 -47.43° 到 -100.29°。
执行回执的 J4 最大控制器跟踪误差约 0.98°，末端杯口距骰子中心约 27.0 mm。
大幅转动来自朝向目标及逆解选择，控制器按该计划执行。

此前增加的可选 `motion_preference=minimize_joint4` 接口仍保留。Case 1 当前使用
自由杯轴逆解及较轻的 J4 代价 1.5，而不是该旧选项的固定代价 4。

此次只读取既有运行记录并修改代码；没有运行离线求解回放、测试、语法检查、
服务探测或真机动作，没有新增防御性阈值。当前三段路径与朝向配置尚未实机运行。

## Case 1 罩骰后自然落桌、重抓并揭盅展示

Case 1 罩骰后复用阶段 5 的松爪、等待 0.5 秒与原位闭爪，再复用 Case 2/3 的抬盅展示：
默认同步抬高 0.10 m、侧移 0.10 m、侧倾 45°，不读取点数。展示完成后直接移回初始杯位
上方并同时摆正，再下放、松爪撤离并回零。

共享 `motion.plan_replace_cup` 新增可选 `restore_position`，默认 true 保留已有盖回行为；
Case 1 现使用 target_position_base_m 合并返回与摆正。初始杯心及二次夹持关系写入本次运行的
`case1-return.json`；返回及恢复入口使用该记录，避免落桌后的抓握变化影响原位目标。
自然落桌仍是基于桌面平面的几何假设，不宣称实测接触或抓牢。

此次未新增防御性阈值，未运行测试、回测、语法检查、静态校验、服务探测或真机动作。
新启动的 Case 1 自动打包新代码，无需重启观测台。

## 侧向重抓改为抬高、单臂回零后重新进近

松爪后取消原来的侧退和绕杯弧线。保持当前朝向竖直抬高，TCP 目标为当前高度与估计封闭杯底最高点两者较高值加 60 mm；随后仅操作臂六轴回零，再到旧流程旋转终点的侧向预抓位，沿原进近线抵达抓位。回零和远距离转移沿用厂商阶段速度及原生关节规划，不调用整机复位。

抓握朝向优先平行中轴线，完整路径不可用时尝试较偏的方位，不设角度拒绝门槛。四段都在执行前规划，计划记录各段时间、目标及候选失败原因。网页 Case 动作提示、阶段 03 日志和能力说明同步更新；Case 2、3、5、6 的共享摇骰过程采用相同逻辑。

本次未新增防御性阈值，未运行测试、回放、语法检查、静态校验、服务探测或真机动作。新启动的阶段或 Case 会打包新代码。

## 阶段 5 罩骰后松爪自然落桌，再原位闭爪

阶段 5 仍先重新定位白底黑点骰子并罩住新位置。罩骰轨迹完成后张开同侧夹爪，张爪斜坡结束后等待 0.5 秒，让骰盅自然落桌，再原位闭爪。机械臂在此期间不另发运动轨迹，等待循环继续处理 ROS 反馈和中断。张爪反馈只记录，二次闭爪复用已有的命令完成语义。

二次闭爪建立新的持盅身份，白骰与桌面记录在全部步骤完成及正常退出后关联本次 `-close`。夹持几何使用本次桌面平面和 TCP 反馈，按杯沿自然贴桌且平行的假设更新；结果注明 `assumed_table_support`、`support_verified=false`，不声称实测接触或抓牢。旧罩骰反馈保留为松爪前的反馈。

未新增防御性阈值，未运行测试、语法检查、服务探测或真机动作。下次启动阶段 05 加载新流程，无需重启观测台；网页事件名称已更新。改动前文件备份在 `.build/stage05-settle-20261128-233431/`。

## 阶段 3 摇动幅度小幅增大

按用户要求，将左右臂共用的 J1 振幅由 ±3° 调为 ±4°，J5 由 ±5° 调为 ±6°。默认请求仍为 1.3 Hz、3 周期，沿用厂商限位和既有重定时。阶段日志从计划的 `amplitudes_deg` 读取数值，后续修改振幅无需同步改日志文字。重抓候选的行程诊断继续复用同一个振幅定义。

此次仅修改参数、日志和说明，未新增防御性阈值，未运行测试、语法检查、服务探测或真机动作。新启动的阶段 03 会打包新参数，不需要重启观测台。

## 阶段 04/05 拆分与白骰新定位

阶段 04 保持原有同步抬升、侧移和侧倾，拍照读点后结束并保留夹持，不自动返回。独立阶段 `state/05_replace_cup.sh` 在每次运行时重新请求 `white_die`（白底黑点骰子），红底白字骰子为干扰项。它使用本次新坐标和新测桌面，复用阶段 2 的 `motion.plan_cover` 规划并罩住骰子，不使用提盅前的 TCP 位姿或旧骰子位置。

阶段 04 执行抬盅时清除旧白骰与罩骰桌面记录。阶段 05 在罩骰完成且退出空闲后更新同次抓取下的白骰和桌面记录；定位失败不回退旧坐标。终端选臂、自动化入口、调试限速、观测台按钮与回放标签均接入阶段 05，旧运行的完成标签继续可读。

本次没有新增防御性阈值，未改动运动内核的几何、误差或厂商限位判据。按用户要求未运行测试，也未执行语法检查、服务探测或真机动作。观测台源码已更新，未重启常驻观测服务。此前工作树改动保留，改动前文件备份在 `.build/stage04-05-split-20261128-225237/`。


## 罩骰、重抓与摇动的反馈记录

封闭杯底高度、移中和侧抓的开度、候选摇动行程、共用路点逆解残差与原生轨迹首末点误差都写入计划或执行记录。阶段 2–4 使用控制器结果结束手臂轨迹，保存关节跟踪和终点误差。左右夹爪反馈年龄也只记录。右臂操作 `shake-de9360e4beca98812a913bf679a27758` 完成抬升后，旧版的 0.3 s 夹爪时效检查拒绝了最后的摇动。新代码已做静态核对，此轮未运行离线测试或驱动机械臂。[阈值清单](development/MOTION_THRESHOLDS.md)

## 摇动路径、关节和夹爪的偏差记录

阶段 3 双轴扫掠及左臂延时补偿、独立 J5 摇腕的扫掠均记录原生规划路径与命令的偏差。通用原生轨迹记录未命令关节的位置及导数偏差，发送时这些关节保持起始角。计划摘要保存规划偏差，执行记录保存起点复采、夹爪开度及摇动期间非活动关节的漂移。

摇动轨迹由控制器报告执行结果。实测周期和回位情况单独保存在反馈字段 `cycles_and_return_observed`，连同各轴实测值和漂移峰值供复查。本次仅作静态源码核查。

## 阶段 3 双轴摇动的非活动关节规划偏差

右臂操作 `shake-5110648cab6e42678e6c845fab7bbbcf` 在重抓、抬升完成后由厂商扫掠路径的非活动关节偏差触发拒绝。移除了双轴扫掠和延时补偿子段中按 10⁻⁶ rad 拒绝规划的两处判定。实际控制轨迹由起始关节角和 J1/J5 波形生成，其他关节的目标取起始角。

源码审查还发现，独立 J5 摇腕与通用原生轨迹整形各有类似的位置偏差门限；通用整形同时检查速度和加速度。双轴扫掠还有活动轴同步路径和端点门限，摇动执行及结束验收还检查非活动关节实测漂移。数值及生效环节见[运动与感知阈值](development/MOTION_THRESHOLDS.md)。此次仅检查源码，未运行离线测试或实机动作。

## 阶段 2、3 移除任务几何与摇动反馈阈值

阶段 2 取消桌面点数、内点数与占比、扇区覆盖、坡度及白骰相对高度验收。罩骰记录路点间最大偏差、杯口对骰水平偏差与杯沿高度。阶段 3 每个非空网格均参与高度统计；起点没有可见网格时沿用已存桌面。移中、落盅、侧抓和摇动各入口取消对应的杯沿、松爪高度、绕行半径、J1 倾角和实测同步差判定。摇动计划与执行记录杯沿高度，反馈报告实测两轴最大和均方根同步差。全新桌面拟合需要能确定平面的深度位置；原有厂商限位、杯底扫掠、夹爪及周期返回检查各自独立。

使用右臂罩骰存档 `cover-3ffe8d97110046a089a4b971703874c4` 的模型、标定和计划关节终点复算，杯沿高度为 7.0 mm。以该平面构造单点与空采样，分别得到 1 mm 修正量及无修正量。此前启动的带厂商快照离线回归共 264 项通过，日志为 `.build/threshold-removal-full.log`。本次修改未执行实机动作。后续改动按根目录 `AGENTS.md` 的项目约定执行。

## 观测台历史回放与抓取求解可视化

观测台可从“阶段记录”打开成功、拒绝和失败的运行，按事件或进度播放。阶段 1 依次显示白骰定位、骰盅定位、抓取请求、求解器实际尝试的各组进近和闭爪位姿、选定解、通过规划的进近与终点以及执行反馈。两次定位分别保存。阶段 2 继续读取阶段 1 交接的白骰。新阶段记录 `events.jsonl`，只读 ROS 订阅将实测关节帧写入同一运行目录的 `joints.jsonl`。旧记录根据存档重建可用事件，规划轨迹预演在页面上单独标注。没有存档的旧候选无法恢复。

在启用 WebGL 的 Firefox 中使用主机服务回放右臂 `grasp-16e5df703e1146eeb58abd3149e81ca8`。该次记录有 31 个时间线事件、16 次候选尝试及 103 帧实测关节反馈。第 10 次候选可行，最终选定绕杯轴 +25.81° 的方位。检查了候选未通过、可行、选定和规划完成四个事件的 3D 画面，以及两次定位的先后、暂停、跳步、历史规划预演、被拒阶段的原因和返回实时视图。验证仅读取运行记录和 ROS 反馈。浏览器日志为 `.build/dashboard-replay-browser.log`。

带厂商快照运行 `TMPDIR="$PWD/.build" PYTHONDONTWRITEBYTECODE=1 PYTHONPATH="$PWD/src" BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" .venv/bin/python -m unittest discover -s tests -v`，262 项通过，无跳过。日志为 `.build/dashboard-replay-tests.log`。目录布局和能力目录同步检查通过。

## 罩骰路点取消朝向残差拒绝条件

共用笛卡尔逆解 `solve_pose` 继续优化位置和朝向，接受解时检查 0.3 mm 的位置误差，取消原 0.3° 朝向误差上限。阶段 1 径向抓取候选、固定朝向直线路径、阶段 2 罩住几何和控制器限位各有独立判据。[按阶段查看运动与感知阈值](development/MOTION_THRESHOLDS.md)。

离线复算采用右臂操作 `cover-53adaad6dade4fb0a4554bd16ad74fc6` 的 URDF 和关节限位、`grasp-2f852f3f18064a22ac284a3a21e5fafd` 的计划抓取终点与白骰位置，并借用 `cover-e9e5783a86794d96bd11690b2eadc965` 的桌面平面。模拟厂商轨迹通过全部 20 个路点及罩住终点检查，最大 TCP 位置残差 0.025 mm，朝向残差 1.78°，J4 终点约 −89.95°。没有本次失败现场的平面和失败路点，未执行真机动作。

回归用例在改动前以原 IK 错误失败，修改后允许朝向残差约 0.8° 的解，仍拒绝位置残差 1 mm 的解。主机带厂商快照运行 `TMPDIR="$PWD/.build" PYTHONDONTWRITEBYTECODE=1 PYTHONPATH="$PWD/src" BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" .venv/bin/python -m unittest discover -s tests -v`，最终全量 262 项通过，无跳过，日志为 `.build/cartesian-final.q9opVVXK.log`。代码图谱已按当前工作区重建。

## 阶段 1 完成白骰和骰盅定位

阶段 1 在张爪前依次定位白骰和骰盅。闭爪命令完成且阶段正常退出至空闲后，将白骰坐标、坐标系、观测 ID 和标定 ID 保存到本次持盅记录。阶段 2 从同一持盅臂与同一次闭爪记录中读取白骰位置，用当前深度点云估计局部桌面。两阶段之间白骰须保持原位。历史持盅记录缺少白骰位置时，阶段 2 在罩骰规划前结束。摇动后的点数由阶段 4 揭盅拍照读取。

主机带厂商快照运行 `TMPDIR="$PWD/.build" PYTHONDONTWRITEBYTECODE=1 PYTHONPATH="$PWD/src" BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" .venv/bin/python -m unittest discover -s tests -v`，259 项通过，无跳过。日志为 `.build/stage1-perception.QqQD7Ajq.log`。模拟控制器验证了两次定位先于张爪、两阶段经持盅记录传递坐标、定位或退出至空闲失败以及抓取记录或标定变化时的行为。目录布局、能力文档及两个入口的 Shell 语法检查通过。此次验证仅使用离线测试，未执行真机动作。

## 阶段 3 桌面深度一致性改为诊断

右臂操作 `shake-d1b5bea7bd974df7931b01f3e90dab41` 在移盅规划时报告高度差中位数 −2.0 mm、27 个网格中 6 个在 ±3 mm 内。移除了起点和沿途采样按中位数绝对值或吻合比例拒绝规划的条件。规划摘要 `table_height_samples` 记录各处的高度差与网格计数，有罩骰记录时继续使用起点的中位数估计桌面高度修正量。

离线合成同样的 6/27 网格和 −2.0 mm 中位数，修改前复现原报错。结合上一次右臂罩骰记录 `cover-e9e5783a86794d96bd11690b2eadc965` 的关节目标、URDF 与标定，在模拟规划器中调用 `motion.plan_center_cup` 返回 `planned`。失败时的原始点云未保存。主机带厂商快照运行 `TMPDIR="$PWD/.build" PYTHONPATH="$PWD/src" BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" .venv/bin/python -m unittest discover -s tests -v`，258 项通过，无跳过。日志为 `.build/table-height-regression.aFk8X32b.log`。未执行真机动作。

## 阶段 3 沿桌面移盅、侧向重抓后摇动

阶段 3 从双臂安装基座计算前向中线，用当前持盅臂沿实测桌面横移并落盅。松爪后从原侧退出，在杯身外转向并侧向进近，重抓后竖直提升 7 mm，再执行 J1 ±3°、J5 ±5° 三周期。规划优先选择桌面正前方，在候选抓握方位中计算侧退、进近和抬升姿态，并记录摇动关节余量。中线位置和抓握方位无专设验收阈值。J5 转轴相对竖直的倾角仅记录在双关节摇动计划中。杯沿高度来自实测深度平面和关节反馈的估计。

离线回归使用 `TMPDIR="$PWD/.build" PYTHONPATH="$PWD/src" BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" .venv/bin/python -m unittest discover -s tests -v`，257 项通过，无跳过。日志为 `.build/shake-center-final.Vo8L6nQi.log`。覆盖 5.42° 的 J5 转轴、两臂的中线与侧向重抓、全闭空爪以及各步失败后的顺序。目录布局、生成能力目录及 Shell 语法检查通过。

使用已保存的 `cover-26ac65e0309346268e86120a4d7d530d` 和 `cover-c8e3bb55257245c1974572c72149cb41` 两份左臂罩骰记录复算，采用各自的 URDF、目标关节角、TCP 和厂商限位。按记录中的平面生成模拟深度点，使用模拟规划器和反馈走完阶段。杯口分别横移 55.8 mm 和 6.2 mm 到中线，侧抓方位与正前方分别相差 3.9° 和 9.8°，两次均完成模拟三周期。实物桌面支撑、骰子随盅平移及实际夹持效果尚待现场验证，本次没有执行真机动作。

## 阶段 1 使用骰盅位姿原点

阶段 1 将所选臂 neutral 下骰盅完整位姿矩阵的平移送入径向抓取规划，杯口方向取同一矩阵的 +Z。从原点前 10 mm 沿进近方向移动到原点后 20 mm，再闭爪。只有杯身中心的观测会在张爪前结束。阶段 2 和 3 根据本次持盅记录中的原点偏移和 20 mm 深入量换算杯沿，历史记录沿用杯身中心坐标关系。

用已保存的左臂记录 `grasp-0aa09ce3df6a4144bd54fcd1fd05bf93` 离线检查两臂的阶段输入，抓取基准均沿杯轴向杯底移动 41.5 mm。使用当时的 URDF、TCP 标定和左臂起始关节值求解，两端沿进近方向分别为 −10.00 mm 和 +20.00 mm。主机执行 `PYTHONPATH="$PWD/src" BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" .venv/bin/python -m unittest discover -s tests -v`，253 项通过，日志 `.build/grasp-origin-final.nyxphBJ1.log`。布局及能力文档检查通过。此次只做离线验证，实物夹持效果待现场验证。

## 罩骰桌面交接与局部遮挡

阶段 2 在罩骰执行并退出至空闲后，把测得的平面、白骰位置、标定 ID、罩骰操作和闭爪请求身份存入当前持盅记录。阶段 3 仅在同次抓取、同臂、同标定且仍在罩骰位置附近时利用它。用当前深度点云的有效网格与原平面比较，允许视野局部缺失。高度不一致或有效区域不足会结束规划。起点、轨迹扫掠及执行反馈均使用原高度和当前实测高度两者中更严格的杯沿间隙。没有匹配的记录时保留完整桌面拟合。调试限速与阶段 1 抓取策略沿用原有设置。

用左臂罩骰记录 `cover-c8e3bb55257245c1974572c72149cb41` 中的平面核对一次只读获取的新头部点云，全图 149/160 个有效网格吻合，高度差中位数 −0.54 mm。对同一帧遮去一半，旧拟合报“桌面深度点未覆盖目标周围”，新方法 68/76 个有效网格吻合，高度差 −0.51 mm。这是人为遮挡复测；先前失败时的原始点云未保存。本次没有运行实机罩骰或摇盅。

主机使用厂商快照运行 `PYTHONPATH="$PWD/src" BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" .venv/bin/python -m unittest discover -s tests -v`，253 项通过，日志 `.build/stage-cover-table-tests.M70wUZV8.log`。覆盖旧记录、持盅身份和标定变化、阶段 2 失败和退出失败、单侧可见、桌面抬高或降低、深度点不足、双高度间隙及完整拟合路径。目录布局及能力文档检查通过。

## 前台阶段调试限速与右夹爪接续

阶段 0–4 支持 `--debug`，可在原交互或自动化命令后追加。本次选择传入容器、记录在本次 run.json。调试模式按轨迹类型应用 harness 原有速度、加速度上限，同时检查厂商限制。阶段 2 采用直线段标准 10 mm/s、0.08 rad/s，阶段 3 的 J1/J5 波形按通用手臂调试预算放慢，保留幅度、周期数和左臂 28 ms 补偿。默认运行保持厂商速度策略。

操作 cover-544ca2d2f95245b29463388e53358d18 的定位成功，规划在持盅夹爪控制器检查处被拒绝。之前同侧阶段 1 的闭爪反馈为 0.567826 rad，返回 close_not_fully_reached，闭爪请求已完成。新流程在只读规划和执行前核对持物臂、闭爪反馈、当前开度及控制器可用性。进入运动模式后若需要恢复，只为所选夹爪恢复原闭爪目标。恢复失败或开度变化超出已有容差时不会发送手臂轨迹。兼容旧的 held-arm.json。阶段 1 动作与抓取判定保持原样。

主机使用厂商快照运行 `PYTHONPATH="$PWD/src" BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" .venv/bin/python -m unittest discover -s tests -v`，249 项通过，日志 `.build/stage-debug-hold-tests.ajhTheVY.log`。覆盖交互及自动化 debug 参数、厂商与调试速度约束、旧闭爪记录、只读规划、恢复成功后才执行和恢复失败停止，另外核对了真实右爪闭爪记录。此次只读查询了 ROS 状态，未发运动、切换控制器或重发闭爪命令。

## 阶段 2 罩骰、阶段 3 双关节摇盅和阶段速度来源

阶段 2 在新白骰定位后读取头部深度点云，并把骰子旁的局部桌面转换至 base_link。先竖直抬离桌面，再用抛物线移盅、归正，最后竖直落罩。几何使用阶段 1 的 20 mm 深入量和标定 TCP。按模型设置目标杯沿离桌 7 mm。

阶段 3 的 J1/J5 波形、延时补偿、同向扫掠和反馈算法取自上游 ad80190，仅在当前持盅臂执行。使用厂商关节速度和加速度上限。左臂复用上游左臂空手标定的 28 ms 补偿，右臂零补偿。夹爪反馈和模型杯沿间隙在执行中采样。阶段 0–4 的原生规划读取厂商配置的默认倍率，取消 harness 附加的 TCP、关节速度和加速度预算以及由此产生的额外时间缩放、时长拒绝。独立 tools/dev 实验保留原先行为。

主机带厂商快照运行 `PYTHONPATH="$PWD/src" BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" .venv/bin/python -m unittest discover -s tests -v`，243 项通过，日志 `.build/stage-cover-shake-tests.oWsDzq5y.log`。两个阶段入口的 shell 语法、帮助、目录布局和生成文档均通过检查。

使用已保存的左臂抓取计划 grasp-664ecbb3d6744681a08b5439a86fac10、对应 URDF、历史白骰坐标和一次新读取的桌面点云离线复算。白骰位置的估计桌面高 0.7465 m，抛物线路点均取得连续逆解。终点 J5 轴相对竖直约 3.43°。该姿态的三周期轨迹采样得到巡航 1.3 Hz，预测杯沿间隙约 5.1–8.8 mm。实际持物、晃动同步、杯沿间隙与骰子翻滚仍待现场验证。本次只读访问相机，没有发出运动、模式或夹爪指令。

## 阶段 1 深入 20 mm

进近点在杯心前 10 mm，闭爪目标在杯心后 20 mm，末段直线长 30 mm。阶段终端按本次计划显示深入距离。控制器成功后直接闭爪。对保存的 `grasp-d1aa2736db9f41efaea26c3fbdd7aa70` 使用当时的左臂起始关节反馈、URDF 和定位离线复算，两端沿进近方向分别为 −10.00 mm 和 +20.00 mm。主机带厂商快照运行 `python -m unittest discover -s tests -v`，236 项通过，日志 `.build/stage1-depth20.clBbNnsp.log`。本次未执行实机运动。

## 阶段 1 深入后的闭爪时机

深入杯心后 10 mm 的轨迹以 ROS 2 FollowJointTrajectory 动作成功为完成条件，随后阶段 1 执行闭爪。harness 省去了该计划原有的 2 mm / 0.75° 到位复核和动作成功后的关节终点轮询。控制器拒绝、中止、取消或超时仍会阻止闭爪。执行结果中的 `feedback.completion_source` 为 `trajectory_controller`。

主机带厂商快照运行 `python -m unittest discover -s tests -v`，236 项通过，日志 `.build/stage1-controller-completion.jOSLPz8g.log`。模拟测试覆盖控制器成功时存在残余误差、失败处理与阶段闭爪顺序，目录与能力文档检查通过。本次未执行实机运动。

## 阶段 1 基座方向与深入抓取

阶段 1 使用所选臂安装基座原点到杯身中心的三维连线，优先求其在杯轴垂直面上的投影方向。中心前 10 mm 和中心后 10 mm 需要在同一夹爪朝向下同时可达。备选方位联合优化两端关节角和角度，以与原连线的三维夹角排序。两段轨迹在执行前完成规划，末段按直线检查，2 mm 终点反馈通过后才闭爪；终端显示夹角和绕轴偏转。直接调用旧的零偏移接口仍按原输入处理。

主机使用保存的左臂抓杯记录 `grasp-d9c9da25f7924ce0b9460f03b00c2d7d`、对应 URDF 和标定进行离线复算。偏转 −40.46°、与基座连线夹角 40.90°，进近点/闭爪点相对杯心为 −10/+10 mm。独立按 0.1° 扫描解析逆解，首个两端同时满足限位的采样为 −40.5°。模拟轨迹测试覆盖默认首选、搜索、两段轨迹、最终反馈及闭爪目标。带厂商快照运行 `python -m unittest discover -s tests -v`，235 项全部通过，日志 `.build/radial-insertion-tests.sjmDoEsy.log`。能力文档和目录检查通过。本次没有执行真机运动。

## 常驻三维观测台

机械臂主机的用户级服务 `harness-observer.service` 已启用，监听 `127.0.0.1:8894`。服务订阅关节状态、查询 URDF，前台阶段单向提供进度与目标。网页支持夹爪局部轴与指尖、骰盅与白骰观测、规划目标和按桌面坐标保存的结算矩形。当前配置未预设结算区。端口转发由操作者在 VS Code 中按需配置。详见 [DASHBOARD.md](DASHBOARD.md)。

主机带厂商快照离线回归 232 项通过，日志 `.build/observer-final.fuG9wbp6.log`。真实反馈下左右 TCP 与 harness 原有 FK 的矩阵最大元素差小于 3×10⁻¹⁶。只读观测到阶段 1 单臂目标和阶段 0 双臂回零目标；视觉刷新取得白骰深度点，骰盅未检出时保留并标注旧观测。浏览器使用真实接口快照验证了 WebGL 渲染、视角切换、结算区输入和窄屏布局；持久化与升降后桌面位置一致性在独立测试目录验证。

## 阶段 1 自动选择绕杯轴的抓取方位

`motion.plan_cup` 先求原方位的逆解，失败后联合优化绕杯口轴的角度与六个关节角。杯身中心、夹爪 +Z 与杯口轴的反向关系、位置与朝向容差保持原定义。终端显示所选角度。通过逆解后仍调用厂商轨迹规划。

使用 `grasp-d9c9da25f7924ce0b9460f03b00c2d7d` 保存的 URDF、标定和左臂观测，取标定快照的关节角作为初值，离线调用阶段使用的 `make_absolute_goal`。搜索选择 −43.70°，正运动学复核位置误差小于 0.001 mm、朝向误差 0.0026°。此次未执行真实轨迹或夹爪动作。带厂商快照运行 `python -m unittest discover -s tests -v` 全部 228 项通过，日志 `.build/cup-azimuth-regression.XkbCLevN.log`。能力文档和目录检查通过。

## 终端直接执行阶段（2026-11-28）

阶段 0、1、4 在容器内的同一个前台 ROS 主线程按 atomic 代码执行。主机端附着该进程、处理视觉服务及持物记录。每步的开始、耗时、反馈和原始错误写入 stderr，最终 JSON 写入 stdout。当前阶段流程无需 Codex。阶段 2、3 仍为占位，退出码 78。

去除了逐动作的管道请求和重复请求日志、空闲时反复求双臂正运动学、选臂时的重复夹爪接口探测、拍照的嵌套等待。只读操作省去运动接口预检，单独读取 robot.state 可以观察正在使用的控制模式。运动阶段仍校验空闲模式、反馈、关节限位、标定和轨迹可执行性。

机械臂主机带厂商快照的完整离线回归 226 项全部通过，日志 `.build/terminal-states.2UUzNPr4.log`。阶段 0、1、4 使用模拟反馈覆盖，目录、生成文档与 shell 语法检查通过。实际 `terminal-state-1795855507` 在 mode=6 读到 robot.state，executed=false；只读进程收到 SIGINT 后退出并清理容器临时目录。验证后无本 harness 的前台控制进程。未执行真机抓取、松爪、复位或抬升。

## 此前的前台阶段与只读验证

阶段 0、1、4 分别在一次前台进程内运行，结束后释放工作进程。阶段只接收操作 ID 与动作参数，后台 `session start` 已移除。原有会话只保留查询、停止、关闭入口。容器中的 `/tmp/bright2-aruco-reach.lock` 仍供原 BRIGHT2 使用。当前 harness 的运动阶段以抽象 Unix 套接字防止两个阶段同时写入，本副本的只读调用不占用它。原 BRIGHT2 与其他工具由操作者安排单方运动。旧的阶段记录见下文。

PoseBridge 定位和拍照使用通过帧名、尺寸、内参与畸变校验的最新静态 CameraInfo。图像与动态机器人反馈保留 80 ms 同步检查。离线回归使用本机虚拟环境及 `.build/vendor-snapshot` 运行 `python -m unittest discover -s tests -v`，225 项全部通过，日志 `.build/foreground-regression.OsOzeQMf.log`。目录、能力文档与 shell 语法检查通过。

实际主机只读验证的操作记录位于 `.build/stages/`。机器人状态 `verify-state-1795854474` 返回 observed。首次定位遇到 mode=6 的模式检查，随后 `verify-cup-1795854670` 在满足模式条件时取得骰盅定位，返回 observed、depth_verified=true 和 executed=false。此次验证未运行实际抓取、松爪、复位或抬升。Graphify 产物尚未重建。

## Harness 阶段 0 松爪复位

`state/00_release_and_home.sh` 在同一运动会话中张开所选夹爪，收到 `open_reached` 后通过 `motion.plan_home` 和 `motion.execute` 执行项目空载复位。阶段 0 与 1 共用选臂和会话参数处理。主机离线回归 222 项通过，无跳过，日志 `.build/stage0-tests.DLQ4hmps.log`。模拟测试覆盖正常顺序、张开未到位、各步失败及缺少执行参数；未执行实机松爪或回零。

## Harness 阶段 1 抓取入口

`bash state/01_grasp_cup.sh` 支持终端选臂和会话，非交互调用可显式传参。动作顺序为定位、张爪、规划、进近、闭合。闭合命令完成即结束，保留底层开度反馈，省去抓牢判定。详情见 [HARNESS.md](HARNESS.md)。

主机副本的完整离线回归通过 219 项，无跳过，日志 `.build/stage1-tests.IPGBxjc1.log`。模拟测试覆盖交互启动、两种闭合反馈、缺少抓取几何及控制状态未知。未启动真实控制会话或执行实机运动。

## Harness 四阶段目录重构

- 阶段入口位于 `state/`，动作模块位于 `atomic/` 下四个对应目录。阶段 1–3 保留占位并退出 78。阶段 4 复用直线轨迹、拍照和点数识别，接口见 [HARNESS.md](HARNESS.md)。
- 底层 Python 包迁至 `src/bright2/`。主机入口、容器打包、工具与架构测试已适配；复制的虚拟环境入口已指向 harness。标定文件留在 `calibration/`。
- 在 harness 副本中用本地厂商快照运行完整离线回归，216 项通过，无跳过。日志 `.build/harness-refactor-tests.AFF7XOW0.log`。阶段 4 的编排以模拟 CLI 验证；未进行实机运动验收。17 个底层接口仍可发现，工作区与临时容器包的源码和标定指纹一致。

## 杯中心／杯口轴抓取与整体归正（2026-11-28）

- `motion.plan_cup` 新增必填 `opening_direction`，与 `position_m` 同属所选 neutral；位置明确为杯身中心，零偏移。使用 base_link ±Z 定义世界上下，所选 arm_base_link 原点用于水平朝向。夹爪 link6 +Z 与杯口反向，侧躺向下抓，倾斜沿重力在杯轴垂直面的投影进近；正/反竖直 5° 范围内使用径向投影，正放反转 180°。没有增加业务控制门禁或改变厂商保护。
- 保留 TCP 固定旋转补偿、原 IK/轨迹/关节限制和通用 `motion.move_target`。返回抓取 `summary.move_target_input`，另给 `summary.upright_reference`（仅同 frame 四元数和杯口方向，无位置、未规划路径）；刚性归正数学变换在 `summary.ik`。不会自动闭爪、抬升或在原位翻转。
- PoseBridge 明确杯中心/杯口轴转换为 `cup_geometry_frames` 双臂点/方向；方向只乘旋转。保留杯底模型原点，缺字段不猜测；支持中心和轴齐全但无完整矩阵的 pose 响应。白骰行为不变。真实 Pose3R 新字段和运动尚未验收。
- 离线验证：带厂商快照完整回归 208 项通过、无跳过；随后补充拒绝布尔方向向量，相关 12 项通过。覆盖倒扣/正放/多方向侧躺/倾斜、202 个随机及极点姿态的刚性关系、TCP 补偿、双臂 neutral、旋转安装基座、点/方向换算、缺失/非法输入、抓取与归正输出契约。日志 `.build/cup-axis/full-local.log`、`geometry-final.log`；生成能力检查及目录检查通过。
- 已按修改前 SHA256 校验同步 17 个文件至真机主目录 `/home/xr/workspace/BRIGHT2`，备份 `.build/cup-axis/before-change.tar`，未覆盖其他修改。真机主机带厂商快照完整回归 **208 项通过、无跳过**（`.build/cup-axis/full-robot.log`）；生成目录、目录边界、`git diff --check`、describe 和 doctor 均通过。doctor `hardware_commands_sent=false`，容器 v00.13.16_bright。未创建控制会话、未调用真实 Pose3R 或原生规划服务、未发送机械臂/夹爪指令、未重启服务。本轮是源码同步和离线验证，实机抓取/归正未验收。旧 Graphify 已标记过期。
- 归正姿态只证明几何关系；可达性、持物空间和实际进近/归正路径须在执行时结合环境确定。5° 选向分界不保证跨界连续，不是实时追踪器。新会话加载同步源码；现有会话不会热更新。

## 白骰点数只读能力（2026-11-28）

- 新增 perception.recognize_dice。输入同一会话 observation.capture 的 observation_id，可选 include_annotated。通过机器人主机的 team-server SSH 向服务器 127.0.0.1:8093 发送原始 JPEG，返回白骰点数、像素框和图像时间戳，无法确认时保留 null。
- 同一 request_id 可查询和重放已保存的结果。以只读会话验证头部拍照、接口调用、标注图、请求查询和重放。2026-11-28 14:27:05（北京时间）的帧返回 [1]，服务端约 1.65 秒。测试会话正常关闭，control_changed=false、home_executed=false。
- 离线验证：BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" .venv/bin/python -m unittest discover -s tests -v，201 项通过，日志 .build/dice-recognition-tests.7atEgT.log。

## 固定相机改用 URDF 快照（2026-11-28）

- 默认源改为 `calibration/urdf-fixed.json`；Agent、PoseBridge 预览和独立工具均不再默认读取旧 ArUco 拟合文件。新脚本 `bash tools/calibration/update_urdf.sh` 只读运行中的 robot_description、joint_states、头部 CameraInfo，记录固定身体姿态并原子保存；失败保留旧文件，成功备份上一份到 `.build/urdf-calibration/`。无标记物、无 table 系，不要求双臂回零。
- 使用相机 RGB optical 链及两臂基座链计算 `inv(T_base_head) @ T_base_arm @ FK_arm(0)`；neutral 不是 arm base。身体活动关节自动从 URDF 祖先链收集，复用时保留 1 mm/0.2° 配置一致性检查；允许非 home 的固定身体姿态。URDF 指纹改变需更新。夹爪中心偏移仍使用厂商 `gripper_tcp.yaml`；URDF 无 TCP 中心 link，没有额外叠加零位偏置。
- 已按原文件 SHA256 校验同步 21 个代码/测试/文档文件至主目录，保留其他修改；原文件备份 `.build/urdf-calibration-update/before-change.tar`。源码与安装服务相互独立，未 install、未重启服务。旧拟合文件保留作历史证据，无默认回退。
- 实际运行更新成功：`.build/urdf-calibration/update-zxlwlfkm/result/`。lift=0.4000732421875 m，head yaw=-0.000213623046875 rad，pitch=0.239837646484375 rad；URDF SHA256 `b92f5f7ddb1df6f77f81225198b6e67ef4adda9b13362181f83c955ceb7779bc`。当前 calibration_id `699a5be88c20da9772c7a6e2224b3fd9ae540badb45ef0e8866fc56b5c7695df`。
- 本机离线和真机主机测试各 198 项通过、无跳过：`BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" .venv/bin/python -m unittest discover -s tests -v`；真机日志 `.build/urdf-calibration-update/full-robot.log`。新增光学轴/变换方向、neutral 非基座、两臂换算、任意固定身体姿态、关节移动不影响外参、失效检查、更新失败保留旧文件/成功备份回归。`generate_capabilities.py --check`、`check_layout.py`、`git diff --check`、list/describe/doctor 通过。
- 真机只读会话 `s-c72af4afa7e844279f8c93c5` 已确认 `calibration_source=robot_description` 及新 calibration_id。head→left→right→head 点换算闭环误差 1.32e-16 m（仅数值一致性）；日志 `.build/urdf-calibration-update/frames.json`。会话已关闭，`control_changed=false`、`home_executed=false`，双夹爪均无需停用。没有运动、夹爪指令、物体定位或物理精度验收；URDF 名义几何不等于重新测量后的精度。

## 骰盅规划策略独立与通用位姿接口（2026-11-28）

- 按用户确认方案将公开能力 motion.plan_target 改为 motion.plan_cup，旧名移除、无兼容别名。输入仍为显式 arm、对应 neutral frame、position_m、calibration_id，不再接收 orientation=auto/keep。
- 骰盅目标保持 xyz 零偏移。将目标转换到所选 left/right_arm_base_link 后，以 atan2(y,x) 确定 yaw；夹爪 +Z 对齐该基座 +Z，+X 指向基座到目标的 XY 投影。水平及 yaw 都在所选臂的实际基座系定义，不使用 neutral 原点、base_link 原点或当前 TCP 作航向起点；补偿 TCP 相对 link6 的旋转。基座投影距离小于 1 mm 明确拒绝，不回退其他姿态。
- cup 逆解保留关节限位/通用限位余量和轨迹规划检查，去掉原抓盅分支附带的 J5 摇动预留及转轴倾斜门限。独立键盘 auto 与腕部摇动功能不变。姿态仅约束终点，不保证进近全程水平或直线。
- motion.move_target 保持通用：必填 quaternion_xyzw，与 position_m 同属输入 neutral frame，表示 TCP 朝向；验证有限单位四元数，不再计算 auto/keep 或物体策略。plan_cup 的 summary.move_target_input 输出可直接用于该接口的明确位姿；可选 motion.execute(plan_id) 或 motion.move_target，择一执行。直接运动本身不要求先 plan_cup，也不增加骰子抓取策略。
- 已将 16 个变更文件按原始 SHA256 校验后同步至 /home/xr/workspace/BRIGHT2，保留其他未提交修改；备份 .build/cup-policy/before-change.tar。更新注册表生成目录、契约快照、API、架构、AGENTS 和 Case 1 参考。
- 真机验证：BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" .venv/bin/python -m unittest discover -s tests -v，194 项通过、无跳过，日志 .build/cup-policy/full-robot.log。新增双臂基座平移/倾斜、四象限、非零 neutral 原点、不同当前 TCP 不改变目标朝向、TCP 旋转补偿、无 J5 约束、退化 yaw 拒绝、旧名/旧参数拒绝以及 plan_cup→明确位姿→move_target 的契约回归。
- generate_capabilities.py --check、check_layout.py、git diff --check 和 list/describe/doctor 通过；doctor hardware_commands_sent=false，容器 v00.13.16_bright。本轮未建立控制会话、未执行定位/原生规划服务/运动/夹爪命令，未重启服务；实机运动与抓取未验收。新会话自动打包新源码，已有会话仍使用原打包版本，不自动重启。


## 直接末端运动最小原子能力（2026-11-28）

- 新增 `motion.move_target`，输入 arm/对应 neutral frame/position_m/calibration_id、可选 auto/keep 和 speed_m_s。单个授权请求内生成 TCP 位姿插值并执行，无 plan_id，不调用本地 IK 或 /trajectory_planning。默认 0.02 m/s，最大 0.05 m/s，五次时间律、最短弧旋转、TCP→link6 补偿；双侧 pose_cmd 配对发送，非目标臂保持，mode 6。到位后同一会话继续保持，独立 gripper.command 可闭合；普通轨迹运动切回 mode 29，stop 释放位姿流并 idle。
- 沿用会话授权、request_id 去重、串行、标定/帧检查及反馈到位判定；不添加任务阶段锁。没有离线可达性/环境碰撞路径规划，不宣称实际路径严格直线或抓取成功；grasp_confirmed=false。目标语义仍由 Codex 结合定位和图像判断。
- 同步上一轮用户要求的检查精简：Agent 身体/非活动臂微小漂移仅记入 hold_drift，空闲不重复检查 idle；控制器模式故障、反馈失联、原直线能力/持物夹爪约束保留。控制器轨迹失败透传 error_string。未修改独立实验或厂商控制器保护。
- 实际读取运行中的 EX001 v00.13.16_bright：mode 枚举末端推理=6，dual_arm_cartesian_controller 为 RobotWholeBodyControlController，base_frame_id=base_link、末端 left/right_arm_link6、relative=false。厂商 ArmIO 使用双侧 PoseStamped 接口；命令沿用其 neutral link6/空 header 约定。参考现有标定工具的双臂持续 setpoint 行为；没有运行该独立工具。反馈与 neutral link6 FK 一致不能替代命令语义/物理精度的实机运动验收。
- 真机 `BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" .venv/bin/python -m unittest discover -s tests -v`：186 项通过，无跳过（.build/direct-pose/full-robot.log）；随后补充模式保持/切换及双臂同时间戳发布 3 项测试，direct_motion 共 10 项通过。目录、生成目录、diff 检查通过。变更前文件哈希逐项匹配，备份 .build/direct-pose/before-change.tar，未覆盖其他未提交更改。
- 只读会话 s-190f25f399a446d6a77246e2，allow_motion=false，初始化和状态读取通过。direct-readonly-cup 返回 observed、executed=false，骰盅双臂坐标已返回（.build/direct-pose/locate.json）。额外只读接口检查的左右 FK 位置误差约 1.03e-16 / 8.95e-17 m；仅是数学一致性。
- 会话 direct-readonly-close 已正常关闭：closed=true、control_changed=false、home_executed=false，两爪无需停用（.build/direct-pose/close.json）。未发送 pose_cmd、夹爪命令、硬件使能或模式切换，未重启服务；直接移动和抓取尚待实机验收。首次只读辅助脚本因覆盖 PYTHONPATH 缺 NumPy 失败，保留 setup.bash 环境后检查成功；生产会话代码未使用该错误调用。



## 恢复原厂推理入口（2026-11-28 13:38，Asia/Shanghai）

- 用户明确要求停用旧 Wall-X 手动模式并恢复原厂入口。核对容器无 Agent worker、手动会话启动器或键盘控制进程后，从 x2robot_infer_node.bright2-original 恢复原入口；备份及恢复后 SHA256 均为 d25a6d292e2d3802fefad56fadea4425768df757288bb2334d00a6182a687c56。
- 移除 /opt/bright2/current 符号链接；保留全部 releases、原厂入口备份与历史日志。重启 ex001_client-robot_client-1 一次，StartedAt=2026-11-28T05:38:37.778780587Z，镜像未变。
- 验证：docker inspect/top、入口 SHA256、current 链接不存在及启动日志。原厂推理节点和 dispatcher 已启动，状态机 UNINITIALIZED、dispatcher 待机，等待 INFERRING。未调用 INIT/START、云端推理、运动、夹爪或回零。
- /tmp/bright2-manual/node.json 是保留的旧运行标记，不应据该文件存在判断 overlay 活动。旧 Wall-X overlay 不再由服务入口加载；本次没有进行实机动作验收。

## Case 1 实机执行与恢复（2026-11-28）

**结果：未完成。** 左臂已到达抓取目标，夹爪闭合期间触发保护停止。恢复后左夹爪已张开，空手撤离期间再次保护停止。最终图像中骰盅仍倒扣在原桌面位置，白骰在盅外。本轮未执行提盅、罩骰、垂直揭盅或搬回动作。

1. 第一会话 `s-e12c7baaa3964137af41337d`。头部图像确认场景，骰盅定位通过深度校验。以杯底模型原点作为零偏移 TCP 目标，`left_neutral` 坐标为 `[0.352252, -0.262440, -0.072568]` m。左夹爪全开后进近，`case1-left-approach` 到位，TCP 在 `base_link` 下的反馈为 `[0.664957, 0.005330, 0.867435]` m。
2. 闭合请求 `case1-left-grasp` 已终结，返回 `EXECUTION_FAILED`，非活动关节漂移超过 0.015 rad。停止后独立只读采样显示，左臂第 4 关节较闭合前偏移约 0.0156 rad，随后 3 秒内读数稳定。错误记录未指明具体关节，漂移原因待查。停止后的图像显示骰盅仍受桌面支撑，未确认抓牢；据此使用 `--object-supported` 关闭第一会话。[闭合停止后的现场图](../.build/agent/sessions/s-e12c7baaa3964137af41337d/artifacts/grasp-stop.jpg) · [闭合请求记录](../.build/agent/sessions/s-e12c7baaa3964137af41337d/artifacts/requests/case1-left-grasp.json)
3. 恢复会话 `s-36915e0610fc46f7a455aa97`。重新读图后，`release-supported-left` 返回 `open_reached`，开度反馈 1.5093 rad。空手撤离计划在 `base_link` 下的位移为 `[-0.043, 0.084, 0.032]` m。规划通过，执行请求 `left-clear-cup` 因 `TCP leaves constrained line segment` 失败，实际撤离未完成。轨迹偏差原因待查。[撤离执行记录](../.build/agent/sessions/s-36915e0610fc46f7a455aa97/artifacts/requests/left-clear-cup.json) · [最终现场图](../.build/agent/sessions/s-36915e0610fc46f7a455aa97/artifacts/clear-stop.jpg)
4. 两次故障均按原 request_id 查询终态。两次关闭均返回 `closed=true`、`idle_confirmed=true`、`home_executed=false`。本机原始请求已归档在上述会话各自的 `artifacts/requests/` 下。[第一会话关闭记录](../.build/agent/sessions/s-e12c7baaa3964137af41337d/artifacts/requests/case1-supported-close.json) · [恢复会话关闭记录](../.build/agent/sessions/s-36915e0610fc46f7a455aa97/artifacts/requests/close-empty-after-tracking-fault.json)

## PoseBridge 白骰只读联调（2026-11-28）

- 将中心点适配以定向补丁合入 xr 当前清理后的主目录，保留其他修改和新的能力来源路径；备份 `.build/posebridge-center/before-sync.tar`。更新能力生成文档、API、契约快照与独立中心点回归。未重启厂商服务或修改 overlay。
- xr 带厂商快照完整回归 176 项通过、无跳过，日志 `.build/posebridge-center/full-robot.log`；git diff --check 通过。容器 v00.13.16_bright。
- 默认只读会话 `s-3d1fa69d789e43c18c527253`，allow_motion=false。请求 `white-center-readonly-20261128` 返回 observed，PoseBridge ID `908338b86e304819b8ea118a677eae9b`，mask_center_depth/accepted，depth_verified=true，观测年龄 1.229 秒。
- 白骰相机 XYZ（米）`[-0.0425791876, 0.0492606496, 0.63]`，采样像素 `[589,412]`；left_neutral `[0.2721675339,-0.2130111365,-0.1597746534]`；right_neutral `[0.2497243523,0.3260041391,-0.1799450340]`。标定 ID `27265e0444a8c2f3f54e0ef0b810bb5ce5c81aa6d472218b14f5b53b6e14e596`。
- Codex 实际查看随后 observation.capture 的 head.jpg：白骰在黑色桌面上、骰盅前方，像素位置与采样点一致，双夹爪空置。该图比定位帧晚约 8.8 秒，作为现场目标核对，不冒充同帧深度精度验收。
- 会话已正常关闭：closed=true、control_changed=false、home_executed=false，两夹爪均 deactivation_needed=false；关闭结果见 `.build/posebridge-center/close.json`。
- 本轮证明真实读取、深度校验及双臂换算链路通过；仍是可见表面点，没有物体朝向、点数或几何中心结论，未做物理精度验收。未调用运动规划/执行或夹爪命令。定位与图像结果在 `.build/posebridge-center/locate.json`、`capture.json` 及对应 session artifacts。

## Graphify 清理后依赖复查

- 重新扫描实际工作树，图谱中 calibration.analyze/draw/main 只在旧单批次分析内部相连；核对全仓无外部调用后删除，保留多位置求解器和共用标定数学。
- 相机投影工具改为直接导入 core.calibration.project，删除 frame_capture 中多余转引。补全运行依赖 NumPy/SciPy/PyYAML，并单列视觉依赖 OpenCV（含 ArUco）；未安装或替换厂商环境。
- 修正能力 source 字段的旧 keyboard_arm/agent.server/desktop_home 等来源，更新生成清单与接口快照；校正保留维护文档中的已删除路径和独立摇动入口描述。
- 增加静态内部模块/符号及能力来源解析回归，扩展 Shell Python 模块入口检查；不初始化 ROS。当前未发现断开的内部导入或能力来源，但静态扫描不能证明所有动态运行依赖均完备。
- 带厂商快照完整测试 174 项通过、无跳过（.build/core-cleanup/graph-audit-tests.log）；厂商容器 source /opt/xr/setup.bash 后运行 tools.dev.opencv_camera_pairs，4 项合成标定测试通过（graph-audit-opencv.log），无硬件调用。普通 unittest discovery 不包含该组 OpenCV 测试。
- 图谱与完整诊断保存在被忽略的 graphify-out，source-manifest.json 记录本轮实际源文件哈希；图谱只用于导航，调用方向和多种关系应以原始提取与源码核实。未执行运动、定位、控制会话或服务重启。

## 核心原子能力裁剪

- 清理前基线已提交 fd60e08；直接在 xr 修改。保留 15 个可用原子能力与通用安全检查，删除 8 个空业务接口和 5 个 legacy 目录条目。
- 拆出厂商加载/互斥、配置路径、轨迹准备与身体链变换；删除旧 Wall-X 手动推理源码及安装工具、ArUco/往复/双轴/独立腕部实验。保留键盘、标定、只读定位预览及项目 home。
- 合并任务参考说明，删除冗余任务声明和历史重复文档；旧代码/资料均可在基线提交查看。未修改私有配置、活动 overlay、厂商服务，未执行机器人动作。
- 清理前 229 项测试有 1 项错误：严格目录检查拒绝新生成的 graphify-out/；其余测试通过。本轮将生成物纳入忽略并允许其存在，仍保留运行时依赖边界检查。
- 清理后 `BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" .venv/bin/python -m unittest discover -s tests -v`：**172 项通过、无跳过**，日志 `.build/core-cleanup/final-tests.log`。对比原 229 项，移除退役功能的 58 项测试，新增独立轨迹非活动臂检查 1 项；保留闭合后持物直线、双臂路由、反馈/限位、停止/关闭、超时/请求去重，以及真实厂商函数离线回归。
- 目录检查、能力生成 --check、Python compileall、全部保留 shell 的 bash -n、git diff --check 通过；list 输出 15 个 available 接口；doctor 返回 succeeded、hardware_commands_sent=false，容器仍为 v00.13.16_bright。没有建立机器人控制会话、定位请求或实机动作。
- 工作期间 xr 曾返回只读文件系统并断开 SSH，重连后 /proc/uptime 约 32 秒，根挂载为 rw，工作区写入检查成功；本次任务未发起重启、重挂载或服务控制。恢复后完成上述离线验证，仍需现场独立确认机器运行状态。
- 既有白骰 pose_unavailable、同步反馈和标定物理精度问题未因此修复；离线通过不代表实机验收。上轮旧图谱已标记过期，本轮依赖复查重建；应核对 source-manifest.json 后使用。

- 保留工具改为显式 tools/dev 与 tools/calibration 包，避免容器中同名第三方包遮蔽。尝试独立 home 的 --dry-run 包装入口时互斥锁被占用，退出 75，未执行版本加载或任何运动；未解除锁、终止持锁进程或绕过门禁。日志 .build/core-cleanup/home-dry-run.log。

## 罩骰朝向自适应（2026-11-28）

`motion.plan_cover` 改为近距优先原朝向、远距优先转向白骰，搬运段采用原生关节路径与多个朝向候选；
杯口终点仍与桌面法向对齐，下降几何和抓取变换沿用原定义。Case 1 共用放盅流程补偿转向后的 TCP 偏移。
按用户要求未运行测试、回测、语法检查、服务探测或真机验证；未新增防御性阈值。
