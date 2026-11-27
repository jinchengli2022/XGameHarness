# 当前状态与开发交接

记录日期：2026-11-27，Asia/Shanghai。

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
