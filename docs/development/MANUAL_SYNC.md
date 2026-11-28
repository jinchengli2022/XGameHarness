# 手动单步同步模式（先离线验证）

2026-11-27 实现。代码位于 BRIGHT2，限定 EX001 x86、双 G 夹爪、public_v2、双臂 end_pose 同步模式。用户已安装并尝试实机；随后修复夹爪检查及退出顺序，新版仍需重新安装。

故障修复版：夹爪允许 `[-0.1, 1.526]`，下限对齐当前控制器，上限保留 G 夹爪限制；实测锚点和预测均原样保留，越界/NaN/形状错误仍拒绝整轮。失败提示区分锚点和第几个预测点，日志记录两臂夹爪范围。退出先暂停并清空 dispatcher，再 STOP/CLOSE；不提前销毁 publisher。配置支持版本为 4（包含退出回零支持），旧节点会被主机启动器拒绝，避免继续使用有问题的版本。安装命令 `python3 tools/dev/deploy_manual.py --install` 会重启推理服务，请在当前任务结束后运行；随后 `bash tools/dev/run_manual_robot.sh` 开始实机交互。

## 项目配置：填一次，重复使用

按用户要求，真实配置位于项目根目录 **`/home/xr/workspace/BRIGHT2/config.local.json`**，与 README 同层。文件权限 0600，已加入 `.gitignore`；可提交的无密钥模板是同层的 `config.example.json`。默认文件已准备，API Key 留空供用户填写，初始化不会覆盖已有文件。

```json
{
  "robot_type": "ex001",
  "embodiment": "quanta_x1_pro/gripper-g",
  "api_key": "在这里填写一次真实密钥",
  "model_address": "wss://maas-api.x2robot.com/v1/vla/wallx",
  "prediction_steps": 32,
  "execute_steps": 8,
  "use_history": true,
  "home_on_stop": true,
  "control_dt": 0.005,
  "interpolate_multiplier": 7
}
```

| 配置项 | 含义 |
|---|---|
| `robot_type` | 机器人客户端机型，当前仅支持 `ex001` |
| `embodiment` | API 本体及夹爪类型，当前要求 `quanta_x1_pro/gripper-g`（双 G 夹爪） |
| `api_key` | 保存的 Wall-X Key，不再每次询问；空值时提示编辑配置 |
| `model_address` | WebSocket 推理地址 |
| `prediction_steps` | 保持 32，校验 API 完整预测段；不是本地执行步数 |
| `execute_steps` | 每轮实际执行的模型步数，1～32，默认 8 |
| `use_history` | 服务端观测历史开关，`true` / `false`，默认 `true` |
| `home_on_stop` | 退出时 STOP/CLOSE 成功后执行 mode 11 全关节回零，默认 `true`；`false` 禁用 |
| `control_dt` | 底层控制周期，秒，默认 0.005 |
| `interpolate_multiplier` | 模型步间插值倍率，默认 7 |

```bash
cd /home/xr/workspace/BRIGHT2
nano config.local.json
bash tools/dev/run_manual_robot.sh --check-config
bash tools/dev/run_manual_robot.sh
```

这次程序更新需要先按下节执行一次 `--install`。**以后仅修改这个 JSON 不需要重新安装或重启服务**：退出当前手动会话后再启动即可。启动时读取一次快照，当前一轮不会中途改变步数。终端只询问每轮 instruction，不询问密钥、步数或 history。

其他入口：`--init-config` 创建默认配置且不覆盖已有文件；`--config /路径/另一份.json` 使用另一份配置；`--dry-run` 在已安装新版的容器中进行厂商离线配置校验。

配置经 stdin 写入容器用户自己的 0600 临时文件，密钥不出现在命令行参数中；运行结束后移除临时副本，项目中的持久文件保留。`--dry-run` 不传输真实密钥，使用占位值。默认配置路径按代码库位置计算，与启动时工作目录无关，不再读取 `~/.config/bright2/robot.json`。

## 实机启动命令（后续补充）

用户已要求转实机。部署及启动脚本现已准备好，并在当前容器完成真实模块导入和厂商 `--dry-run`；尚未执行下面的安装/运动命令。先结束其他机器人控制任务，安装命令会重启推理服务。

在 xr 主机终端执行：

```bash
cd /home/xr/workspace/BRIGHT2
python3 tools/dev/deploy_manual.py --install
bash tools/dev/run_manual_robot.sh
```

第二条脚本读取根目录配置，随后按厂商流程使能硬件并 INIT/START；到 `instruction>` 后输入指令才请求预测并执行配置步数（默认 8）。空回车复用上次指令；`/quit` 或 Ctrl+C 退出后依次 STOP → CLOSE → 全关节回零（mode 11）→ 等待 FINISH → 空闲（mode 1）。启动器日志路径会显示在终端。回零只在 START 成功且 STOP/CLOSE 均成功后进行；清理失败不回零。推理出错后的退出如果满足这些条件，也会回零。`return_body=false` 不限制 mode 11 的全关节范围。

安装器先从当前容器重新取源码并核对版本，生成 `/opt/bright2/releases/<摘要>/python`；预检实际包导入和配置。安装时只替换推理节点的入口脚本为 BRIGHT2 包加载包装器，原入口备份为同目录 `.bright2-original`，不修改 client 源码。重启容器后检查节点 PID、进程启动代次和所加载的 overlay 路径。普通任务仍选择原 client。容器重建会丢失这项安装，需重新执行安装命令；项目源码和生成器在主机仓库保留。

实机启动脚本会在使能硬件前验证上述运行节点标记，拒绝未安装、旧进程或不同版本的适配层；随后运行厂商启动器并连接手动终端。终端退出后还会通知厂商启动器完成清理，避免它继续等待 Ctrl+C。

只做预检（会向容器独立 release 目录复制文件，不改入口、不重启、不启动机器人）：

```bash
python3 tools/dev/deploy_manual.py --check
```

恢复厂商原入口（会重启推理服务）：

```bash
python3 tools/dev/deploy_manual.py --restore
```

这不是实际运动效果保证；首次实机仍需核对等待保持、动作边界及 STOP 行为。

## 每轮语义

```text
等待终端确认 instruction
  → 更新客户端 instruction
  → 采集新的图像和实测状态
  → 一次 API 推理（保留原连接和编解码，无自动重试）
  → 校验完整 32 步响应
  → 保留当前状态锚点 + 前 N 个模型预测点（execute_steps，默认 8）
  → 原客户端插值、校验、执行
  → 丢弃剩余 32−N 步，等待下一次确认
```

复用的只有 instruction，每次仍重新采样和推理。等待期间不占用模型请求的响应超时。未来真实启动时，INIT 仍会按厂商流程建立 WebSocket、读取 metadata；人工门控针对每一轮动作预测，不替代 INIT 握手。

| 操作 | 行为 |
|---|---|
| 输入文字并回车 | 使用新 instruction 执行一轮 |
| 空回车 | 复用上次 instruction；首次或 `/new` 后空回车无效 |
| ↑ | 在支持 readline 的交互终端调出历史文字编辑；不写入磁盘历史文件 |
| `/new` | 清空上次指令，在下一次有效请求中加入 `reset_history=true`；不立即请求 API |
| `/quit`、输入时 Ctrl+C / EOF | 退出本次手动会话；STOP → CLOSE 成功后按 `home_on_stop` 执行回零 |

真实终端要求 TTY，不接受管道批量确认。每轮收到 `ready` 后才读取一次输入，清除上一轮期间积累的键盘输入；本地协议使用单次 token，拒绝重复、过期和排队命令。

终端在推理期间断开，返回的动作会被丢弃；在执行期间断开，则在当前配置的 N 步 chunk 返回后退出，不承诺即时急停。现有 ROS STOP/接管仍能中断原执行器。API 或动作校验失败会停止，不自动补执行旧响应或重试。云端连接代次改变时丢弃旧结果。

## 离线运行

在 xr 主机执行：

```bash
cd /home/xr/workspace/BRIGHT2
.venv/bin/python -m bright2.check bright2/adapters/wallx/config/manual-sync.example.json
.venv/bin/python -m bright2.offline
```

`bright2.offline` 使用模拟观测、模拟 API 和模拟执行器；只建立本地 Unix socket，不导入 ROS、不连接云端、不使能硬件。支持手动键入指令和空回车。

可重复的演练和事件记录：

```bash
.venv/bin/python -m bright2.offline \
  --script bright2/adapters/wallx/config/offline-demo.txt \
  --trace .build/offline-demo-trace.json
```

示例覆盖：首次空回车拒绝 → 新指令 → 空回车复用 → 新一局 → 新指令 → 退出，预期共 3 次模拟推理和 3 轮模拟执行。脚本输入只在离线入口提供。

## 测试和依赖

项目 Python 3.10+；核心依赖 NumPy，厂商函数离线测试额外依赖 SciPy，交互和 IPC 使用标准库。`.venv` 独立于生产 client 环境。

```bash
# 新环境的一般准备流程；已有 xr 项目 .venv 可直接使用。
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements-test.txt

# 只读复制当前容器源文件到新的目录，不启动/重启容器或 ROS。
bash tools/dev/snapshot_vendor.sh .build/vendor-snapshot

BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" \
  .venv/bin/python -m unittest discover -s tests -v
```

厂商源码快照和 `.venv` 不入 Git。xr 主机缺少 `ensurepip`，本次使用 `venv --without-pip`，从 `.build/pip-25.3-py3-none-any.whl` 引导 pip 后安装测试依赖；未安装系统包或改生产 Python。

测试执行实际部署版 `decode_form2`、手臂插值、`EX001Client._execute_actions` 和修改后的状态机退出函数。用 AST 只加载选定函数，图像编码、ROS、控制下发和设备对象全部替换为模拟对象；不会执行厂商模块初始化。该验证不等于完整 ROS 集成或实机验证。

实测离线结果：手动模式 9 行内部轨迹插成 57 个控制点（8×7+1），终点位置、四元数和夹爪均对应第 8 个预测点；普通模式 33 行插成 225 点（32×7+1），仍到第 32 点。57 点包含状态锚点，不能当成 57 个模型步；8 个模型间隔名义约 280 ms，真实下发/保持时长需后续实测。

## 接入方式与启用条件

未找到这套安装版对应的可维护厂商源码 checkout，因此不直接修改 `/opt/xr/bot`。改动由 BRIGHT2 源码和可重复生成的 Python overlay 管理：

```bash
.venv/bin/python tools/dev/prepare_overlay.py \
  --vendor-root .build/vendor-snapshot \
  --output .build/manual-overlay
```

该命令只生成文件，不部署或启动。先校验 `bright2/adapters/wallx/config/vendor-source-sha256.json` 中 7 个关键文件的 SHA256，版本不符拒绝生成。输出含原 `x2robot_infer` 包副本和 BRIGHT2 模块，仅在状态机加入三处接入：

1. 创建 client 前校验本轮 `bright2_manual` 配置；拒绝异步、RTC、错误本体、身体动作等不兼容配置。
2. 仅对启用的任务，使用 BRIGHT2 同步子类；复用原采样、推理、带控制代次检查的执行入口和插值器。
3. 手动退出后触发原状态机 STOP → CLOSE，避免已终止的循环被状态机再次调用。

`bright2_manual` 不传给云端。不开启此配置时返回原 client 类，原同步循环、重试策略和整段执行行为保持不变；每轮任务选择独立，不用环境变量把所有任务改成手动模式。

**后续启用必须先让承载推理服务的 ROS 节点加载这个 overlay，并核对实际导入路径。** 只给现有 `start_ex001.sh --attach` 加配置不能注入已运行的服务；原服务可能忽略未知 `bright2_manual`，继续整段执行。不能把示例 JSON 直接作为未接入节点的机器人启动配置。

overlay 应在推理节点启动时置于 `PYTHONPATH` 最前；BRIGHT2 的包和 Unix socket 必须位于节点与终端共同可见的文件系统。父目录须归运行用户所有、权限 0700；socket 为 0600。容器内终端可通过 `docker exec -it` 运行 `python -m bright2.terminal --socket /tmp/bright2-manual/control.sock`。这个终端入口只连接已有 gate，不会自行启动机器人或推理会话。

原离线开发阶段未调整 compose、镜像、服务启动环境、运行中容器安装文件，也未激活 overlay。后续补充的安装器已准备节点导入与启动器退出协同，但当前只运行过预检；完整 ROS 生命周期、等待时保持姿态及控制中断行为仍需实机验证。

## 历史和边界

- 保留原 `use_history`、`session_id`；同一局换 instruction 不自动清空历史。
- `/new` 在当前连接上请求显式重置；成功后更新原 client 的连接重置标记，避免首次请求显式重置之后下一轮又自动重置。API 失败不确认重置；连接改变也不沿用旧确认。
- 云端是否正确处理“只执行 8/32 步”的历史语义尚未实测；离线测试只能确认字段保留和本地边界。
- 当前严格要求完整 32 帧预测，双臂等长、数值有限、G 夹爪在 `[0,1.526]`，并拒绝可能覆盖已截取轨迹的另一套动作字段。
- 第 8 步不保证是适合停顿的位置。投掷等连续动作效果、停止姿态和速度变化仍须实机确认。
- 当前仍未实现骰子识别、抓取成功判定或投掷任务规划。
