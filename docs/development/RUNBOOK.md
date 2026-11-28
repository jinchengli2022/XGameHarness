# xr 运行与联调手册

以下命令区分主机和容器。配置校验已在本机完成，云端检查和实机运行尚未完成。不要把操作示例当作已经执行的结果。

手动单步模式的当前入口为纯离线 `.venv/bin/python -m bright2.offline`，配置检查为 `.venv/bin/python -m bright2.check bright2/adapters/wallx/config/manual-sync.example.json`。它需要独立客户端适配层才能接入真实节点；以下原启动命令不会自动加载该功能。部署前置条件和离线测试见 [MANUAL_SYNC.md](MANUAL_SYNC.md)。

实机入口已补齐：先编辑项目根目录 `config.local.json`，填写 API Key、`execute_steps` 和 `use_history`；首次或程序升级运行 `python3 tools/dev/deploy_manual.py --install`，然后 `bash tools/dev/run_manual_robot.sh`。之后只改配置无需重新安装，下次启动自动读取，不再交互输入密钥。只检查主机配置用 `bash tools/dev/run_manual_robot.sh --check-config`。详见手动模式文档。

## 先确认部署

在 xr 主机执行：

```bash
hostname
cd /home/xr/workspace/BRIGHT2
git status --short
docker ps --format '{{.Names}}\t{{.Image}}'
docker inspect ex001_client-robot_client-1 --format '{{json .Config.Cmd}}'
```

已核对主容器使用 `v00.13.16_bright`，并运行 `infer_with_dispatcher.launch.py`。文档的 client 版本要求不同段落存在 13.11/13.15 混用，本机都高于这两个值；后续升级仍需核对实际代码与协议。

## 同步配置校验

在 xr 主机运行下面完整命令。它使用占位 Key，并明确带 `--dry-run`：

```bash
docker exec ex001_client-robot_client-1 \
  bash /opt/xr/bot/x2robot_client/share/x2robot_client/scripts/start_ex001.sh \
  --dry-run \
  --attach \
  --model-address wss://maas-api.x2robot.com/v1/vla/wallx \
  --infer-type sync \
  --instruction 'pick up the dice' \
  --embodiment quanta_x1_pro/gripper-g \
  --normalization provided \
  --return-body '{"car_pose":false,"head_pose":false,"lift":false}' \
  --infer-params '{"action_horizon":32,"control_dt":0.005,"interpolate_multiplier":7,"async_params":{"algorithm":"sync","api_key":"PLACEHOLDER"}}'
```

已验证输出包含：

```text
api_schema: public_v2
normalization: provided
use_history: true
image_wire_format: jpeg
camera_resize_align: 32
dry-run: config valid; no ROS services called
```

此检查不验证 Key、网络、传感器或机械动作。

## 云端链路检查与正式运行

进入容器，以交互终端接收 Ctrl+C：

```bash
docker exec -it ex001_client-robot_client-1 bash
```

启动脚本支持 `--infer-params @/path/to/private-config.json`。真实 Key 应放在仓库外受限配置或运行时注入，不提交到 Git；只设置 `WALLX_API_KEY` 并不能让这个 CLI 自动读取它，CLI 的 Key 来源是 `infer_params.async_params.api_key`。

可在容器内采用以下临时配置生成方式，输入不回显，文件退出后删除；它只准备配置，不启动推理：

```bash
umask 077
read -r -s -p 'Wall-X API Key: ' WALLX_API_KEY
printf '\n'
export WALLX_API_KEY
WALLX_CONFIG=$(mktemp /tmp/bright2-wallx-XXXXXX.json)
export WALLX_CONFIG
trap 'rm -f "$WALLX_CONFIG"' EXIT
python3 - <<'PY'
import json
import os
config = {
    "action_horizon": 32,
    "control_dt": 0.005,
    "interpolate_multiplier": 7,
    "async_params": {
        "algorithm": "sync",
        "api_key": os.environ["WALLX_API_KEY"],
    },
}
with open(os.environ["WALLX_CONFIG"], "w") as f:
    json.dump(config, f)
PY
unset WALLX_API_KEY
```

然后在同一容器终端执行链路检查：

```bash
bash /opt/xr/bot/x2robot_client/share/x2robot_client/scripts/start_ex001.sh \
  --check \
  --attach \
  --model-address wss://maas-api.x2robot.com/v1/vla/wallx \
  --infer-type sync \
  --instruction 'pick up the dice' \
  --embodiment quanta_x1_pro/gripper-g \
  --normalization provided \
  --return-body '{"car_pose":false,"head_pose":false,"lift":false}' \
  --infer-params "@$WALLX_CONFIG"
```

`--check` 会连接真实 API，用合成图像和状态做 5 步检查，不使能硬件。它不能代表真实相机或骰子任务效果。

只有进入实际机器人执行阶段时，才从同一命令删除 `--check`：正常流程会使能硬件、INIT、START，并持续执行预测动作。示例任务 `pick up the dice` 只是说明用的指令，不保证抓取成功。

正式运行按 Ctrl+C 触发 STOP → CLOSE，等待脚本退出。示例没有 `--home-on-stop`，因此不请求退出自动回零。需要回零时先确认实际范围：当前脚本的此选项使用 mode 11 全关节回零，与 PDF 中 EX001 mode 9 仅双臂回零不同。`return_body` 只过滤预测动作，不约束单独的回零流程。

## 切换 RTC

沿用相同本体、normalization 和 return_body。将命令改为 `--infer-type async`，将私有配置内容改为：

```json
{
  "action_horizon": 32,
  "control_dt": 0.005,
  "interpolate_multiplier": 8,
  "async_params": {
    "algorithm": "training_time_rtc",
    "api_key": "<运行时注入>",
    "execute_horizon": 6,
    "initial_delay_estimate": 4,
    "max_inference_delay": 4,
    "num_flow_steps": 10
  }
}
```

这个 RTC 配置尚未在本项目联调。先使用 `--dry-run` 核对构建结果，再检查云端行为；不要套用旧 internal 配置中的 delay 10。客户端公共协议分支会补齐相关默认值。

## 只读排查

在主机查看 client 日志：

```bash
docker logs --tail 200 ex001_client-robot_client-1
```

根据日志区分握手/metadata 超时、响应超时、协议错误和状态/图像缺失。不要将日志中的完整请求头或真实 Key 复制到仓库。

若出现位置偏移或转轴错误，核对参考坐标系、米/弧度、RPY 顺序和 TCP；夹爪异常核对范围与开闭方向。`extra_state.car_pose` 是位姿，公开 `state.car_pose` 是速度。

## 录制

当前启动器提供 `--record` 和配套 `--bag-name`，原 PDF 也描述 recorder 服务手动录制。它们尚未在本项目验证，后续需要录制时先阅读 `scripts/session_recording.py` 和原文，不要把开始录制与开始推理混为同一件事。

PDF 记录的宿主机包目录是 `/home/xr/bagfiles/bags_local/`，应在实际录制后核对产物。手动 recorder 的 `bag_process_mode=1` 表示本地保存，`0` 涉及上传；本项目没有要求自动上传。


## 独立一键回零

在 xr 主机执行：

```bash
bash /home/xr/workspace/BRIGHT2/tools/dev/home_robot.sh
```

当前入口回到**项目 home**：双臂 12 个关节为 0，升降 0.40 m，头部 pitch=0.24 rad、yaw=0。先在当前身体姿态下只读规划双臂轨迹；执行顺序为：STOP/CLOSE、关闭遥操作转发、使能 → 执行双臂回零 → 空闲 → 升降到 0.40 → 头部归位 → 反馈确认 → 空闲。夹爪不发送开合命令。

无需安装 overlay、API Key、instruction 或看见 ArUco。使用仓库 `calibration/head-camera-pairs-20261127.json` 中既有 TCP 参数计算臂轨迹速度，不进行视觉定位。双臂使用连续速度/加速度的五次样条，TCP 参考限速 10 cm/s、关节限速 0.50 rad/s、关节加速度限值 0.50 rad/s²，统一重定时并保留 10% 速度余量；头部速度 0.24 rad/s；升降沿用绝对位置控制器自身速度配置，不能把臂的 10 cm/s 当作升降速度。

```bash
# 只校验厂商辅助代码版本，不创建 ROS 节点
bash tools/dev/home_robot.sh --dry-run
# 连接机器人，只读规划双臂轨迹、核对升降/头部接口
bash tools/dev/home_robot.sh --preview
# 实际执行项目回零
bash tools/dev/home_robot.sh
```

双臂回零期间监控身体保持初始位置；双臂到位后才允许升降和头部运动。身体反馈需连续稳定 0.5 秒，升降容差 1 mm、头部 0.2°，双臂各关节容差 0.03 rad。超时、模式变化、反馈失联或步骤失败即终止后续动作，尝试取消臂轨迹、停止本次升降、将正在运动的头部保持在最新反馈位置并切空闲；停止未确认会明确报错，无自动重试。记录保存到 `.build/home-robot/run-*/home.json`。

执行前应结束现有推理启动器并等待清理完成。此入口和 ArUco 测试共用互斥锁，防止同时控制；默认命令会实际运动。当前已完成离线测试和真实只读规划，整个新版回零序列尚未实机执行验证。

这里改动的是独立 `home_robot.sh`；手动推理会话的 `home_on_stop` 仍使用原有厂商 mode 11 流程。
