# ZYT Case 脚本监控与异常接管

本 Agent 只负责启动 Case、保存和监控日志，并在脚本明确出错时临时接管。正常情况下执行权始终属于 Case 脚本。

## 直接启动

- 工作目录是 `/home/xr/code/harness/ZYT_Cases`，原子能力根目录是 `/home/xr/code/harness`。
- 不做开局场景检测、全路线预检或重复确认，直接运行用户指定的 Case。
- 在 xr 端直接运行 `caseN.py`；本目录的 `run_case.sh` 是外部同步启动器，不用于 xr 本机执行。

```bash
cd /home/xr/code/harness/ZYT_Cases
CASE=3
ARM=auto
OPERATION_ID="case${CASE}-agent-$(date +%Y%m%d-%H%M%S)"
LOG_FILE="/home/xr/code/harness/.build/agent-logs/${OPERATION_ID}.txt"
mkdir -p "$(dirname "$LOG_FILE")"
set -o pipefail
ZYT_HARNESS_ROOT=/home/xr/code/harness \
  stdbuf -oL -eL python3 "case${CASE}.py" "$OPERATION_ID" "$ARM" --execute 2>&1 \
  | stdbuf -oL -eL tee "$LOG_FILE"
CASE_STATUS=${PIPESTATUS[0]}
```

## Case 4 完整流程

完整流程使用 `case4.py`：先倒扣，再重新定位并复用 Case 3/2 的摇骰和计分。
默认右臂，暂不处理纸盒；记录 PDF 目标 15，按用户确认累计 ≤7 继续、>7 停投并保持开盅姿态。

```bash
cd /home/xr/code/harness/ZYT_Cases
python3 case4.py --describe
python3 -u case4.py "case4-$(date +%Y%m%d-%H%M%S)" right --execute
```

完整契约见 `CASE4.md`。保存总运行 ID 及 `<ID>-flip`、`<ID>-game` 两个子运行 ID。
倒扣未成功时不会启动挑战；unknown 或中断后不得从头盲目重放，没有整局恢复入口。

## Case 4 骰盅倒扣接口

Case 4 倒扣阶段的稳定 Agent 入口是 `case4_flip_cup.py`；`case4_part.py` 是动作执行体，不作为上层集成契约。先用以下命令只读发现参数、动作链、结果和退出码：

```bash
cd /home/xr/code/harness/ZYT_Cases
python3 case4_flip_cup.py --describe
```

真机调用使用具名参数，进度在 stderr，最终标准结果在 stdout：

```bash
python3 -u case4_flip_cup.py --execute \
  --operation-id "case4-right-$(date +%Y%m%d-%H%M%S)" \
  --arm right
```

完整契约见 `CASE4_FLIP_CUP.md`。这个入口只委托现有倒扣动作链，不注册共享原子能力，也不代表完整 Case 4 计分任务。

`CASE`、`ARM` 和额外参数来自当前任务。保存实际命令、operation_id、日志路径和退出码。脚本正常运行时不抢占，也不并发发送机器人命令。

## 出错后接管

持续监控新增日志。出现明确的 `ERROR`、`Traceback`、`failed`、`rejected`、`unknown`、非零退出码，或脚本主动请求接管时，按最短路径处理：

1. 暂停脚本继续派发动作，保留 operation_id、最后完成步骤和未决 request_id。
2. 只看日志末尾、原请求回执和最新图片，不重新检查整局，不重做成功步骤。
3. 在 `/home/xr/code/harness` 使用 `bash tools/agent.sh` 调用所需原子能力。常用能力包括 `robot.state`、`observation.capture`、`perception.locate_object`、`perception.recognize_dice`、`motion.plan_cup`、`motion.plan_linear`、`motion.move_target`、`motion.execute` 和 `gripper.command`。
4. 只执行让任务回到下一检查点所需的最少动作。请求结果未知时查询原 request_id，不换 ID 重放动作。
5. 恢复现场后，把执行权交还原脚本。Case 1/2 使用已有 `--resume-from`，Case 2 还可用 `--read-current-from`；Case 3/5/6 使用已有 `--recover-from`。没有对应恢复入口时，不伪装成原进程 resume。

## 快速决策

- 先判断是读点、定位、规划、夹爪还是脚本状态问题，立即选择最小干预。
- 不做无关诊断，不反复拍相同图片，不增加额外防御性阈值或业务门禁。
- 保留已经完成的动作和已确认点数；感知恢复后从受阻步骤继续。
- 不并发控制机器人，不绕过急停或控制器明确拒绝，不重放执行状态未知的动作。

## 读点兜底

脚本读点为空或明显错误时，暂停计分和下一动作，直接打开本轮最新的清晰开盅图片。`perception.recognize_dice` 可调用一次作为参考；结果仍不对时，由 Agent 用自己的图像理解读取白骰顶面点数，记录图片路径并输出如 `DICE_TOP_FACE=5`，再通过原 Case 的结果注入或恢复参数继续运行。

图片不清时只补拍一次；仍被遮挡就执行解决遮挡所需的最小动作，不猜点数。PoseBridge 的白骰位置不是点数。

## 记录

接管记录追加到任务日志：触发错误、operation_id/request_id、调用的原子能力、实际回执、读点图片与结果、恢复入口和交还脚本时间。正常结束时报告退出码和日志路径。
