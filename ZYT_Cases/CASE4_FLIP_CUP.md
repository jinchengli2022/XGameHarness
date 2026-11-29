# Case 4 骰盅倒扣接口

`case4_flip_cup.py` 是供 Agent 和上层脚本调用的稳定入口。它只负责接口契约和参数映射，实际动作继续由已经验证过动作链的 `case4_part.py` 执行，不复制感知、规划或控制实现。

这个接口是独立的 ZYT Case 工作流，不是完整的 Case 4 计分任务，也没有注册为 `tools/agent.sh` 下的共享原子能力。

完整任务由 [`case4.py`](CASE4.md) 调用本接口，倒扣成功后重新定位并进入 Case 3/2 的共享挑战流程；
本接口的参数、返回方式及动作链保持不变。

## 能力范围

默认流程如下：

观测前先执行 `tools/go_up_home.py` 的双臂动作，将两侧 TCP 移到各自 Home 正上方
0.30 m，保持 Home 朝向，完成后才自动选臂和定位。动作复用本次 Case 的 ROS 会话，
记录保存在本次运行目录的 `case-up-home.json`。

1. 通过 `perception.locate_object` 自动定位杯口朝上的骰盅，并读取杯口方向。
2. 从侧面水平进近并闭爪夹住骰盅。
3. 沿 `base_link +Z` 抬高，默认 0.05 m。
4. 保持杯口朝上移动到翻转工作位。
5. 在工作位翻到当前关节范围内可达到的最大倒扣角度。
6. 沿 `base_link -Z` 固定下降 0.03 m。
7. 张开夹爪释放骰盅，再执行现有 `motion.plan_home` 回到 home。

当前场景假定黑色骰盅位于桌面右上区域，默认使用右臂。也可以显式指定 `auto`、`left` 或 `right`。默认杯高为 0.093 m、杯口半径为 0.035 m；这些参数用于现有抓取和翻转几何。

## 发现接口

以下命令只向 stdout 输出一条机器可读 JSON 描述，不连接机器人，也不执行动作：

```bash
cd /home/xr/code/harness/ZYT_Cases
python3 case4_flip_cup.py --describe
```

描述中包含参数、默认值、动作链、结果状态、退出码、记录目录和重放规则。其他 Agent 应先使用这个入口发现契约，对外不要依赖 `case4_part.py` 的位置参数。

## 执行

右臂自动定位并倒扣：

```bash
cd /home/xr/code/harness/ZYT_Cases
python3 -u case4_flip_cup.py \
  --execute \
  --operation-id "case4-right-$(date +%Y%m%d-%H%M%S)" \
  --arm right
```

让执行体根据骰盅位置选臂：

```bash
python3 -u case4_flip_cup.py \
  --execute \
  --operation-id "case4-auto-$(date +%Y%m%d-%H%M%S)" \
  --arm auto
```

省略 `--operation-id` 时，接口自动生成 `case4-flip-<uuid>`。每次执行必须使用新的 ID；已有同名记录目录时，底层返回 `OPERATION_EXISTS`。

如已持有成功的 `perception.locate_object` 返回文件，可以跳过本次自动定位：

```bash
python3 -u case4_flip_cup.py \
  --execute \
  --operation-id "case4-known-pose-$(date +%Y%m%d-%H%M%S)" \
  --arm right \
  --cup-result-file /absolute/path/to/cup-result.json
```

### 参数

| 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `--describe` | 无 | 输出接口 JSON；与 `--execute` 二选一。 |
| `--execute` | 无 | 显式授权执行真机动作。 |
| `--operation-id` | 自动生成 | 唯一运行 ID，也是最终结果的 `request_id`。 |
| `--arm` | `right` | `auto`、`left` 或 `right`。 |
| `--lift-height-m` | `0.05` | 抓住后沿 `base_link +Z` 抬升的距离。 |
| `--cup-height-m` | `0.093` | 从封闭杯底到杯口的高度。 |
| `--cup-radius-m` | `0.035` | 杯口半径。 |
| `--cup-result-file` | 自动定位 | 已成功的骰盅定位请求 JSON。 |
| `--debug` | 关闭 | 使用 harness 的单次调试限速。 |

下降距离 0.03 m、翻转工作位、松爪和 home 属于当前动作链，不作为外部参数暴露。

## Python 调用

同目录中的 Python 调用方可以直接复用门面函数：

```python
from case4_flip_cup import run_flip_cup

exit_code = run_flip_cup(
    execute=True,
    operation_id="case4-agent-20261129-120000",
    arm="right",
)
```

函数返回进程风格退出码；运行进度写入 stderr，最终标准结果写入 stdout。需要结构化结果的 Python 调用方应捕获 stdout 并解析该单条 JSON，或直接以子进程方式调用 CLI。

## 输出契约

执行期间的动作说明和进度只写 stderr。stdout 最终只包含一条 harness JSON：

```json
{
  "schema_version": 1,
  "request_id": "case4-right-20261129-120000",
  "capability": "case4_part",
  "status": "succeeded",
  "executed": true,
  "checks": {},
  "data": {},
  "error": null
}
```

实际成功结果的 `checks` 会记录定位、水平抓取、抬升、工作位、翻转、下降、释放和 home；`data` 会包含实际用臂、观测和标定 ID、抓取偏移、工作位、翻转角度、固定下降距离、夹爪状态、各段运动反馈及 `record_directory`。失败时 `error` 保存原错误；子步骤失败时可从 `error.data.failed_step` 查看原始回执。

退出码：

| 退出码 | 含义 |
| --- | --- |
| `0` | `succeeded` |
| `1` | `failed` 或其它失败状态 |
| `2` | 业务 `rejected`，或 CLI 参数错误；参数错误时不会输出结果 JSON |
| `3` | `unknown` |

Agent 如需同时保留实时进度和可解析结果，应分开保存两个流：

```bash
OPERATION_ID="case4-agent-$(date +%Y%m%d-%H%M%S)"
LOG_FILE="/home/xr/code/harness/.build/agent-logs/${OPERATION_ID}.txt"
RESULT_FILE="/home/xr/code/harness/.build/agent-logs/${OPERATION_ID}.json"
mkdir -p "$(dirname "$LOG_FILE")"
set -o pipefail
python3 -u case4_flip_cup.py --execute --operation-id "$OPERATION_ID" --arm right \
  2> >(tee "$LOG_FILE" >&2) | tee "$RESULT_FILE"
CASE_STATUS=${PIPESTATUS[0]}
```

## 运行记录与失败处理

每次运行的结构化材料保存在：

```text
/home/xr/code/harness/.build/stages/<operation_id>
```

调用方应保存实际命令、operation_id、stderr 日志、stdout 结果和退出码。

当结果为 `unknown`、终端中断、连接断开，或某个动作是否完成不明确时：

- 保留原 operation_id 和最后一个 request_id，先查看同一请求的记录与机器人现场。
- 不得换一个新 ID 重放可能已经执行的运动或夹爪命令。
- `case4_part.py` 当前没有 `resume` / `recover` 入口，不要伪装成原流程续跑。
- 正常脚本仍在运行时，不要由另一个 Agent 并发控制机器人。

`case4_flip_cup.py` 不修改共享 motion/perception 内核，也不改变 `case4_part.py` 的动作逻辑。需要接入更上层任务时，调用这个门面并消费其最终 JSON；不要复制内部关节目标、工作位和翻转求解代码。
