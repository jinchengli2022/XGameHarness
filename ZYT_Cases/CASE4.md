# Demo 4 / Case 4：倒扣骰盅并完成骰子挑战

`case4.py` 是完整流程入口：先调用稳定接口 `cup.flip_mouth_down`，再复用
Case 3 的挑战循环和 Case 2 的抓盅罩骰、移中侧抓、摇骰及揭盅读点动作。
任务来源是 `03_爱打匹克球队.pdf` 第 4 页 Demo 4 的 Case 4；按用户要求暂不处理纸盒。

PDF 的目标分数为 15，记录中保留 `target_total=15`。停投规则按用户确认沿用现有逻辑：
累计 **≤7 继续、>7 停投**，不按与 15 的差值决定是否继续。对单颗 1–6 点骰子，
这条规则的正常终局总分为 8–13，因此不会投到 15；`succeeded` 表示完成本次指定流程，
不表示命中 15 点，是否命中单独记录为 `target_reached`。

## 动作链

1. 先执行 `tools/go_up_home.py`，将双臂 TCP 移到各自 Home 正上方 0.30 m。
   完成后默认使用右臂，自动定位杯口朝上的骰盅，调用
   [`case4_flip_cup.run_flip_cup(...)`](CASE4_FLIP_CUP.md) 完成抓取、翻转、下降、松爪和 home。
2. 仅倒扣成功后继续。再次上抬双臂到 Home 上方，让出视野，再重新定位白骰和翻转后骰盅，
   使用新坐标抓盅罩骰；抓住后先抬高 50 mm，再移到白骰上方、下降罩骰。
   这一步固定使用 0.05 m，不与每轮揭盅的 `--lift-height-m` 共用；不沿用倒扣前的杯位。
3. 罩骰后先松爪，手臂保持原位，等待 0.5 秒让骰盅自然落桌，再原位夹紧。
   更新抓握几何后，复用 Case 2 的移中流程：抬起 4 mm，等高水平移到中轴线，
   下降落桌、侧向重抓并摇骰，再复用 Case 3 的抬盅、侧移、侧倾和读点。
4. 读到有效点数后累加。累计 ≤7 时盖回并再次摇骰；累计 >7 时报告各轮点数及总分，
   保持开盅后的持盅姿态，不再盖回、松爪或回零。

Case 3 自身仍按其既有要求在停投后将骰盅放回初始位置；Case 4 不调用该终局返回分支。
共享读点、摇骰及控制实现没有复制到 Case 4。读点不确定时继续使用既有新图重读流程，
不新增重试次数、投掷轮数或运动验收门槛。

## 命令行

在机械臂主机直接调用。发现接口不连接机器人：

```bash
cd /home/xr/code/harness/ZYT_Cases
python3 case4.py --describe
```

以下命令会执行完整真机流程，每次新任务使用独立 ID：

```bash
python3 -u case4.py "case4-$(date +%Y%m%d-%H%M%S)" right --execute
```

省略位置参数时自动生成运行 ID，默认右臂：`python3 -u case4.py --execute`。
`auto` 在倒扣和挑战阶段分别依据该阶段的新定位选臂；`left` / `right` 固定使用指定手臂。

| 参数 | 默认值 | 作用 |
| --- | --- | --- |
| `operation_id` | `case4-<uuid>` | 第一个位置参数，完整流程 ID。 |
| `arm` | `right` | 第二个位置参数，`right` / `left` / `auto`。 |
| `--execute` | 关闭 | 执行真机流程时必需。 |
| `--describe` | 关闭 | 只输出完整流程的机器可读描述。 |
| `--flip-lift-height-m` | `0.05` | 倒扣阶段的抓后抬升距离。 |
| `--cup-height-m` | `0.093` | 倒扣阶段使用的杯高。 |
| `--cup-radius-m` | `0.035` | 倒扣阶段使用的杯口半径。 |
| `--cup-result-file` | 自动定位 | 仅倒扣阶段使用的成功定位 JSON；挑战阶段仍重新定位。 |
| `--lift-height-m` | `0.10` | 挑战阶段每轮揭盅的抬升距离。 |
| `--lateral-m` | `0.10` | 挑战阶段每轮揭盅的侧移距离。 |
| `--tilt-deg` | `45` | 挑战阶段揭盅侧倾角。 |
| `--cover-offset-x-m` / `--cover-offset-y-m` | `0.0` | 挑战阶段初次罩骰偏移。 |
| `--debug` | 关闭 | 两阶段沿用 harness 的调试限速。 |

完整流程也可在网页的“评测模式”选择 Case 4 后点击“开始”，默认右臂；
外部 `run_case.sh 4` 尚未接入。独立倒扣入口 `case4_flip_cup.py` 的 CLI 和 Python 契约保持不变。

网页通过现有 `POST /api/case-start` 启动完整 `case4.py`，按总运行 ID 显示日志及中断任务。
倒扣和挑战的实时动作、确认点数、累计分数、图片及历史回放归入同一局；
倒扣成功只表示阶段完成，整局结果以总运行记录为准。复制阶段记录时包含两个子阶段目录。

## 结果及记录

进度写 stderr；stdout 最终只写一条标准 harness JSON，`capability="case4"`，
`request_id` 为完整流程 ID。倒扣子流程的 stdout 被保存为记录，不混入最终输出。
退出码：`0=succeeded`、`1=failed`、`2=rejected 或 CLI 参数错误`、`3=unknown`。
CLI 参数错误只输出 argparse 错误，不生成结果 JSON。

成功结果 `data` 包括 `roll_values`、`rolls`、`roll_count`、`final_total`、`target_total`、
`target_reached`、`target_exceeded`、`distance_to_target`、`policy`、`stop_reason`、
`cup_held_raised`、`cup_released`、`home_executed` 和 `controller_mode_preserved`。
这些末态字段描述挑战结束时的行为；倒扣阶段执行的 home 保存在 `flip_result` 中。
`paper_box_handled=false` 明确记录本次未处理纸盒。

挑战阶段的 `case4-cover-settle.json` 保存移中前自然落桌后的抓握几何及松爪、闭爪回执；
首轮摇骰结果的 `cup_settle_and_regrasp` 记录同一步骤。等待时间仅用于动作时序，
不新增接触、距离或反馈误差阈值判断。

`checks.cup_flip` 表示倒扣是否已确认成功；`checks.task` 表示完整流程是否完成。
失败及中断保留子步骤错误，不能把倒扣成功视为整局成功。

记录根目录：`/home/xr/code/harness/.build/stages/`。

| 目录 | 内容 |
| --- | --- |
| `<operation_id>/` | 总运行元数据、阶段进度、`flip.stdout`、`flip-result.json`、`challenge-result.json`、`result.json`；阶段未完成时相应结果文件可能不存在。 |
| `<operation_id>-flip/` | 既有倒扣流程的动作、请求、观测及进度。 |
| `<operation_id>-game/` | 既有挑战流程的每轮读点、累计分数、动作、请求及观测。 |

最终结果包含 `phase_records`、`last_phase` 和原始 `flip_result`，便于查询两个子流程。
保存实际命令、运行 ID、stderr 日志、stdout 结果及退出码。

## 中断与恢复

两阶段串行执行。倒扣返回失败、拒绝或 unknown 时不启动挑战；任一阶段失败或中断后
不自动重放整局，也不重新执行已成功的倒扣动作。沿用原子步骤的既有反馈恢复逻辑。

完整 Case 4 当前没有 `resume` / `recover` 入口。unknown、连接断开或动作完成情况不明确时，
保留主运行 ID、两个子运行 ID 和最后的 request_id，核对原记录与现场；不得换新 ID 盲目重放。
正常执行期间不从其它进程并发发送机械臂命令。

本次仅接入源代码和文档，未运行离线测试或真机动作；没有据此宣称满足 PDF 的运动评分条件。
