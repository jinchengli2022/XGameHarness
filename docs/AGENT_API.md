# 原子能力 API

统一入口 `bash tools/agent.sh list/describe/call`，机器契约由 capabilities/registry.py 提供，完整目录见 [CAPABILITIES](CAPABILITIES.md)。

## 责任边界

Codex 负责理解任务、读图、规划调用顺序和判断结果。SOP 仅为参考；底层没有 Case 1 任务状态机、任务 ID、阶段门禁、人工或视觉 confirm 接口。cup/grasp 的旧阶段转发接口已删除，实际抓取通过通用定位、运动和夹爪原子能力组合。

## 会话与调用

- session start 默认只读；执行已授权动作使用 --allow-motion。
- call 接收 capability、--session、JSON --input；有副作用的运动/夹爪命令需要 --execute 和明确 --request-id。
- 先规划再 motion.execute；计划绑定会话、当前状态和手臂，60 秒有效、消费一次。查询 request status 后再处理超时，不重复发送未确认动作。
- 运动/夹爪显式 arm=left/right；目标 neutral frame 与所选手臂对应。机器人状态同时返回双方 TCP 和夹爪。
- motion.plan_target 的 auto 表示水平且朝向当前 TCP→目标点，keep 保留朝向约束；它不是直线路径保证。
- motion.plan_linear 接收 frame=base_link/所选 neutral、有限非零 delta_m 和 calibration_id；独立支持空手或持物。保留原生规划、重定时、线段与到位检查；持物时检查夹爪漂移。没有 Case 1 绑定或空手专用限制。
- gripper.command 的 open/close 调用已核对的控制器。close_not_fully_reached 表示闭合目标未完全到达，可能遇物体；原请求终结后由 Codex 结合图像判断。grasp_confirmed=false 不能被当作力觉成功，也不要求调用已删除的 grasp.verify。
- observation.capture 输出真实 JPEG 路径和反馈，Codex 必须实际读图；不自动触发或要求任何确认协议。
- perception.locate_object 返回物体位姿，不返回点数。只请求本次动作需要的物体；依赖新鲜度、同一标定和反馈。白骰定位失败不影响单独抓取骰盅。

## 停止

session stop 清理运动，保留夹爪控制器，不自动 home/松手。session close 可能停用夹爪控制器；有持物意图时，只有已确认支撑才能传 --object-supported。规划器和反馈故障需要实际处理，不伪造成功。

参考任务：[Case 1 SOP](../tasks/dice/CASE1_CODEX.md)。它不定义新的运行时协议。
