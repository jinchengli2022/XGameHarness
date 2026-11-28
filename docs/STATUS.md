# 当前状态

更新日期：2026-11-28。真机目录 `/home/xr/workspace/BRIGHT2`。

## 架构纠正：Codex 组合原子能力，Case 1 仅为参考

- 删除 Case 1 CLI、七个任务接口、绑定阶段的 cup/grasp/dice 包装、专用几何与状态机，去掉 context/dispatcher/guards 中的任务锁、阶段及确认逻辑。Codex 自行读图、判断、记录并决定调用顺序。
- motion.plan_linear 独立支持持物，移除空手与 Case 1 限制；支持有限非零位移，路径可达性、关节/轨迹检查和控制时长由通用内核校验。保留持物夹爪漂移检查、计划有效性、串行和请求去重。
- 保留并验证现有左右臂选择；保留通用 home、相机、标定及 PoseBridge 能力。只抓盅不需要白骰。白骰 pose_unavailable 与同步反馈问题仍需独立排查，本次不冒充已修复。
- README、AGENTS、API、架构与参考 SOP 已统一为原子能力编排。不再通过业务接口宣告任务成功，也不要求用户填参数表或逐步确认。
- 本地 `BRIGHT2_VENDOR_ROOT=/tmp/bright2-vendor .venv/bin/python -m unittest discover -s tests -v` 与 xr `BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" .venv/bin/python -m unittest discover -s tests -v` 均 229 项通过、无跳过，日志 `.build/atomic-correction/full-local.log`、`full-robot.log`。删除的是已移除状态机的测试；通用运动/左右臂/夹爪/停止/请求回归保留，并新增独立闭合后持物上移、漂移拒绝、只读拒绝、计划重放拒绝及直线检测测试。
- 源码和文档已同步 xr，备份 `.build/atomic-correction/before-sync.tar`，同步前无活动会话；两端能力生成、目录边界和 diff 检查通过。本轮未 commit/push，没有启动实机运动或重启服务。旧记录见 history/2026-11-28-before-atomic-correction.md。
