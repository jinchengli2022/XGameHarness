# AGENTS.md

## Writing style

- Write using terminology the user and sources use. Keep technical details and use domain-specific language when they make the explanation more precise. Use the active voice and keep closely related details together. Cover the key points up front, and avoid references that the reader can only make sense of later in the response. Give the user enough context to follow your reasoning.
- Treat your final answer as the user's first look at your work, and not as a continuation of intermediate commentary. The final answer must always be fully self-contained: users should never need to read earlier commentary updates for context, since they are collapsed when the final answer is shown to the user.
- Write the final answer and all other human-facing material anew for the intended reader. Do not copy or closely paraphrase your reasoning or adopt its writing style. Do not carry over working shorthand, jargon, or abbreviations from your reasoning, tool calls, or instructions to subagents and automations.

## Frontend design

- Include a text element only when it provides information the user needs, helps them navigate or act, or fulfills an explicit content request. Remove decorative numbering, filler badges, redundant headings, and explanatory copy that merely restates what the surrounding interface already makes clear, while preserving necessary labels, instructions, and status feedback.

## Coding style

- Above all, be thorough in producing high-quality, correct code that completely fulfills the user's task. Keep the code easy to read and verify that the user-requested outcome works as they intend.
- Reuse existing logic in the user's repo when you can. You should reuse existing classes, methods, representations, and APIs in the codebase as long as they preserve correctness. Before consolidating or removing code, preserve the behavior its callers rely on unless the task requires changing it.
- Skip new tests unless requested, required by the repo, or needed to catch a specific regression existing tests would miss.
- Make sure that code is human readable. Do not use fewer lines, shorter variable names, minified formatting, or dense one-liners as substitutes for simplicity. Ensure that comments and variable names are readable and understandable to a human. Code-golfed expressions count as overly complex when they encode many branches, conditions, or hidden assumptions.
- Avoid unnecessary indirection and abstraction. Helper functions, utility functions, and class abstractions can add cognitive complexity even when they do not add branches.

## Task completion

- Avoid stopping to end the turn while the task is incomplete or if there is an authorized next step you can take, and instead take the next steps within task scope to progress the user's request. If your final response before ending the turn is a suggested next step, a plan, a request to the user for a routine decision, instructions for a task to execute, or similar handoff to the user, take these steps yourself to make progress towards what the user asked for. Make sure that you have authorization to do so, and flag any assumptions or decisions you make to the user.
- Only stop to clarify with the user if there is significant change in task scope, you are concretely blocked, have a decision that the user needs to resolve, or before irreversible or destructive actions.
- Make reasonable, reversible assumptions to carry work forward and state them if it progresses the task within scope. Do not second guess yourself, stop after describing what you could do, offer to do the work, or provide a partial answer unless there is no way you can proceed.

## 项目约定

**防御性阈值**　只有用户明确要求时，才可在 harness 中添加或恢复相关防御性阈值。此约束覆盖阶段脚本、共享能力、规划器、执行监测、结束验收及跨阶段交接。桌面样本数、内点占比与坡度，白骰相对桌面的高度，路点间偏差，共用直线路径的 TCP 横偏、起终点外伸、回退、固定朝向偏差及直线执行后的到位误差，封闭杯底相对估计桌面的最低高度、杯沿高度与对骰偏差，深度网格数与每格点数，落盅及侧向重抓偏差、阶段 3 移中前及重抓开闭爪反馈、重抓候选的 J1/J5 双向行程，阶段 2–4 的路点逆解位置残差、原生轨迹相对请求的首末点误差、控制器关节位置跟踪及动作结束时的关节误差，摇盅扫掠与补偿路径的幅度、同步差和端点偏差，未命令关节的规划位置、速度和加速度，规划后及执行前的起点变化，左右夹爪最后一条反馈的年龄、持物夹爪与非活动关节的实测漂移，以及摇动轴倾角、实测周期数和回位误差可用于计算动作或记录诊断。将这些量用于拒绝规划、丢弃本可使用的观测、中止运动或判定执行失败，须由用户明确提出。

**离线测试与验证**　修改代码后默认不运行离线测试，包括单元测试、集成测试、离线回归及模拟回放。仅在用户明确要求时运行。用户明确说不需要验证时，也不运行语法检查、静态校验、服务探测或真机验证。
