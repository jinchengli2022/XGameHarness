# 中间迁移阶段记录

以下保留此前阶段记录；当前布局和验证以 docs/STATUS.md 为准。

# 当前状态

更新日期：2026-11-28。重构前基线已在本地与 xr 提交：`88ef298`（agent capability sessions and dice SOP）。历史验证和原实机记录见 [历史归档](history/2026-11-28-before-package-refactor.md)。

## 目录收尾修正

- 按已确认的目录层级，把实验实现迁到仓库根目录 `experiments/`，摇动试验集中在 `experiments/shake/`。旧 Python 入口集中到 `bright2/compat/`、`bright2/agent/compat/`，依靠包搜索路径保持旧 import/命令兼容，主目录不再堆放转发文件。
- 独立实验、PoseBridge 旧预览和 overlay 打包显式携带 experiments；Agent 会话只携带 bright2。修复桌面标定 shell 原先直接读取旧源码文件的路径，改为模块入口。core 增加实际用于规划函数的 ArmPlanner 接口声明。
- 本地与 xr 各 207 项回归通过，无跳过；新增目录位置与兼容模块身份检查。新打包方式下 xr 真实只读会话启动、状态读取、关闭通过，executed=false，证据在 xr `.build/layout-fix/`。本轮没有实机运动、夹爪动作、推理或服务重启。

## 当前实现

- Agent 入口仍是 `bash tools/agent.sh`；能力契约保持 14 个 available、17 个 not_implemented、6 个 legacy_entrypoint。完整摇骰游戏未实现。能力清单由注册定义生成，见 [CAPABILITIES](CAPABILITIES.md)；任务入口见 [骰子 SOP](../tasks/dice/SOP.md)。
- 共用算法进入 core，ROS/外部服务进入 adapters；键盘、ArUco、标定及独立摇动进入 experiments。Agent 控制路径不再依赖实验模块。原子能力定义按领域拆分，处理函数与会话上下文分开。
- execution 统一负责门禁、一次性计划、请求日志、RPC、停止与关闭；原 backend 的 417 行实现拆成 212 行上下文及多个按职责组织的 handler。旧模块保留兼容转发，旧命令/厂商 overlay 导入路径继续有效。
- tests 分为 unit / contract / integration；冻结基线的全部能力定义，检查依赖边界、无第三方包发现能力、生成文档同步及任务依赖。源码/标定变更后旧会话仍不能执行；配置仍在根目录 config.local.json，未读取输出或修改密钥。

## 本轮验证

- 本地完整回归 206 项通过，无跳过：`BRIGHT2_VENDOR_ROOT=/tmp/bright2-vendor .venv/bin/python -m unittest discover -s tests -q`。其中原 201 项保留，修改迁移后的导入、mock 归属和 fixture 路径，没有放宽原断言；新增 5 项架构/契约测试。
- Python 编译、`python3 tools/dev/generate_capabilities.py --check`、diff 空白检查通过。测试日志在 `.build/refactor/tests.log`。
- xr 完整回归同为 206 项通过，无跳过：`BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" .venv/bin/python -m unittest discover -s tests -q`。只读会话 `s-86749adb16964161a80bb02f` 的 doctor、启动、真实状态、头部采图、坐标换算、左 J5 +0.2° 规划、原请求查询均通过；stop/close 成功，全部动作请求 executed=false，关闭后磁盘状态 closed。没有发运动、夹爪或云端推理命令，也没有安装 overlay 或重启服务。证据在两端 `.build/refactor/`；规划不是实机动作验收。

## 仍需验证或实现

新入口的运动执行、带盅保持和停止响应、夹持中 PoseBridge 定位尚未实机验收；现有单元测试和只读规划不能代替这些行为证据。抓取、贴桌、白骰身份、读点、投掷合规、游戏账本和策略等仍是明确占位接口。

活动 Wall-X overlay 与主机源码独立，本轮未升级它。上轮核对 settings version 3，而主机为 version 4；使用旧人工同步入口前须按 RUNBOOK 核对部署。
