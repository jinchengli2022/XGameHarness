# Case 1 开发前状态记录

# 当前状态

更新日期：2026-11-28。重构前基线提交：`88ef298`。此前中间布局未严格符合确认方案，已按用户要求撤销这些布局偏差；中间记录仅保存在 history 中。

## 当前目录与能力

- 目录按已确认的树逐项对齐：实验在根目录 experiments；tools 根目录只有 agent.sh 和 dev；bright2 根目录只有 contracts.py 和六个业务包（另有 Python 的 __init__.py）。没有 compat、handlers、bright2/experiments 或顶层旧转发文件。
- 每个能力领域模块同时保存契约与实现，发现时仅使用标准库。执行层集中管理分发、会话、计划、日志、门禁和 RPC；ROS 上下文在 adapters/ex001。core/calibration.py 是文件，core/interfaces.py 的 ArmPlanner 用于规划函数声明。
- 原子接口仍为 14 个 available、17 个 not_implemented、6 个 legacy_entrypoint。能力名称、输入与结果契约、执行门禁不变；独立开发脚本迁到 tools/dev，source 指向相应新路径，旧 shell/Python 转发入口不再保留。见 [迁移说明](development/MIGRATION.md)。
- 根密钥配置仍为 config.local.json，未读取输出或改写。依赖清单在 tools/dev/，厂商公共配置在 adapters/wallx/config/，桌面标记配置在 experiments/calibration/config/。标定资产仍在根 calibration/。

## 验证

- `python3 tools/dev/check_layout.py`：13 个明确目录边界差异为空；检查缺失与多余项，不按大致相似判定。Python 必需初始化文件、缓存及隐藏运行目录不参与目录文件名集合比较；config.local.json 是部署私有可选文件，不由检查器生成。
- 本地 `BRIGHT2_VENDOR_ROOT=/tmp/bright2-vendor .venv/bin/python -m unittest discover -s tests -q`：208 项通过，无跳过。包含完整能力契约、几何/运动回归、失败处理、精确目录验收、无第三方依赖发现能力、开发 shell 的 Python 模块目标可导入检查。
- Python 编译、开发 shell 语法和能力文档生成检查通过。验证文件位于 `.build/strict-layout/`。xr 同步后目录检查同为 13 个边界、差异为空，完整回归同为 208 项通过、无跳过。真实只读会话 `s-8d54362f4fe646e1b89a6aab` 的启动、状态、采图、换算、J5 +0.2° 规划、停止和关闭全部通过，executed=false；未发送运动或夹爪命令。`python3 tools/dev/check_layout.py --tree` 可直接打印 xr 实际目录并再次验收。

## 当前缺口

完整骰子业务尚未实现。新运动入口、夹持中定位、带盅与停止响应尚未实机验收；只读规划和离线测试不能替代这些证据。本轮不发送运动/夹爪命令、不调用推理，不安装或重启活动 overlay。原活动 overlay 与本仓库独立，使用 Wall-X 时仍须先核对版本。
