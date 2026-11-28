# 严格目录迁移

稳定入口：`bash tools/agent.sh`。原子能力名称、输入 schema、状态码、执行门禁保持原契约。独立开发/实验脚本统一迁移到 `tools/dev/`，例如 `bash tools/dev/keyboard_left_arm.sh`、`bash tools/dev/home_robot.sh --preview`；它们原有默认运动语义保持不变。

旧 Python 转发入口已经移除。实验入口在根目录 `experiments/`；调用方应使用实际实现模块，例如 `experiments.keyboard`、`experiments.shake.wrist_shake`。不再使用 `bright2.keyboard_arm` 或 `bright2.agent.backend`。

能力定义与实现位于 `bright2/capabilities/` 同一领域模块；执行器只管理门禁、生命周期、计划、日志和 RPC。ROS 上下文在 `bright2/adapters/ex001/context.py`，标定计算在 `bright2/core/calibration.py`。

依赖清单移至 `tools/dev/requirements.txt` 和 `tools/dev/requirements-test.txt`。原 config 中的厂商配置/指纹资产位于 `bright2/adapters/wallx/config/`，桌面标记配置位于 `experiments/calibration/config/`。私人配置仍为根目录 `config.local.json`，没有迁移或输出。

`python3 tools/dev/check_layout.py` 对照用户确认的目录树核验 13 个明确列出的目录边界，缺失项和额外项都会失败。省略 Python 必需的 `__init__.py`、缓存和隐藏运行目录；`.build/` 仍保存运行证据。未展开的目录允许各自实现文件。
