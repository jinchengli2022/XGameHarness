# 当前状态与开发交接

记录日期：2026-11-27，Asia/Shanghai。

## 已完成且有证据的工作

- 阅读用户提供的 52 页《Wallx API + 推理教程》，提取全文并查看第 25 至 28 页的图片参数表。PDF 中部分表格右侧原本就有截断，不能据此补猜缺失内容。
- 登录 `xr-msi-ex001-450`，核对 Docker 容器、启动命令和硬件配置。
- 主机 `/home/xr/workspace/bot_configs/config/hardware_config.yaml` 中，`robot_type=ex001`，左右臂 `end_effector_type=g_gripper`，`slave_type=ex001_6dof_hy_1.0`，`gripper_type=rm001_g1_dvt1`。
- 查看安装客户端的启动入口、API 编解码、状态转换、WebSocket 请求响应处理、同步执行与 RTC 相关代码。
- 在真实 client 容器执行过同步模式 `--dry-run`：`quanta_x1_pro/gripper-g`、`normalization=provided`、双臂模式、32 帧、5 ms 控制周期、7 倍插值、任务 `pick up the dice`。使用占位 API Key。
- 输出明确为 `dry-run: config valid; no ROS services called`。解析后的配置自动补齐 `api_schema=public_v2`、`use_history=true`、`image_wire_format=jpeg`、`camera_resize_align=32`。
- 整理知识到本仓库，保留原始 PDF、可搜索文本和关键源码指纹。
- 2026-11-27 补充 API 输入输出速览及三类历史维护说明，再次只读核对 Task B 自动历史默认值和按连接周期的 reset_history 条件；补充新局、子目标切换、上游重连和任务状态持久化的开发建议。此次只修改文档。

## 尚未验证

- 没有提供或验证真实 Wall-X API Key。
- 没有连接 API 获取 metadata，没有实测响应、网络延迟或服务端当前模型版本。
- 服务端历史窗口、保存字段、保留期限、session_id 隔离、新局重置和重连行为均未做云端验证。
- 没有运行 `--check`、正式同步推理或 RTC 推理。
- 没有检查实时三路图像质量、相机同步情况、末端/TCP 标定或夹爪端点映射。
- 没有驱动机械臂、夹爪、底盘、头或升降，没有执行回零。
- 没有实现 harness、骰子检测、任务状态机、成功判定、录制或回放程序。

`--dry-run` 通过只证明配置构建与校验通过，不证明 API 可达、密钥有效、传感器正常或任务可完成。

## 下一步开发建议

1. 明确第一个骰子任务和完成标准，例如抓取、投掷或读取点数。确认工作台布置、骰子尺寸与可用视角；当前对话没有给出这些条件。
2. 在已有执行环境中提供 API Key，以 `--check` 验证鉴权、协议和延迟，记录实际 metadata。该检查使用合成观测，不代表真实场景效果。
3. 增加只采集/显示真实观测的入口，核对三路图像、左右臂绝对位姿、RPY 与夹爪量程。
4. 将最小同步 harness 放在本仓库：接收 client → 校验/更新指令 → 请求 API → 校验动作 → 返回 client。先使用离线样本或不执行动作的调用验证协议。
5. 在实际任务允许进行实机调试时验证基础动作，再增加任务状态机、骰子识别、失败恢复和实验记录。
6. 同步链路确认后再接 RTC，复用 client 的轨迹队列与延迟估计，避免自己重复维护两套动作时间轴。

## 当前仓库状态

交接前该目录只有 `.git` 初始化内容，没有项目代码或已有提交。交接工作只新增文档和参考资料，未修改容器源码、配置、镜像或服务；提交记录以 `git log` 为准。

后续 agent 应在此处追加实际完成情况，同时更新已过时的描述，不要把本节的建议标为完成。
