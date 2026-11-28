# 开发与维护

真机目录 `/home/xr/code/harness`；容器 `ex001_client-robot_client-1`。先读根目录 AGENTS 和 docs/STATUS.md。

## 离线检查

```bash
PYTHONPATH="$PWD/src" BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" .venv/bin/python -m unittest discover -s tests -v
python3 tools/dev/check_layout.py
python3 tools/dev/generate_capabilities.py --check
git diff --check
```

厂商快照缺失时，可用 `bash tools/dev/snapshot_vendor.sh .build/vendor-snapshot` 从现有容器只读复制。测试使用伪硬件/真实厂商函数源代码，不是实机运动验收。

## 入口

- `bash tools/agent.sh list/describe/doctor`：发现能力及只读环境诊断。
- `bash tools/dev/keyboard_left_arm.sh`：保留左臂人工调试；默认预览，实际交互需显式 --execute 和 TTY，使用共用运动/夹爪内核。
- `bash tools/dev/home_robot.sh --dry-run`：仅厂商版本检查；--preview 连接做只读规划；无参数默认实际项目回零，不用于会话退出。
- `bash tools/dev/request_object_pose.sh --check-config`：配置校验；普通调用会实际请求定位并运行只读预览，无运动授权。
- `bash tools/dev/capture_camera_pairs.sh`、`solve_camera_pairs.sh`、`inspect_frames.sh`：相机标定维护，参见同目录相机/坐标说明。

运行日志在 .build/；图谱在被忽略的 graphify-out/。修改源码后已有会话拒绝混用 source_id，应按负载状态正常结束，不强杀或重启。

旧手动推理源码与安装工具已退役。当前运行的厂商服务和旧 overlay 未被此清理修改，历史部署可在 fd60e08 查阅。厂商退出回零政策仍保持；需要维护已部署 overlay 时先单独确认源码和部署方案。

## Python 依赖与离线标定测试

`tools/dev/requirements.txt` 声明运行时 NumPy、SciPy、PyYAML；测试文件引用同一基础清单。相机标定和独立 PoseBridge 目标预览还需 OpenCV（含 ArUco），单独声明在 `tools/dev/requirements-vision.txt`。
ROS、MoveIt、protocol 消息和厂商客户端由现有 EX001 容器及 `/opt/xr/setup.bash` 提供，不用 pip 替换。容器命令必须先 source 该环境；裸 python3 不代表机器人运行环境。不得将 headless/contrib 包叠装到已部署厂商环境中。新建离线环境可以使用上述清单。

多位置标定还需显式运行 `PYTHONPATH="$PWD/src" python3 -m tools.dev.opencv_camera_pairs`：用合成图像点验证针孔/鱼眼拟合、验证集隔离和路径检查，不调用机器人。普通 unittest discover 不自动包含这组 OpenCV 测试。
