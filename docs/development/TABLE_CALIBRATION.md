# ArUco 桌面坐标只读标定

用户已确认：单个 4×4 ArUco ID 0，黑色外边框 50×50 mm，码面高于桌面 5 mm。参数保存于 `experiments/calibration/config/table-marker.json`。此处假设码面平行于桌面；码的 X/Y 方向由解码后的角点顺序确定，不随画面显示旋转。

在机器人主机直接运行，不需要安装 overlay：

```bash
bash /home/xr/workspace/BRIGHT2/tools/dev/calibrate_table.sh
```

脚本只订阅头部彩色图、CameraInfo、左右臂 PoseStamped 和头部/升降 JointState；不调用云端、控制服务或运动发布接口。采集 30 个有效样本，图像与两臂状态时间差不超过 80 ms，角点用子像素细化，使用 IPPE_SQUARE 保留正深度、朝向相机的解，记录两个候选解的重投影误差。缺少足够有效样本时不生成结果。

## 坐标约定

`T_A_B` 表示将 B 系坐标变换到 A 系。

- 原点：码中心沿码面法线向下 5 mm，落在物理桌面。
- X：解码后标记的右方向；Y：解码后标记的上方向；Z：朝向印刷面外侧。码面朝上平放时 Z 向上。
- `T_camera_table = T_camera_marker @ Translation(0, 0, -0.005)`。
- 图像内网格间隔 50 mm；红 X 箭头 100 mm，绿 Y 箭头 150 mm，蓝 Z 箭头 100 mm。Y/Z 在相机视角中可能接近重合，不能把图像方向当成三维轴方向。

## 现有双臂标定的复用边界

复用厂商 `offline_tcp_projection.py` 的公式：

```text
T_camera_left_neutral  = inverse(M_left_to_head)  @ M_gripper_to_camL
T_camera_right_neutral = inverse(M_right_to_head) @ M_gripper_to_camR
T_neutral_table       = inverse(T_camera_neutral) @ T_camera_table
T_table_tcp           = inverse(T_camera_table) @ T_camera_neutral
                        @ T_neutral_link6 @ T_link6_tcp
```

其中 `T_neutral_link6` 来自 `/left_arm/end_pose` 和 `/right_arm/end_pose`，并校验 frame_id 为相应 `*_arm_neutral`。TCP 偏移来自 `gripper_tcp.yaml`。这些变换复现历史投影程序，但不证明真实抓取中心及命令接口与这套定义完全一致。禁止混用 `external_params.yaml` 中互逆的矩阵。尚未接入控制器的命令坐标转换。

输出保存在 `.build/table-calibration/survey-XXXXXX/`，包含原始头部图、投影图和 `table_calibration.json`；JSON 记录相机内参、30 帧角点/位姿、标定文件 SHA256、头部/升降状态、采样稳定性和候选双臂转换。只写项目结果，不覆盖 `/opt/xr/config/calibration`。

所有结果标记 `status=draft_read_only`、`motion_authorized=false`。图中 TCP 十字属于现有标定的预测投影，不能视为已经验证的抓取点。帧间波动和标记重投影误差是拟合/重复性指标，不是机械臂定位精度。实际使用前仍需多点物理测量或低速验证；本轮没有移动机械臂。头部、升降、底盘、桌子或标记改变后不能直接复用这份静态结果。

## 2026-11-27 验证

- 本地及 xr 原有/新增测试共 48 项通过；新增测试覆盖 5 mm 高度补偿方向、左右臂到同一桌面目标的变换闭环、旋转平均和无效四元数。
- 容器内以合成已知姿态验证真实 OpenCV IPPE 求解，米制尺寸及旋转还原通过，未初始化 ROS。
- 两轮只读实景各采集 30 帧。第二轮产物 `survey-hDnCvH`：平移标准差约 `[0.054, 0.118, 0.567]` mm，最大姿态偏差约 `0.317°`，角点重投影均方根误差均值约 `0.071` px。两轮结果有毫米级差异，不作绝对精度承诺。
