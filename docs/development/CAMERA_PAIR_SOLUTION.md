# 2026-11-27 多位置求解与实机验证路径

## 保存的结果

机器人主机持久文件：`/home/xr/workspace/BRIGHT2/calibration/head-camera-pairs-20261127.json`。本地工作区同步保存同名文件；没有覆盖 `/opt/xr/config/calibration`。

来源：`session-20261127-222046-819201`，12 个位置 × 5 帧。位置 1/2/3/5/6/7/9/10/11 共 45 帧用于拟合，位置 4/8/12 共 15 帧独立验证；所有样本通过记录和几何质量检查，没有按验证结果筛掉位置。固定现有内参，针孔头相机和鱼眼手腕相机分别使用对应畸变模型。左右各自联合优化一个相机间变换和每帧标记位姿，soft-L1 稳健损失、按位置平衡权重。验证位置完全不参与优化。

| 独立验证指标 | 左侧 | 右侧 |
|---|---:|---:|
| 头部 → 手腕角点 RMSE 平均 | 0.768 px | 0.622 px |
| 头部 → 手腕角点 RMSE 最大 | 1.663 px | 1.463 px |
| 手腕 → 头部角点 RMSE 平均 | 1.290 px | 3.689 px |
| 手腕 → 头部角点 RMSE 最大 | 1.843 px | 8.683 px |
| 独立 PnP 标记中心三维分歧平均 | 1.478 mm | 4.470 mm |
| 独立 PnP 标记中心三维分歧最大 | 2.442 mm | 9.457 mm |

三维分歧不是外部真值误差，更不是机械臂到位误差。双向像素指标不同，受相机分辨率及独立单目 PnP 不确定性影响。训练码中心范围（头部光学坐标，米）：X -0.0844～0.0438，Y -0.2194～-0.1026，Z 0.6126～0.7199；不能据此声称整个工作空间都已验证。

`pairs.left/right.T_head_camera` 把对应手腕相机的 XYZ 映射到头部光学坐标，单位米。`T_right_camera_left_camera` 把左相机坐标映射到右相机。仅适用于采集时的双臂/头部配置；头部光学坐标通常 x 向图像右、y 向下、z 沿镜头前方，不能把其 z 直接当作桌面向上。

`robot_mapping_candidate` 额外给出复用历史手眼/TCP 参数时推导的候选机械臂映射，明确标记 `executable=false`。该映射在采集姿态一致并不能独立证明历史手眼参数正确：

```text
C = T_link6_camera（沿用未独立验证的厂商参数）
F0 = T_neutral_link6（标定时的反馈）
A_candidate = T_head_camera_measured @ inverse(C) @ inverse(F0)
T_head_camera(t) = A_candidate @ T_neutral_link6(t) @ C
```

## 复现求解

在机器人仓库运行，不需要 install、密钥或启动机器人：

```bash
bash tools/dev/solve_camera_pairs.sh \
  .build/camera-pair-sessions/session-20261127-222046-819201
```

自动生成新结果目录，已有输出目录拒绝覆盖。详细帧级指标、源数据 SHA256 和各验证位置最差帧叠加图已存于 `.build/camera-pair-solutions/session-20261127-222046-819201-final/`。代码入口 `bright2/solve_camera_pairs.py`。专门的 OpenCV/SciPy 测试在现有容器中显式运行 `tests/opencv_camera_pairs.py`；本地无 OpenCV，不把跳过计为通过。

算法接口参考：[SciPy least_squares](https://docs.scipy.org/doc/scipy/reference/generated/scipy.optimize.least_squares.html)、[OpenCV fisheye](https://docs.opencv.org/4.13.0/d2/d14/namespacecv_1_1fisheye.html)。

## 真正的实机测试怎么做

此次仅求解、保存和读取控制配置，没有执行机械臂动作。后续测试应验证物理到位，不能只看图像叠框或指令发布成功。

1. **确认命令坐标与零位移保持。** 当前反馈为 `left/right_arm_neutral`；活动 `/dual_arm_cartesian_controller` 参数为 `base_frame_id=base_link`、末端 `left/right_arm_link6`、`is_use_relative_pose_command=false`。厂商客户端发布 `PoseStamped` 时没有填 frame_id。这些信息尚不足以确认控制器内部如何解释 neutral 和 base_link，需核对控制器实现/厂商定义，再做有人工急停保障的原位保持检查。不能直接将相机 XYZ 或 neutral XYZ 发布给控制器试错。
2. **单臂短距离点动。** 空旷位置、另一臂保持；姿态不变，先 5～10 mm 单轴低速移动并返回，逐轴核对实际方向、尺度、反馈跟踪和停止行为。先左后右。这里需要已确认语义的直接笛卡尔测试入口；当前推理启动脚本不能替代这个入口。
3. **验证运动后的相机链。** 标记和头部固定，机械臂小幅改变位置与朝向，记录同步图像和末端反馈，检查上式预测的标记投影与独立观测是否一致。若偏差随臂姿态明显变化，需要进一步手眼标定，不能靠修改一个固定相机外参补偿。
4. **视觉目标悬停。** 上述检查通过后，将码平放到清空的桌面，明确桌面法线；先让一侧夹爪 TCP 到码中心上方约 50 mm 的悬空点，保持已验证的工具朝向，不接触桌面、不夹取。目标从物体/桌面坐标转换到真正的控制器参考系，并做 TCP 到 link6 的补偿；不能使用头部相机 z 轴冒充桌面高度。
5. **独立量测。** 用尺、指针或已知几何基准测量实际 TCP 的横向和高度偏差；多个位置重复、先单臂再另一臂。控制器反馈闭环只能验证跟踪，不能单独证明视觉到物理目标的绝对精度。

后续已新增 [ArUco 顺序测试入口](ARUCO_REACH.md)：使用 URDF 逆解和厂商关节轨迹规划，默认只读预览，显式 `--execute` 才运行。用户后来选择零偏移而非悬停，并指定身体 home。接口和真实只读规划已验证，尚未验证物理运动与到位效果；不能把此入口的实现视为手眼/TCP 精度验证完成。
