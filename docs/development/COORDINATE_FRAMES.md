# 固定头部相机与双臂的只读坐标接口

头部相机与两臂基座保持固定，统一使用 `head_camera` 光学系作为根：X 向画面右、Y 向下、Z 向前，位置单位米。RPY 单位弧度，约定 `Rz(yaw) @ Ry(pitch) @ Rx(roll)`。内部使用刚体矩阵，奇异位置返回一组等价 RPY，不依赖欧拉角分量直接加减。

`bright2.coordinate_frames.FrameSnapshot` 提供：

- `transform_point(point, from_frame, to_frame, timestamp=...)`
- `transform_pose(matrix, from_frame, to_frame, timestamp=...)`
- `preview_tcp_target(matrix, from_frame, arm, timestamp=...)`：只算 neutral 系下的 link6 几何目标，补偿 TCP 偏移；不调用控制器，不证明可达性，也不是已确认可直接下发的控制命令。

帧名：`head_camera`、`left_camera`、`right_camera`、`left_neutral`、`right_neutral`、`left_link6`、`right_link6`、`left_tcp`、`right_tcp`。`*_neutral` 是现有反馈定义，不能直接称为物理机械臂安装基座。

## 变换链及限制

沿用已审阅厂商投影代码的矩阵方向，以左侧为例：

```text
T_head_neutral = inverse(M_left_to_head) @ M_gripper_to_camL
T_head_link6(t) = T_head_neutral @ T_neutral_link6(t)
T_head_camera_left(t) = T_head_link6(t) @ inverse(M_gripper_to_camL)
T_head_tcp(t) = T_head_link6(t) @ T_link6_tcp
T_destination_source(t) = inverse(T_head_destination(t)) @ T_head_source(t)
```

相机到 neutral 及 link6 到手腕相机/TCP 为固定关系，末端位姿来自实时反馈。脚本验证刚体矩阵、帧名及时间戳，不把移动手腕相机误当成固定相机。每个实例代表一个采集时刻；不接受拿旧快照去查询另一时刻。RGB 像素不是三维点，仍需深度、已知尺寸或其他三维定位来源。

原厂手眼与 TCP 参数目前仍待物理验证。本功能没有逆解、轨迹规划、碰撞检查或运动执行。头部、升降、底盘或机械臂安装关系变化后，需要重新核对固定外参。标定质量不由数学往返一致性自动决定。

## 机器人上运行

```bash
# 获取同步的三路图像、机械臂反馈，预测 ArUco 在另外两路图像中的位置。
bash /home/xr/workspace/BRIGHT2/tools/dev/inspect_frames.sh

# 只转换三维点，不移动机械臂；以下数值仅用于检查。
bash /home/xr/workspace/BRIGHT2/tools/dev/inspect_frames.sh \
  --from-frame head_camera --to-frame right_neutral --point 0 0 0.6

# 转换完整位姿：XYZ（米）+ RPY（弧度）。
bash /home/xr/workspace/BRIGHT2/tools/dev/inspect_frames.sh \
  --from-frame left_camera --to-frame right_camera --xyzrpy 0 0 0.3 0 0 0
```

不需 install、不读密钥、不启动推理。只读订阅三路相机及双臂、头部、升降状态；图像与机械臂样本最大时间差为 80 ms。输出在 `.build/frame-inspection/snapshot-XXXXXX`，包含各相机原图/投影图以及 `frames.json`。青色框是使用现有变换预测的位置，绿色框是该视角独立检测到的位置。手腕使用标定文件声明的鱼眼模型及 640×480 内参；头部使用当前 CameraInfo。

当头部看到 ID 0 / 50 mm 标记时，计算该标记在另外两个视角的预测投影；只有对应相机也独立检测到完整标记，才能计算跨视角角点误差。头部自身的重投影误差不是跨视角验证结果。

## 当前实测与下一步

第二个位置验证：固定上一轮测量变换，8 组新图像平均投影误差左 1.665、右 0.499 px，原有链路左 92.763、右 96.672 px。标记估计位置移动约 63 mm，主要沿头部相机深度方向。各相机独立 PnP 的标记中心转换后平均分歧左 2.89、右 8.18 mm，不能以低像素误差代替三维精度指标。结果保存在 `.build/camera-pair-analysis/validation-20261127-221326/`，没有重新拟合新位置、应用标定或驱动机械臂。双臂反馈未变，头部反馈有微小变化并已记录。仍需扩大空间采样范围并核对动态手眼/TCP 链路。

2026-11-27 后续：用户将码放到左侧后，三路同时完整检测成功，8 组图像已保存（xr 清单 `.build/frame-inspection/pair-batch-20261127-220737.json`）。新增 `bright2.camera_pair_analysis` 对保存的快照进行离线分析，正确处理手腕鱼眼畸变。运行方式为在包含 OpenCV ArUco、NumPy 的环境中执行 `python3 -m bright2.camera_pair_analysis --snapshots <至少六个快照目录> --output <新结果目录>`；不订阅 ROS、不调用运动接口。当前固定使用本次 50 mm / ID 0 标记。

本批前 4 组拟合、后 4 组验证：原有变换的角点误差约左 96、右 99 px；新测量的留出误差均值左 0.463、右 0.571 px。右侧三维平移估计各轴标准差达 7.93/13.96/9.26 mm，说明单个小平面码仍有明显深度/朝向不确定性。重复帧不能代替不同空间位置的验证。这批结果位于 `.build/camera-pair-analysis/batch-20261127-220737/`，仅代表采样时的手腕姿态，没有应用到 `FrameSnapshot` 或机器人。下一步应移动码而保持相机/双臂不动，检查候选变换在另一位置的投影；不能把本次常量外参用于随后运动中的手腕相机。

以下为此次采样前的记录：

2026-11-27：本地/xr 53 项测试通过；只读实景快照 `snapshot-M5xK6B` 成功，头部检测到标记，两个手腕相机均未检测到完整标记。因此没有获得左右跨视角误差，状态保留 `unverified_geometry_only`、`motion_authorized=false`。

人工检查投影图发现明显错位：左腕青色预测框位于墙面/桌边附近，实际可见的部分标记在更下方桌面处。缺少完整角点所以不报告精确像素误差，但不能将当前链路视为可用标定。需核对历史标定适用的头部/机械臂参考姿态、neutral 定义、相机模型/图像坐标及矩阵方向；尚不能归因于单个参数。右腕实际码被遮挡，不作独立误差结论。

下一步需将同一个标记分别放到头部＋左手相机、头部＋右手相机同时清晰可见的位置，保持拍摄时静止，进行多位置的交叉投影验证。标记可拿起或移动，头部相机及机械臂基座保持固定。验证通过后，再核对真实 TCP 和控制器命令坐标语义，最后进行低速、小距离的实机运动验证；不可直接以当前几何结果替代这些步骤。
