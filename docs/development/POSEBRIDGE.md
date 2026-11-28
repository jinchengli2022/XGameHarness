# 骰盅单次定位与只读目标预览

在 xr 主机 `/home/xr/workspace/BRIGHT2` 运行：

```bash
bash tools/dev/request_object_pose.sh --check-config
bash tools/dev/request_object_pose.sh
```

第二条命令采集一张新图并请求 PoseBridge，打印骰盅模型原点在头部光学系、左臂 neutral、右臂 neutral 系中的 XYZ。完整 4×4 变换和 RPY 保存至结果目录。不要求 ArUco，也不要求 Wall-X API Key。程序没有 `--execute` 选项，不使能硬件、不切模式、不回零、不控制夹爪；仅在配置目标后调用只读规划服务。

## 默认行为与配置

持久配置只读项目根目录 `config.local.json` 的 `posebridge` 段。旧文件没有这一段时使用 `config.example.json` 中的默认值；根目录配置不存在也可使用默认值。不读取 home 下的旧配置，不修改现有私有配置。查看模板时只把 `posebridge` 段合并进现有文件，保留已有密钥和其他设置；私有文件保持 0600、Git 忽略。

| 参数 | 默认值 | 含义 |
|---|---|---|
| `client_root` | `/home/xr/code/PoseBridge_OneTime` | 外部客户端目录 |
| `server` | `http://127.0.0.1:8766` | xr 主机服务隧道地址 |
| `timeout_s` | 90 | 单次 HTTP 超时，最大 120 秒；取帧等另有有界等待 |
| `max_pose_age_s` | 15 | 返回/预览完成时允许的最大观测年龄，最大可配 60 秒 |
| `frame_id` | `camera_head_front_color_optical_frame` | 预期光学坐标系 |
| `arm` | `left` | 配置 TCP 目标时预览的单臂 |
| `target_offset_object_m` | `null` | 物体坐标系中的 TCP 目标位置，三维米数；null 表示未配置 |

15 秒是第一版只读预览的初始时效门限，不代表目标在此时间内一定没移动，不可当作实机执行有效期。原始检测分数、内点数和重投影误差保留用于评估，没有把未经验证的质量阈值写成抓取保证。

默认输出 `TCP 目标：未配置`。配置物体坐标中的三维偏移后，才计算目标、单臂逆解及一段到目标的平滑轨迹。例如以下 **仅用于几何诊断**，零偏移是模型原点，不表示抓取点已定义：

```bash
bash tools/dev/request_object_pose.sh --arm left --target-offset-object 0 0 0
```

CLI 选项只作用于本次，不写入持久配置。没有预览后执行或重放旧轨迹的接口。退出码 0 表示有效观测（或轨迹预览）完成；2 表示未检测到、位姿不可用或无合格逆解；1 表示配置、相机、传输、机器人状态或其他检查失败。

## 数据流与坐标

主机 `bright2.adapters.posebridge.client` 调用原 `scripts/request_pose.py`，保留原客户端的取帧、HTTP 及网页回执逻辑；GPU 服务仍由外部项目维护，本入口不自动 start/pause 服务。主机将非秘密 PoseBridge 配置和本次 JSON 送入容器临时目录，`bright2.adapters.posebridge.preview` 完成检查、转换和可选规划，退出时取回报告并删除临时工作目录；传输失败时保留容器目录供排查，并且不把完成但未取回结果的运行报告成成功。不修改厂商代码，不安装 overlay，不重启服务。旧 Wall-X 手动入口已退役；当前入口只读取根目录配置中的 posebridge 段。

`T_A_B` 把 B 坐标转换到 A，位置单位米；RPY 为弧度，约定 `Rz(yaw) @ Ry(pitch) @ Rx(roll)`。头相机 X 右、Y 下、Z 前，不能把相机 Z 当桌面向上。

```text
T_neutral_object = inverse(T_head_neutral_candidate) @ T_head_object
p_neutral_tcp = T_neutral_object @ [offset_object_x, offset_object_y, offset_object_z, 1]
```

采用当前 ArUco 到位流程使用的 `calibration/head-camera-pairs-20261127.json` 候选映射。`neutral` 是已有末端反馈参考系，不称为物理安装基座。物体朝向用于旋转配置偏移；工具朝向使用当前 TCP 朝向作为参考，沿用位置优先且到位朝向最多调整 10° 的逆解。TCP 到 link6 的补偿、关节限位及轨迹重定时复用现有实现。

模型原点、轴向、实际尺寸、对称歧义以及适合夹持的位置仍需确认。当前输出是模型定位结果，不证明物理抓取精度。标定和厂商 TCP 的现有限制继续适用；规划场景可能不包含真实桌面和骰盅。

## 只读检查

- 入口共用 `/tmp/bright2-aruco-reach.lock`，与其他项目运动/规划入口互斥；要求当前 mode=1、ready=true。不会为了满足条件主动停机或切换模式。
- 身体须处于项目标定位：lift=0.40 m、head pitch=0.24/yaw=0。推理等待及规划时持续处理 ROS 反馈，拒绝身体偏离或双臂相对起始变化超过 0.015 rad；IK/重定时在计算线程运行，主线程继续检查状态。状态和反馈超时采用现有门限。
- 校验响应状态、骰盅类别、请求 ID、有限刚体矩阵、正深度及时间戳。失败不沿用旧观测。仅 `estimated` 产生位姿。
- 返回图像必须晚于本次初始快照，并匹配同时间戳 CameraInfo；机械臂/关节反馈最大相差 80 ms。检查内参、畸变模型、图像尺寸和厂商标定源文件 SHA256。采集时的反馈与当前反馈都要符合静止要求。
- 观测年龄使用本机单调时钟及独立订阅的 CameraInfo 接收时间检查，并同时检查客户端报告的采集延迟；这是接收时间尺度，不声称传感器曝光时刻的精密延迟。规划完成后再检查时效。物体在等待期间是否移动无法仅靠机器人反馈判断，因此报告不授权运动。
- 默认只转换位姿；目标配置后检查 URDF 正解与 neutral 反馈一致，再做逆解、MoveIt 规划和平滑重定时。失败报告使目标失效，不显示成可用预览。

## 输出与维护

每次使用新目录 `.build/posebridge/run-*/`，主要文件：

- `response.json`：本次服务响应，包括请求 ID、质量指标和延迟，可与 PoseBridge 历史网页核对。
- `preview.json`：坐标、目标状态、捕获时反馈/时间差、标定哈希、可选 IK/轨迹和诊断。固定 `executed=false`、`motion_authorized=false`。
- `client-source.json`：此次外部客户端三个文件的 SHA256，记录版本，不代表服务端模型版本已固定。
- `settings.json`：仅 PoseBridge 非秘密配置；`worker.log` 和可选 `host-error.json`：工作进程和主机异常。

原始外部错误正文不记录，以免带入任意服务端内容；记录退出码及可识别的 HTTP 状态。原始成功响应仍在本地 `.build`，不提交 Git。服务未 ready 时只报告失败，由原项目入口管理服务生命周期。

离线回归：

```bash
BRIGHT2_VENDOR_ROOT="$PWD/.build/vendor-snapshot" .venv/bin/python -m unittest discover -s tests -v
```

真实感知、只读规划及尚未验证事项见 [STATUS](../STATUS.md) 最新记录。真实感知成功不等于物理定位精度或夹取成功。
