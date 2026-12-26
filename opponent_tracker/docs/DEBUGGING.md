# opponent_tracker 现场调试手册

适用环境为本工作区的 ROS 2 Humble、MID-360 和 Point-LIO。以下数值取自 [tracker.yaml](../config/tracker.yaml)，显示配置见 [tracker.rviz](../config/tracker.rviz)。现场以实际加载的参数为准。距离用 m，时间用 s，另有标注的除外。

**现场先找目标第一次消失的环节。** 车辆依次看 `02 → 04 → 05 → 06 → 07`，己方传递区看 `02 → 04 → 08 → 09`。`01` 用于核对地图，`03` 用于找被差分删掉的点，`04b` 显示分流后被局部几何过滤删掉的车辆分支点。台面可见性直接查 `02` 对应的点云。

| 现场现象 | 先看哪里 |
|---|---|
| 第一次到现场或修改参数未生效 | [启动与配置](#startup) · 分终端启动并核对参数来源 |
| 找不到图层或想单独显示某一步 | [RViz 01～09](#rviz) · 对照话题名、显示颜色和默认开关 |
| 打开 RViz 后桌面卡顿，甚至还没有雷达输入 | [RViz 渲染负载](#render) · 先取消勾选 01，再对比只运行跟踪节点 |
| 只有先验地图，车辆话题一直发空数组 | [运动补偿与同步](#motion) · 对比 `/cloud_registered_body` 和 `/transfer_zone` 的频率 |
| 移动时墙变厚、转弯后出现整面残墙 | [补偿对照实验](#comparison) · 单看 01、02，再看 04 |
| 当前帧能看见目标，差分后不见了 | [背景差分](#diff) · 交替看 03、04 |
| ROI 有一大团点，却没有簇，或者一个物体分成两簇 | [分流与聚类](#cluster) · 检查单格点数和相邻有效格 |
| 有车辆簇，没轨迹，或者坐标跳变 | [Tracker](#tracker) · 对照 06 的分类和同 ID 的关联日志 |
| 台面一直 UNKNOWN，或者有块时位置不准 | [传递区](#transfer) · 看 08、09、覆盖率和 `z_max` |
| 发布卡顿、延迟大 | [耗时与发布频率](#timing) · 分开查等待、计算和定时发布 |
| 要复测同一段运动或保存证据 | [录制与回放](#record) · 记录输入、参数和终端日志 |
| 准备整套实地验收 | [现场测试清单](#checklist) · 按表逐项记录 |

<a id="startup"></a>
## 1. 启动与配置确认

每个新终端先加载环境。本机的 Livox 驱动在独立工作区。

```bash
source /opt/ros/humble/setup.bash
source ~/livox_ws/install/setup.bash
source ~/point_lio/install/setup.bash
cd ~/point_lio
```

改过 C++、接口、launch 或需要更新安装目录中的 RViz 配置时，在 `~/point_lio` 执行以下命令。只改下文显式传入的源码 YAML，重启跟踪节点即可。

```bash
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --packages-up-to opponent_tracker --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

### 1.1 实车启动顺序

先确认己方 BR 的启动位置、朝向和定位配置。[BR 定位](../../br_dt35_pointlio/launch/br_dt35_bringup.launch.py) 默认从内侧格启动，蓝方中心为 `(-5.15, -4.35)` m。[TR 定位](../../tr_dt35_pointlio/launch/tr_dt35_bringup.launch.py) 默认从贴围栏的角落格启动，蓝方中心为 `(-5.15, -5.15)` m。两包的重试区和融合区也有区别。实车按车型选择定位包，并核对实际摆放位置。两个包都会发布 `map → base_link`，只运行一套。

**整车一键启动**。首次使用需先构建所选的定位包，例如 `colcon build --packages-up-to br_dt35_pointlio opponent_tracker`。两个入口执行同一份 [启动脚本](../../start.bash)，以下命令只选一条，避免重复启动。

```bash
~/point_lio/start.bash                          # 默认 BR，关闭跟踪器 RViz
TRACKER_RVIZ=true ~/point_lio/src/start.bash    # BR，并打开跟踪器 RViz
DT35_MODEL=tr ~/point_lio/src/start.bash        # 复现 TR 启动格和相应融合规则
```

图形桌面依次打开 Livox、Point-LIO、定位、跟踪器、[定位监视器](../tools/localization_monitor.py) 五个终端。前两次等待各 3 秒，可设 `STARTUP_DELAY`。跟踪器显式读取源码 `config/tracker.yaml`。启动脚本主终端出现提示后，直接输入 `stop` 并回车，脚本会停止所有节点并自动关闭其它终端，不需要再逐个按 Ctrl+C。无图形终端时自动关闭跟踪器 RViz，前四路日志写入 `~/ros2_logs/时间戳/`，同样在主终端输入 `stop` 停止整组。

`TRACKER_RVIZ=true` 只控制 opponent_tracker 的 RViz。脚本仍将 Point-LIO 的 `rviz:=false` 固定关闭，以避免同时打开两套大点云显示造成卡顿。

**只看定位**。上游已启动时，加载环境后运行 `python3 ~/point_lio/src/opponent_tracker/tools/localization_monitor.py br`，使用 TR 时末尾改为 `tr`。终端每秒最多刷新 5 次，显示每路最近收到的值，超过 1 秒无新消息标为断流。各行接收时间独立，不宜直接相减。

| 话题 | 读数含义 |
|---|---|
| `/aft_mapped_to_init` | Point-LIO 的 `camera_init` 系 IMU 位置和四元数换算的 yaw |
| `/global/chassis_odom` | 定位包最终的 `map` 系底盘 XYZ 和底盘 X 轴 yaw，车头沿底盘 +Y，航向为 yaw 加 90° 后归一化。即使本帧未触发 DT35 纠偏，仍可有此输出 |
| `/dt35/ranges` | 原始通道 0～7，米换算为毫米。缺失或无效值显示 `--`。当前定位只启用 4～7 路 |
| `/dt35/pose` | DT35 解算区域、有效性和原因，`yaw_fixed=true` 表示沿用雷达航向，仅解算 XY |

BR 蓝方地面启动格与原 TR 角落格的 Y 坐标相差 **0.80 m**。BR 蓝方重试区中心在 L1 的 `(2.65, -1.85)` m，`br_fusion` 只覆盖 L1 局部区域。上台后不能假设 DT35 始终有新的纠偏。详见 [场地配置](../../br_dt35_pointlio/config/field_layout.yaml)。

**分别启动**。两套启动文件当前均配置 `START_LIVOX=False`、`START_POINT_LIO=False`、`PUBLISH_TF=True`。以下四条命令各占一个终端。已有上游运行时跳过对应步骤，避免重复发布。

```bash
# 终端 1，雷达驱动
ros2 launch livox_ros_driver2 msg_MID360_launch.py

# 终端 2，Point-LIO
ros2 launch point_lio mapping_mid360.launch.py rviz:=false

# 终端 3，BR 场地定位和 map → base_link
ros2 launch br_dt35_pointlio br_dt35_bringup.launch.py
# 复现以前使用 TR 定位的测试时，改用下面这条命令
# ros2 launch tr_dt35_pointlio tr_dt35_bringup.launch.py

# 终端 4，跟踪、传递区检测和 RViz，直接读取源码 YAML 并保存终端输出
mkdir -p ~/point_lio/tracker_logs
ros2 launch opponent_tracker tracker.launch.py rviz:=true \
  params_file:="$HOME/point_lio/src/opponent_tracker/config/tracker.yaml" \
  2>&1 | tee "$HOME/point_lio/tracker_logs/tracker_$(date +%Y%m%d_%H%M%S).log"
```

- 当前默认蓝方 `isRed: false`。切换红方时，确认定位包 `TEAM_COLOR`、初始位姿和实际场地一致，跟踪包用 `isRed: true` 或在第 4 条命令的管道前加 `isRed:=true`。两个包的阵营配置相互独立。
- `params_file` 省略时读取安装目录中的 YAML。显式 `isRed:=...`、`voxel_size:=...`、`background_dilation:=...` 优先于 YAML。`prior_map_path` 默认指向安装目录 `maps/XYZI.pcd`，换图用 `prior_map_path:=/绝对路径/地图.pcd`。
- `rviz:=true` 启动窗口，`debug.rviz: true` 允许发布显示数据。仅启动窗口还需要对应的发布开关。单独开窗口可用 `rviz2 -d "$HOME/point_lio/src/opponent_tracker/config/tracker.rviz"`。
- 参数在节点构造时读入。调参请改 YAML 后重启第 4 个终端的节点，避免运行中 `ros2 param set` 的回读值与算法内部缓存不一致。

### 1.2 启动日志和参数回读

当前蓝方配置的模拟运行输出如下，省去了 ROS 日志前缀。

```text 
RViz 先验地图 1543721 → 61213 点，显示体素 0.050 m
点云提取器已初始化，己方蓝方，差分体素 0.050 m，背景膨胀 2 格，车辆栅格 0.070 m，块栅格 0.040 m
车辆聚类：每格至少 1 点，至少 3 个连通格，整簇至少 10 点
逐点运动补偿已开启，里程计 /aft_mapped_to_init
订阅 /cloud_registered_body，IMU 在 base_link 中的位置 (0.20580, 0.10023, 0.00288) m
```

这些日志只能确认初始化完成。看到点云摘要或 `/transfer_zone` 帧时间递增，才能确认点云走过了转换和检测。出现 `load prior map failed` 或 `prior map empty` 时检查 PCD 路径和内容。参数校验失败会输出 `FATAL` 并结束进程，先看该行指出的参数。

```bash
ros2 pkg prefix --share opponent_tracker
ros2 node info /vehicle_tracker_node
ros2 param get /chassis_odom_global mount_yaw_deg
ros2 param get /vehicle_tracker_node body_transform.mount_rpy_deg
ros2 param get /vehicle_tracker_node isRed
ros2 param get /vehicle_tracker_node prior_map_path
ros2 param get /vehicle_tracker_node debug.prior_voxel_size
ros2 param get /vehicle_tracker_node motion_undistortion.enabled
ros2 param get /vehicle_tracker_node extraction.voxel_size
ros2 param get /vehicle_tracker_node extraction.background_dilation
ros2 param get /vehicle_tracker_node extraction.geometry.enabled
ros2 param get /vehicle_tracker_node extraction.vehicle_cluster.grid_size
ros2 param get /vehicle_tracker_node extraction.vehicle_cluster.min_grid_points
ros2 param get /vehicle_tracker_node extraction.vehicle_cluster.min_grid_nums
ros2 param get /vehicle_tracker_node extraction.vehicle_cluster.min_cluster_points
ros2 param get /vehicle_tracker_node extraction.block_cluster.grid_size
ros2 param dump /vehicle_tracker_node
```

定位的 `mount_yaw_deg` 与跟踪器 `body_transform.mount_rpy_deg` 的第三项都应为 `90.55`°。代码内部已处理轴系转换。检查 L1 定位时，若 `/dt35/pose` 中 `yaw_fixed` 为 `true`，该次解沿用了雷达航向，`valid=true` 不能说明已修正航向。

若改成 `0.02` 却看到 `0.5`，先核对完整参数名。`extraction.voxel_size` 控制本包三维差分，两个 `grid_size` 控制二维聚类，Point-LIO 的 `filter_size_surf` 等属于另一节点。再查工作区、启动覆盖项、YAML 根键 `vehicle_tracker_node.ros__parameters` 和是否存在重名节点。

### 1.3 输出开关

以下是 `vehicle_tracker_node.ros__parameters` 下的配置片段。

```yaml
debug:
  enabled: true
  rviz: true
  prior_voxel_size: 0.05
  tracker: true
  transfer: true
  timing: true
  log_interval_ms: 1000
```

| 配置 | 影响 |
|---|---|
| `enabled` | 调试总开关。关掉后停止调试图层、周期摘要、关联日志和计时，保留初始化、异常警告及两个决策话题 |
| `rviz` | 控制可视化发布器。关闭后仍可记录关联、覆盖率和耗时 |
| `prior_voxel_size` | 01 先验图显示体素边长，单位 m。`0.05` 表示 5 cm，`0.0` 显示原图。只在启动时处理一次 |
| `tracker` | 各 ID 的初始化、关联、漏检、重置日志。07 单独受 `rviz` 控制 |
| `transfer` | 完整台面覆盖率和 08、09 的数据。关闭后摘要仍有状态与簇位置，判空仍检查台面 |
| `timing` | 分阶段均值和整帧峰值 |
| `log_interval_ms` | 正整数。默认约每秒一次，短时可设 `1` 接近逐帧打印。状态变化和重置会额外触发 Tracker 日志 |

周期统计由成功转换的点云驱动。无新帧时不会定时打印空摘要。摘要和覆盖率取打印时这一帧，耗时取一个统计窗口。日志前缀时间表示打印时刻，精确对帧用消息 `header.stamp`。

<a id="motion"></a>
## 2. 运动补偿和 map 坐标转换

### 2.1 先确认三路输入

```text
/cloud_registered_body  帧尾时间 + 每点 curvature(ms) ──┐
/aft_mapped_to_init     camera_init 下的 IMU 轨迹 ─────┤→ 帧内插值与补偿
/tf                     帧尾 map ← base_link ─────────┤
body_transform          固定 base_link ← body ────────┘→ map 当前帧 02
                                                        ├→ 先验差分 → ROI 分流 → 车辆 / 块
                                                        └→ 台面覆盖率检查
```

下面带 `hz` 和 `tf2_echo` 的命令会持续输出，分别执行，用 `Ctrl+C` 结束单项观察。

```bash
ros2 topic info /cloud_registered_body -v
ros2 param get /laserMapping point_filter_num
ros2 topic echo /cloud_registered_body --once --field header --qos-reliability best_effort
ros2 topic echo /cloud_registered_body --once --field fields --qos-reliability best_effort
ros2 topic echo /aft_mapped_to_init --once --no-arr --qos-reliability best_effort
ros2 run tf2_ros tf2_echo map base_link
ros2 topic hz /cloud_registered_body --window 50
ros2 topic hz /aft_mapped_to_init --window 50
ros2 topic hz /transfer_zone --window 50
```

| 输入 | 本包要求 | 排查重点 |
|---|---|---|
| `/cloud_registered_body` | `sensor_msgs/msg/PointCloud2`，`frame_id=body`，帧尾时间正。开启补偿时需要有效 `curvature` | 已完成 LiDAR 到 IMU/body 的外参变换。检查 `/laserMapping` 的 `publish.scan_publish_en`、`publish.scan_bodyframe_pub_en` 为 true，`odom_only` 为 false |
| `/aft_mapped_to_init` | `nav_msgs/msg/Odometry`，`header.frame_id=camera_init`，`child_frame_id=aft_mapped`。位姿有效且时间覆盖扫描 | 当前 MID-360 配置 `odometry.publish_odometry_without_downsample=false`，使用帧尾位姿。10 Hz 点云通常约对应 10 Hz 帧级里程计，实测为准。开启高频输出时用当前点时间 |
| TF `map ← base_link` | 能在点云帧尾时刻查询到底盘位姿 | 当前来源为 `laser_ctrl`。`tf2_echo` 能看到最新变换，也可能查不到某个历史帧，仍需查超时警告 |

`/transfer_zone` 每成功处理一帧发一次，即使为 `UNKNOWN` 也发布。它适合拿来和输入频率比较。`/tracked_vehicles` 独立定时发布，空数组也会发，单看 40 Hz 无法判断点云是否正常。

**`/cloud_registered_body` 不是雷达原始全量点云。** 当前 [MID-360 启动配置](../../9000_point_lio_ros2_Mid-360/launch/mapping_mid360.launch.py) 设置 `point_filter_num=3`。[Livox 预处理](../../9000_point_lio_ros2_Mid-360/src/preprocess.cpp) 在线号、标签检查后每 3 点取 1 点，再检查盲区和坐标变化，所以不能按原始点数精确除以 3。[body 发布函数](../../9000_point_lio_ros2_Mid-360/src/laserMapping.cpp) 使用 `feats_undistort`，不是定位用的 `feats_down_body`，没有再经过 `filter_size_surf=0.5` 的体素滤波。跟踪器的 `debug.prior_voxel_size` 只影响先验图显示，不影响当前帧。

### 2.2 帧头、帧尾和逐点时间

本工作区的 [Point-LIO 发布代码](../../9000_point_lio_ros2_Mid-360/src/laserMapping.cpp) 将 `lidar_end_time` 写到帧头字段 `header.stamp`。这里 **ROS 消息头中的时间代表扫描结束**。每个点的 `curvature` 保存相对扫描开始的毫秒数。点的存放顺序可以乱序。

```text
t_end       = header.stamp
t_i         = t_end - (max(curvature) - curvature_i) × 0.001 s
t_first     = t_end - (max(curvature) - min(curvature)) × 0.001 s
```

例如帧尾是 `12.100 s`，保留点的时间范围是 `2～100 ms`。最早点是 `12.002 s`，`curvature=40 ms` 的点是 `12.040 s`，最晚点是 `12.100 s`。丢掉最早点后，首个保留点可以晚于物理扫描起点。

**字段存在仍要检查数值。** 以下只读命令等待一帧，输出点数、毫秒范围和无效值个数。空帧、时间全相同、负值、非有限值都会使补偿失败。

```bash
/usr/bin/python3 - <<'PY'
import math, struct, time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField
rclpy.init()
node = rclpy.create_node('check_tracker_point_time')
frames = []
sub = node.create_subscription(PointCloud2, '/cloud_registered_body', frames.append, qos_profile_sensor_data)
end = time.monotonic() + 5
while not frames and time.monotonic() < end:
    rclpy.spin_once(node, timeout_sec=0.1)
node.destroy_node()
rclpy.shutdown()
if not frames:
    raise SystemExit('5 秒内没有收到 body 点云')
m = frames[0]
f = next((f for f in m.fields if f.name == 'curvature'), None)
if f is None or f.datatype != PointField.FLOAT32:
    raise SystemExit('缺少 FLOAT32 curvature，请检查上游发布版本')
read = struct.Struct('>f' if m.is_bigendian else '<f').unpack_from
values = [read(m.data, r*m.row_step + c*m.point_step + f.offset)[0]
          for r in range(m.height) for c in range(m.width)]
valid = [v for v in values if math.isfinite(v) and v >= 0]
print(m.header, '点数', len(values), '无效时间', len(values)-len(valid))
if valid:
    print('min_ms', min(valid), 'max_ms', max(valid), 'span_ms', max(valid)-min(valid))
PY
```

模拟一帧 102 个点时，脚本输出 `点数 102 无效时间 0` 和 `min_ms 0.0 max_ms 100.0 span_ms 100.0`。这里的 100 ms 来自测试输入，实车不要求固定等于这个值。重点看跨度是否为正、量级是否与扫描周期相符。

### 2.3 实际变换与等待策略

记 `T_A_B` 为把 B 系点变换到 A 系。`W` 表示 `camera_init`。本包通过外参算出 `T_base_body`，通过 TF 查询 `T_map_base(end)`。帧内平移线性插值、旋转四元数球面插值。

```text
T_map_body(end) = T_map_base(end) × T_base_body
开启补偿  p_map = T_map_body(end) × inverse(T_W_body(end)) × T_W_body(t_i) × p_body(t_i)
关闭补偿  p_map = T_map_body(end) × p_body(t_i)
```

全局定位只锚定帧尾，帧内相对运动来自里程计。无需另查 `map → camera_init`，也不要重复应用 LiDAR 到 IMU 的外参。补偿针对己方 BR 运动，移动目标自身在扫描期间的运动仍可能留下拖影。

| 参数 | 当前值 | 含义 |
|---|---|---|
| `body_transform.mount_rpy_deg` | `[0.0, 0.0, 90.55]` | 安装角，代码内已有 yaw 减 90° 的轴向转换 |
| `body_transform.lidar_xyz` | `[0.194577, 0.077044, 0.047]` | 雷达原点在底盘系的位置 |
| `body_transform.trim_xyz` | `[-0.011, -0.02329, 0.04412]` | 雷达原点在 IMU 系的位置，和上两项一起决定固定变换 |
| `body_transform.tf_wait_ms` | `200` | 点云到达后，等待帧尾里程计和 TF 共用的时限 |
| `motion_undistortion.enabled` | `true` | 关闭后不订阅里程计，仍查帧尾 TF |
| `motion_undistortion.odom_topic` | `/aft_mapped_to_init` | 局部 IMU 轨迹来源 |
| `motion_undistortion.buffer_duration` | `1.0` | 缓存里程计的时间长度，须不小于 `max_pose_gap` |
| `motion_undistortion.max_pose_gap` | `0.15` | 与扫描区间相交的相邻位姿允许的最大间隔，须为正 |

点云按到达顺序等待。新点云、里程计回调及约 5 ms 的重试定时器都可推动处理。先等待里程计到帧尾，再查同一时刻 TF。缓存至少需两个位姿，覆盖首个保留点到帧尾。启动早期可能缺前一帧位姿。时间或位姿不满足要求时整帧跳过，不会自动切换为关闭补偿。

### 2.4 运动补偿日志速查

同一类输入警告通常按 ROS 时钟每 2 秒限频。警告行数不能直接当作丢帧数。

| 日志关键字 | 触发条件 | 处理顺序 |
|---|---|---|
| `跳过点云，要求 frame_id=body 且帧尾时间戳非零` | 帧名错误、负秒或零时间 | 查点云 header 和发布节点，排除接到其他坐标系点云 |
| `忽略无效里程计` | 父子帧名、时间、位置或四元数无效 | 检查 `camera_init`、`aft_mapped`、非零四元数和时间基准 |
| `等待帧尾里程计超时` | 截止时还没有到达帧尾的有效位姿 | 对照两路 `header.stamp` 是否同步，检查断流、延迟和前一条警告 |
| `等待 map -> base_link 超时` | 帧尾 TF 查询失败 | 阅读行末 TF 异常，区分缺帧、过去外推、未来外推，查定位节点和时钟 |
| `逐点时间无效` | 时间缺失、无变化、越界或无效 | 执行 2.2 的脚本，确认运行中的 Point-LIO 保留 `curvature`，单位是 ms |
| `里程计未覆盖扫描起点或相邻位姿间隔过大` | 已到帧尾，但缺少历史或相邻间隔过长 | 检查首点时间、缓存长度和实际相邻时间戳。10 Hz 漏一帧可形成 0.20 s 的空档，超过 0.15 s |
| `运动补偿已关闭，使用帧尾位姿整帧转换` | 启动时关闭了补偿 | 对照实验可预期，正常测试确认 YAML 与启动参数 |

`tf_wait_ms` 影响等待到达的时间，`buffer_duration` 影响保留的历史，`max_pose_gap` 限制插值跨度。历史中已有大空档时增加等待时间通常无效。盲目增大允许跨度会放大转弯和变速时的插值误差。

<a id="comparison"></a>
### 2.5 运动补偿对照实验

1. **静止核对**。先只开 01、02，选先验图确实覆盖的墙角、立柱、台面。分别从俯视和侧视观察 XY 与 Z 偏差。只有蓝半场地图时，另一半缺失区域的点天然容易保留。
2. **直行与转向**。观察同一面固定墙是否变厚，立柱是否呈弧状。再只开 04，观察静态边缘残留。比较同一位置、方向和相近速度下的表现。
3. **同段数据对照**。按第 9 节录制输入，在两份 YAML 中仅改变 `motion_undistortion.enabled`，分别重启回放。保留相同的先验图、差分体素和 RViz 点大小。比较静态边缘宽度、残墙、跳帧警告和成功处理频率。
4. **判断方向**。静止也整体错位，先查阵营、启动位姿、先验坐标和外参。只在运动中错位，优先检查逐点时间、里程计间隔和 TF 时间。仅运动物体形变时，考虑物体自身运动和可见面变化。

当前没有单独的补偿前后两路 map 点云。02 始终显示当前配置得到的结果。比对时每轮只开一个跟踪节点。

<a id="rviz"></a>
## 3. RViz 图层与话题

`Fixed Frame` 设为 `map`。表中所有相对名称均带 `/opponent_tracker/` 前缀，例如 `current` 对应 `/opponent_tracker/current`。点云类型是 `sensor_msgs/msg/PointCloud2`，标记类型是 `visualization_msgs/msg/MarkerArray`。

| 编号 | 话题尾名 | 默认 | 应当看到什么 |
|---|---|---|---|
| 01 | `prior_map` | 开 | 灰蓝色先验图，默认按 5 cm 体素降采样。启动时发布一次 |
| 02 | `current` | 开 | 橙黄色 map 当前帧，经过本包转换，位于差分之前 |
| 03 | `background` | **关** | 红色，全部被差分剔除的背景点，包含 03b |
| 03b | `dilation_removed` | **关** | 紫色，仅落入膨胀新增体素的点，检查贴墙目标和台面上的块是否被误删 |
| 04 | `bg_diff` | 开 | 绿色，膨胀差分后保留的有限点，车辆和块共同使用，尚未分流 |
| 04b | `geometry_removed` | **关** | 橙色，车辆分支中与本帧拟合台面或侧壁吻合的点 |
| 05 | `roi` | **关** | 蓝色，车辆分支经过区域剔除和局部几何过滤后，实际送入聚类的点 |
| 06 | `clusters` | 开 | 车辆簇彩色点和 `#序号 分类 (点数)` 标签，含未分类簇 |
| 07 | `tracks` | 开 | 紫红圆点与 `TR_SELF  100 ms` 等标签，位置来自决策快照，时间为距上次有效观测的年龄 |
| 08 | `transfer_roi` | 开 | 青色，己方传递区内通过高度筛选的差分点 |
| 09 | `transfer` | 开 | 台面矩形、三态、`surface` 覆盖率、彩色簇点、XY 圆点和坐标文字 |

- 手动添加时用 `Reliable`、深度 1。01 的 Durability 选 `Transient Local`，其余用 `Volatile`。手动订阅 01 也要选对应持久性，才能收到早先发布的地图。
- 02～06、08、09 随输入帧更新。07 随车辆定时器更新。除 01 外，调试数据会按订阅情况生成，关闭窗口后仍可用 `ros2 topic echo` 或 `hz` 临时订阅。03 和 03b 各自仅在有订阅者时收集点云。
- 调试点云的 `Decay Time` 设为 0，避免多帧叠加。点大小会放大视觉密度。用 05 检查点数时暂时隐藏 01、02、04，避免把同一批点看成多批。
- 标记有约 0.5 s 生命周期，目标或簇减少时发送删除标记。点云画面停留和标记消失可能是断流，查时间戳和 `/transfer_zone` 频率。传递区矩形在成功处理的空帧也应存在。
- 06 的颜色和 `#序号` 每帧重新分配。同一车辆 ID 允许多个候选。07 的圆点高度取最近一次成功关联簇的逐点平均 Z，09 的圆点略高于簇顶，两者都只输出 XY。

```bash
ros2 topic list -t | grep -E 'opponent_tracker|tracked_vehicles|transfer_zone'
ros2 topic echo /opponent_tracker/prior_map --once --field width --qos-durability transient_local
ros2 topic echo /opponent_tracker/current --once --field header
ros2 topic echo /opponent_tracker/roi --once --field width
ros2 topic echo /opponent_tracker/transfer_roi --once --field width
```

不同 `--once` 命令可能取到不同帧。要比较同一帧的点数，优先用下节的一行摘要。要配对具体云或标记，按 `header.stamp` 对齐。

<a id="render"></a>
### 打开 RViz 后桌面卡顿

本包 `XYZI.pcd` 有 1,543,721 个点。01 只接收一次地图，RViz 刷新画面时仍会重绘可见点。默认 `debug.prior_voxel_size=0.05`，`/opponent_tracker/prior_map` 每个非空体素显示一个质心，共 61,213 个点。背景差分仍用原始 PCD 和 `extraction.voxel_size` 建索引。精查厘米级边缘时可减小显示体素或设为 `0.0` 后重启。

在这台笔记本上，无雷达输入时，RViz 显示完整先验图占用 Intel 核显渲染引擎约 94.8%，5 cm 显示体素下约 4.2%，关闭 01 后约 2.1%。这是短时对照结果。第 8 节的节点耗时不包含 RViz 绘制，节点 CPU 较低时也可能出现桌面卡顿。

需要持续看完整地图时，可单独让 RViz 使用这台机器的 NVIDIA 独显。终端 A 按第 1 节启动跟踪节点，把 `rviz:=true` 改为 `rviz:=false`。终端 B 加载环境后运行以下命令。环境变量仅对这次启动生效。

```bash
__NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia \
  rviz2 -d "$HOME/point_lio/src/opponent_tracker/config/tracker.rviz"
```

<a id="diff"></a>
## 4. 背景差分与点数摘要

**建议开 01、02 核对位置，再交替看 03 和 04。** 先验图仅在启动时建立三维体素索引。当前点按 `floor(x / size)`、`floor(y / size)`、`floor(z / size)` 取格。初始化时先去重，再从原始先验格沿 XYZ 同时向外膨胀。每个当前点只查一次索引，命中原始格或膨胀格就移入 03，否则保留到 04。非有限点跳过。对同一帧，有限输入点数应等于 03 与 04 对应的点数之和。

模拟输入产生的真实摘要如下。

```text
当前帧 192,差分保留 192,车辆 ROI 0,车辆候选簇 0,己方传递区 60 点,OCCUPIED,块候选簇 2 (-1.55, -3.50, z_max=0.80) (-1.10, -3.50, z_max=0.95)
台面覆盖率 100/100 (100.0%)，无簇判空门限 60.0%
```

这帧有 192 个输入点，差分后仍有 192 个点，分流后车辆 0 点、己方块候选 60 点。剩下的点可以来自台面、对方传递区、剔除区或场外。**车辆 ROI 与传递区点数相加可以小于差分点数。** 日志中的 `z_max` 为 map 绝对高度。模拟数据同时给了完整台面和台面上方的簇，用于检查有簇优先的逻辑。

| 现象 | 下一步 |
|---|---|
| 02 找不到目标 | 查上游点云、遮挡、视野和同步。先别调本包的差分或聚类 |
| 02 有目标，03 也看见目标，04 缺失 | 检查先验图是否录进目标、目标是否贴墙或贴地。单独试小一点的 `extraction.voxel_size` |
| 04 留下大面积固定竖墙 | 先查 01 是否覆盖此处、01 与 02 是否在 XY/Z 上重合，再检查定位漂移、运动畸变和格边界 |
| 04 有大量零碎静态残点 | 在对齐可靠后可试增大体素，观察背景减少的同时是否误删靠近背景的目标 |
| 04 有目标，05 没有 | 查 04b、剔除矩形和 08，确认是几何过滤、区域剔除还是进入传递区分支 |

随包 YAML 使用 `extraction.voxel_size=0.05` 和 `extraction.background_dilation=2`。两圈沿每轴向两侧各扩两格，实际容差随点在格内的位置变化。可选 0、1、2 格，旧 YAML 缺少该参数时按 0 处理。两个聚类栅格保持各自的配置。

同段回放时先用 `ros2 launch opponent_tracker tracker.launch.py rviz:=true background_dilation:=0` 查看同格差分，重启后依次试 `background_dilation:=1`、`background_dilation:=2`。单开 03b 看地面、台阶边缘和贴近台面的块。03b 是 03 的子集，不能重复计数。若目标在 03b 中大量出现，比较 05 和 08 的保留点数。传递区判空的台面覆盖率仍取 02。

<a id="cluster"></a>
## 5. ROI 分流、车辆聚类和 ID 分类

### 5.1 从 04 到 05 或 08

先去除非有限点和场外点，当前 XY 范围为 `[-5.5, 5.5)`。再按下列顺序处理，场地坐标为 `+X` 向北、`+Y` 向西、`+Z` 向上。矩形写成 `[x1, y1, x2, y2]`，传递区和剔除区均包含边界。

1. **己方传递区**。达到 `surface_z + min_height` 的点进入 08，其他点丢弃。这里已结束分流，车辆的 Z 上限和 14 个剔除区不会再应用到此分支。
2. **对方传递区**。直接剔除，不做块检测。
3. **车辆分支**。保留 `0.1 ≤ z ≤ 2.0` 且不在 `extraction.exclude` 的点，再做局部几何过滤，剩余点进入 05。14 个剔除矩形包括两侧储存区、南北公共区、4 个 L1、2 个 L1 共享区和 4 个 L2，坐标见 [YAML](../config/tracker.yaml)。`extraction.tower_exclusion_margin` 只将 `l1_1`～`l1_4`、`l2_1`～`l2_4` 每侧外扩 0.05 m，用于吸收建塔区边缘的定位偏差。若车贴着建塔区时 04 有点而 05 少点，设为 `0.0` 做对照。共享区、传递区和车辆 ID 边界不变。

#### 车辆局部几何过滤和 04b

[FieldGeometry](../src/geometry/fieldGeometry.cpp) 每帧用 **02 差分前** 的点找场地面，再从车辆分支中剔除贴合这些面的点。拟合缺少足够支持时跳过该面，不沿用上一帧。保留点的坐标不变，定位 TF、传递区、已被差分删除的点都不受这一步影响。以下为 `extraction.geometry` 试验初值。

- **侧壁**。在 L1、L2 各四条边附近搜索，允许截距偏移 0.60 m、偏航 7°。连续跨度至少 1.20 m，多处要有高低回波。只在观测墙段和观测高度内，删除离墙面不超过 **4.5 cm** 的点。
- **台面**。按可见侧壁修正取样边界。地面、L1、L2 分别在标称高度 0、0.60、0.90 m 上下 0.18 m 内找面，允许倾斜 3°。只在观测覆盖范围内，删除离面不超过 **3.5 cm** 的点。倾斜过大或可见范围很小会跳过。

短段回放中的一帧日志如下。

```text
局部配准 台面=0 删除=0 最大高度差=0.000 m 侧壁段=1 删除=106 最大截距差=0.474 m 最大偏角=4.70°
```

这里没有拟合出可信台面，侧壁通过了一段。0.474 m 是拟合直线相对先验的截距差，不能直接作为底盘位置误差。若长期偏差很大，优先查启动格、车头朝向、安装角和定位状态。**搜索范围只决定去哪找墙**，加大删除厚度会让贴墙的车身和腿部更容易丢点。

复测时先看空场，再让目标停在台阶旁、沿墙移动。一起打开 04b、05、06，隐藏 04，检查墙是否集中落在 04b、目标是否在 05 连续保留以及 06 是否成功分簇。`04b + 05` 可还原本帧几何过滤前的车辆 ROI。将源码 YAML 的 `extraction.geometry.enabled` 改为 `false` 后只重启跟踪器，可回放同一段数据做对照。旧配置缺少该参数时默认关闭。有人经过时，候选簇数量变化不能直接解释为误检率变化。

### 5.2 从 05 到 06，从 08 到 09

车辆和块复用二维 XY 栅格八邻域 BFS。下表是随包 YAML 的试验配置，参数前缀均在 `extraction` 下。

| 参数 | 全场车辆 `vehicle_cluster` | 块 `block_cluster` |
|---|---:|---:|
| `grid_size` 栅格边长 | 7 cm | 4 cm |
| `min_grid_points` 参与连通的单格最少点数 | 1 | 4 |
| `min_grid_nums` 最少连通格数 | 3 | 3 |
| `min_cluster_points` 整簇最少点数 | 10 | 1（缺省，不额外过滤） |

**全场车辆只聚类一次。** 05 中的 L1、L2 和地面点使用相同参数，不按区域切开目标。形成候选簇后，再用 XY 均值划分车辆 ID。08 中的块独立聚类，仍要求至少 3 个连通格，每格至少 4 点。

**先看单格，再看整簇。** BFS 只连接满足单格门槛的八邻格，包含对角方向。搜索结束后，连通格数和整簇点数都要达标。车辆的三个相邻格各有 4、1、5 个点，可以形成一个 10 点簇。若只有 4、1、4 个点，整簇点数不足。即便有 80 个点落在同一个格子里，也过不了格数门槛。Z 参与高度统计，连通关系只看 XY。

**现场对照** 交替看 05 和 06。一个目标被拆分时，检查两部分之间是否有空格。两个相邻目标被散点连成一簇时，可单独把 `extraction.vehicle_cluster.min_grid_points` 从 1 调到 2，重启后对比同段数据，留意远处稀疏目标是否再次断开。零散小簇过多时可单独提高 `min_cluster_points`，观察空场误簇和有目标时的漏检。

### 5.3 读懂 06 的分类标签

`#2 TR_SELF (48)` 表示本帧序号 2 的候选，48 个入簇点。以簇内点的 XY 均值按区域分类，L1 优先。当前映射如下。

| ID | 标签 | 规则 |
|---|---|---|
| 2 | `BR_OTHER` | 当前 `total_l1` 为 `[-3, 3] × [-3, 3]`，落在其中优先归此类 |
| 0 | `TR_SELF` | L1 外的己方地面半场，蓝方 `y<0`，红方 `y>0` |
| 1 | `TR_OTHER` | L1 外的对方地面半场 |
| -1 | `UNKNOWN` | 其余无法唯一分类的区域，例如 L1 外 `y=0`，会显示但不参与跟踪 |

本机是己方 BR，没有己方 BR 轨迹。当前分类依赖区域，对方 BR 在地面时可能与对方 TR 竞争同一 ID。目标跨区域时若标签切换，先核查 06 和场地配置。Tracker 不会跨 ID 自动接续身份。

<a id="tracker"></a>
## 6. VehicleTracker、07 和 `/tracked_vehicles`

### 6.1 先看轨迹为何还没出现

每个固定 ID 独立初始化。第一次有效观测先暂存，第二次从前后两组同 ID 候选中找门限内的一对，优先考虑近期连续运动的簇，同级取最近的一对。当前时间间隔须 `≤ 0.50 s`，平面距离须 `≤ 0.50 m`，两次之间允许空帧。超时或距离过大会用当前可用候选重新暂存。若只剩被排除的固定物，则保持等待，不刷新暂存时间。确认时用第二次观测初始化，本帧不再重复融合。

下列日志来自同一组模拟输入，中间确实有一帧无候选。设置 `debug.tracker: true` 后，处理结果变化时会立即打印，即使未到摘要周期。

```text
Tracker TR_SELF 首次观测 候选=1
Tracker TR_SELF 未初始化且无候选 候选=0
Tracker TR_SELF 初始化成功 候选=1
Tracker TR_SELF 马氏门控拒绝 候选=1 最小d²=60.860 门限=5.991 通过=0 连续漏检=1
Tracker TR_SELF 关联成功 候选=1 最小d²=0.000 门限=5.991 通过=1
```

### 6.2 初始化后怎样读门控日志

每帧先预测到点云帧尾，再对同 ID 的有效候选逐一计算距离。`候选` 是该 ID 的有效候选数，`通过` 是通过门控的数量。正常关联排除独立固定物后默认选择最小 d²，多个合格候选接近时可优先延续原簇。B/C 接管会单独重建滤波器。日志记录最小 d²，不列出各簇的距离或获选的 `#序号`。

```text
残差 r = 候选的 XY 均值 - 轨迹预测的 XY
S = 预测位置协方差 + 量测协方差 R
d² = rᵀ S⁻¹ r
```

d² 无单位。只考虑 X 方向、Y 残差为 0 且两轴不相关时，偏差同为 0.30 m，若合成标准差为 0.10 m，d² 为 9，超过 5.991。若合成标准差为 0.20 m，d² 为 2.25，可以通过。日志里的 `60.860` 已经是平方值，直接与 `5.991` 比较即可。初始化用米制距离，未计算 d² 的行不会显示该字段。

| 日志关键字 | 含义和下一步 |
|---|---|
| `未分类簇`、`无效量测` | 分别检查 06 的 `UNKNOWN`、簇均值和方差。非有限值或负方差会被跳过 |
| `首次观测`、`未初始化且无候选` | 暂存观测或本帧没有待确认的候选。空帧不会刷新暂存时间 |
| `初始化超时，重新暂存` | 两次有效观测相隔过久，查转换丢帧、聚类不稳定或 ID 变化 |
| `初始化位移过大，重新暂存` | 两次候选距离过远。检查是否切换到了另一个物体、局部碎片或不同的可见面 |
| `初始化成功` | 可进入下次有效快照。若 07 仍空，核对点云和节点 ROS 时钟、发布话题及显示开关 |
| `无有效候选，仅预测` | 已有轨迹，本帧没有可用的同 ID 候选。回查 05、06 和 `无效量测` |
| `马氏门控拒绝` | 有候选但距离超限。先查位置突跳、阵营、分类、遮挡和滤波预测，再考虑改门限 |
| `关联成功` | 最优候选已更新；`通过` 大于 1 时留意同物体分裂或不同物体竞争 |
| `时间戳无效或未递增` | Tracker 忽略该帧，既不融合也不计漏检。检查重复发布和回放时间 |
| `预测失败`、`协方差或距离无效`、`滤波更新失败` | 保留前后日志、输入、参数和时间戳，检查时间、量测和滤波数值。先不要通过放大门限掩盖问题 |
| `连续漏检` | 已初始化轨迹未获得有效更新，帧数参与 B 接管保护，超时只看时间 |
| `曾运动` / `疑似固定物` | 前者停车后保留，后者仍正常发布，只有可靠运动候选出现才会让位 |
| `门内延续原簇` | 多个候选通过门控，按前三次关联记录选回原簇。日志的最小 d² 可能来自另一簇 |
| `固定物排除` | 初始化时为本帧跳过的已知干扰物数量。关联时为通过马氏门控却因独立静止而排除的数量 |
| `排除独立固定物，等待初始化` | 本帧该 ID 只有已知固定干扰物，未刷新第一次确认的时间，07 无输出 |
| `B 漏检接管` / `C 固定物让位` | 用新簇重建主轨，速度清零。日志的最小 d² 和通过数仍针对旧主轨 |
| `超时重置` | 点云或定时器发现距离最后一次有效观测已达到重置时限 |
| `越界重置` | 帧尾预测、滤波结果或定时器外推已离开本 ID 的区域。核对 06 的分类与场地边界 |
| `ROS 时钟回退，重新等待两次观测确认` | 节点检测到 ROS 时间倒退，会清空轨迹。回放重启时可能出现 |

#### 如何复查一次接管

同时看 06 的同 ID 候选和 07 的主轨，日志打开 `debug.tracker`。备选只维护短期位置、方差和时间等统计量，不单独发布。每帧按距离从近到远一对一续接，空帧会打断连续计数，候选超过 0.35 s 未观测就过期。主轨超时或越界后清空滤波器、主轨运动记录和暂存的首次观测。同 ID 的备选按自己的时间过期。ROS 时钟回退清空全部历史。

**固定物黑名单**按 ID 和 map 平面位置记录，独立于短期候选。主轨曾确认运动且本帧关联成功时，相距超过 0.65 m、近期没有可靠运动的其他簇才会积累独立共存证据。0.35 m 内的碎片共享记录，同一帧只计一次。下列任一条件成立就确认固定物并锁定记录中心。

- 该位置累计出现至少 10 帧，首尾跨度达到 `stationary_time_s`（默认 2 s）。
- 与主轨分开观测的单条候选已经满足上述静止帧数和时长。
- C 接管时，原固定主轨直接记入黑名单。

未确认记录缺观测超过 1 s 就删除。已确认记录由 0.35 m 内没有运动证据的实际观测刷新。失去观测后，保留时间为累计共存时长的四分之一，最短 1 s，最长 8 s。每次共存最多计入 0.16 s，遮挡不会按整段时间累计。预测不会刷新记录。候选自身有可信运动时可通过该处，原位置记录仍按观测更新。若另一辆车恰好在同处静止，可能暂时无法确认。

**重新初始化**仍需重置后两次有效观测。已确认固定物周围 0.35 m 内缺少运动证据的候选暂不参与。累计共存达到 8 s 的记录只在初始化时扩大到 0.50 m，覆盖长期固定物的边缘碎片。门限内优先选择近期连续运动簇，其次是普通簇，最后是长期静止簇，同级选两次位移最小的一对。独自静止的车仍可正常初始化。

- **A 正常关联**。离主轨末次观测超过 0.35 m 的候选，若命中固定物记录，或在主轨末次观测前就出现且长期静止，即使进入马氏门也会被排除。剩余候选中默认选最小 d²。若主轨曾运动，某个门内候选的前三次连续观测与主轨最近三次实际关联完全对应，且 d² 比最小值最多高 1.4，就优先延续它。主轨停车后持续观测就持续发布。短时遮挡仍按原时限停发、重接或重置。
- **B 漏检接管**。本帧无正常关联，连续至少 5 帧漏检，距末次观测已达 `takeover_delay_s` 且已停发。备选起点距主轨末次观测至多 `takeover_origin_m`，当前距末次观测及预测均不超过 1.15 m。若备选早于主轨末次观测出现，最多提前 0.5 s，且从出现到主轨最后一次观测需至少 3 帧逐帧配对。两簇间距始终不超过 `takeover_origin_m`，相对位置变化不超过 0.20 m，各自移动至少 0.08 m，位移方向余弦至少 0.8。主轨超时或越界后不能走 B。
- **C 固定物让位**。主轨从未确认运动，在 0.35 m 半径内观测至少 10 次、持续至少 `stationary_time_s`，且本帧仍关联到该范围。运动候选需离主轨超过 0.65 m。若一直只看到静止物，保留原输出。

B、C 都要求只有一个符合条件的运动候选。按约 10 Hz 的试验初值，在最近 0.9 s 内至少 7 帧、跨度至少 0.55 s，帧间隔不超过 0.16 s，单步不超过 0.24 m，净位移达到 `motion_distance_m` 且至少为总路程的 85%，沿净位移方向至少 3 步超过 1.2 cm。主轨停车保护还检查最长 2 s 的连续窗口，兼顾缓慢移动。运动记录只来自实际观测，预测不能积累证据。

**长薄面质心滑动**。沿 X 或 Y 直行时，如果横向质心相对窗口起点始终在 0.06 m 内，至少 75% 的帧沿运动轴的标准差超过横向的 4 倍，且这些帧的长轴标准差波动至少 0.05 m，就不把这段位移当成运动证据。这里用簇的原始方差。此检查不会删除 06 的簇，也不直接否决正常关联。车身只露一面且可见宽度不断变化时也可能延迟运动确认，斜墙也可能漏判。上述数值是约 10 Hz 录包的试验值。

**现场复查**。让目标先静止，再走动、停车，检查 `曾运动` 是否保留。目标静止时再让另一个物体移动，已确认运动的主轨应保持关联。两物体贴合并合成一簇后，如果分开时固定物仍在门内，主轨可能延续到固定物上。此时先查 06 的合簇过程，单靠速度无法确认身份。

### 6.3 参数与调整顺序

下表参数均在 `tracker` 下。先让 06 的同 ID 候选连续稳定，再调初始化，最后看距离与滤波。只扫到一个面时，均值可能偏离车体中心。当前没有按假定车身尺寸做中心修正。

| 参数 | 当前值 | 调大后的影响或含义 |
|---|---|---|
| `tentative_gate_m` | `0.50` | 允许两次确认之间更大位移，也更容易配错物体 |
| `tentative_timeout_s` | `0.50` | 允许更长的间歇漏检，跨较长时间误配的机会增加 |
| `position_variance` | `0.0225 m²` | 初始位置不确定性更大，初期对偏移更宽容 |
| `velocity_variance` | `4.0 (m/s)²` | 初始速度不确定性更大，早期预测范围扩大 |
| `process_acceleration_std` | `1.0 m/s²` | 更容许加减速，可能对量测抖动更敏感 |
| `min_measurement_variance` / `max_measurement_variance` | `0.0025 / 0.04 m²` | 将簇内 X、Y 方差分别限制在上下限内作为 R。增大 R 通常降低量测更新权重，也会让同一残差的 d² 变小 |
| `max_mahalanobis_distance` | `5.991` | d² 门限。增大后减少拒绝，也会放进更多错误候选 |
| `publish_timeout_s` | `0.35 s` | 延长允许向决策和 RViz 输出预测位置的时间，不得超过重置时限 |
| `reset_timeout_s` | `1.0 s` | 延长保留旧轨迹参与关联的时间，也可能增加误关联 |
| `motion_distance_m` | `0.32 m` | 较难把抖动判为运动，也更难确认慢车 |
| `stationary_time_s` | `2.0 s` | 延后判定固定物和 C 让位 |
| `takeover_delay_s` | `0.45 s` | B 更晚接管。达到重置时限时 B 不再生效 |
| `takeover_origin_m` | `0.65 m` | B 允许更远的起点，也更容易接到另一个物体 |

簇内点可能来自同一可见表面，存在共同偏差。当前 R 使用经过限制的点分布方差，未再除以点数。单帧点数多也可能只扫到一面。

### 6.4 核对决策输出

```bash
ros2 topic echo /tracked_vehicles --once
ros2 topic echo /tracked_vehicles --once --filter 'len(m.vehicles) > 0'
ros2 topic hz /tracked_vehicles --window 200
ros2 interface show vehicle_tracking_interfaces/msg/TrackedVehicles
ros2 interface show vehicle_tracking_interfaces/msg/TrackedVehicle
```

第二条命令会一直等到有有效车辆。输出为 `map` 系，数组 `vehicles[]` 含 `id`、`x`、`y`、`age_since_update` 和 `header`。消息时间为发布快照使用的节点当前 ROS 时间。`age_since_update` 为距最后一次有效观测的秒数，07 显示时转为 ms。它包含观测传输和等待时间，刚更新时也可能大于零。

下面是简化的消息示例，省略了时间戳和车辆内层消息头。对应 07 的标签为 `TR_SELF  100 ms`，说明该位置已外推到发布时刻，最近一次有效观测在 0.1 s 前。

```yaml
header: {frame_id: map}
vehicles:
  - {id: 0, x: 1.6, y: -4.0, age_since_update: 0.1}
```

- `publish_hz=40.0` 对应约 25 ms 定时周期。滤波更新由点云驱动，定时器外推不推进滤波时间，但会清空超时或越界的轨迹。06 和 07 的时间、位置允许不同。
- 尚未初始化或所有目标均失效时，仍发布 `vehicles: []`。短时漏检可以继续输出预测位置，年龄会增长。
- 两个时限都从最后一次成功初始化或更新的点云帧尾算起。达到 0.35 s 时，07 和决策数组中移除该 ID，仍可用一次成功关联恢复。达到 1.0 s 时清空，重新确认需要两次观测。旧配置的 `max_missed_frame` 和 `cloud_hz` 已由这两个秒数参数替代。
- 即使已经停止输出，越界仍立即清空该 ID。BR 使用整个 L1，TR 使用对应阵营的地面，场外或无法唯一分类也会触发重置。点云剔除矩形不作为预测边界。越界当帧的合法候选可作为首次观测。

<a id="transfer"></a>
## 7. BlockDetector、08 和 09

### 7.1 先确认看到的是己方台面

当前台面高度 `extraction.transfer.surface_z=0.60`。两个区域 X 均为 `[-1.8, -0.8]`，蓝方 Y 为 `[-4.0, -3.0]`，红方 Y 为 `[3.0, 4.0]`。09 的矩形画在台面高度。先用 02 加 09 核对实物和矩形，再隐藏 02，单看 08、09。

| 数据 | 来源与筛选 | 用途 |
|---|---|---|
| 08 块候选点 | 04 中位于己方传递区且 `z ≥ 0.60 + 0.05 = 0.65` 的点 | 进入块分支聚类，决定是否存在候选簇 |
| 台面覆盖率 | 02 中位于己方传递区且 `0.57 ≤ z ≤ 0.63` 的点 | 统计命中台面高度的不同 XY 格，判断无簇时能否判空 |
| 09 块位置 | 每个合格连通域内点的 XY 均值 | 显示与 `/transfer_zone.positions` 对应的观测坐标 |

台面本身通常会被先验差分移除，**08 空、02 能看到台面、09 显示 EMPTY 是合理组合**。默认台面用 0.10 m 格子，1 m × 1 m 共 100 格。同一格有 50 个回波也只计 1 格。完整覆盖率在 `debug.transfer` 开启时统计到扫描末尾，有簇时也统计。

### 7.2 状态、颜色和边界

| 条件 | 09 显示 | `/transfer_zone.state` | `positions` |
|---|---|---|---|
| 至少 1 个合格簇，覆盖率任意 | 橙红 `OCCUPIED` | `2` | 每簇一个 XY |
| 无簇且覆盖率 ≥ 门限 | 绿色 `EMPTY` | `1` | 空数组 |
| 无簇且覆盖率 < 门限 | 黄色 `UNKNOWN` | `0` | 空数组 |

以下模拟日志分别对应无簇时判定 `UNKNOWN` 和 `EMPTY` 的边界。

```text
台面覆盖率 59/100 (59.0%)，无簇判空门限 60.0%
台面覆盖率 60/100 (60.0%)，无簇判空门限 60.0%
```

```bash
ros2 topic echo /transfer_zone --once
ros2 topic echo /transfer_zone --field state
ros2 topic hz /transfer_zone --window 50
ros2 interface show vehicle_tracking_interfaces/msg/TransferZone
```

`/transfer_zone` 使用 `map` 系点云帧尾时间戳。每个成功转换的点云帧发一次，跳过的帧不会补发 `UNKNOWN`。**无新消息、收到 UNKNOWN、收到 EMPTY 是三种不同情况。** 本模块不记历史库存，不做多帧累积或滤波。紧贴、堆叠、遮挡、车辆伸入、单块分裂都可能影响簇与位置。数组长度不能作为物理块数量，接口不输出种类或数量。

第 4 节摘要对应的简化消息如下。覆盖率和 `z_max` 仅供调试，坐标保留两位小数便于对照。

```yaml
header: {frame_id: map}
state: 2
positions:
  - {x: -1.55, y: -3.50}
  - {x: -1.10, y: -3.50}
```

### 7.3 如何调传递区参数

1. **空台面、无遮挡**。在预期观测位置分别静止和移动，记录大量空台面帧的覆盖率范围。持续偏低先查 02 的高度是否落入 `0.60 ± 0.03 m`，再核对 XY 边界。不要直接把判空比例降到接近 0。
2. **遮挡或超出视野**。记录无簇时的覆盖率分布，与空台面比较。如果两个分布高度重叠，单个比例门限难以可靠区分。遮挡物本身成簇时仍会判有块。
3. **单块分近端、中央和边缘放置**。04 有点而 08 无点，检查 `isRed`、区域和 `block_detector.min_height`。08 有点而 09 无彩色簇，单独调 `extraction.block_cluster.*`。多个块可测试位置是否分离，无需按物理块数验收。
4. **检查空台面误检**。若 08 经常残留台面点并成簇，看日志 `z_max`，同时排查 Z 偏移。调整台面标高会同时移动两条高度带。

| `block_detector` 参数 | 当前值 | 注意事项 |
|---|---|---|
| `min_height` | `0.05 m` | 块候选相对台面的最低高度，须严格大于 `surface_tolerance` |
| `surface_tolerance` | `0.03 m` | 台面高度的上下容差。过宽容易把其他表面计入台面 |
| `surface_grid_size` | `0.10 m` | 台面覆盖栅格独立于块聚类。改变后总格数和命中比例都可能变化，需要重测 |
| `min_visible_ratio` | `0.60` | 取值 `(0, 1]`，只在无簇时参与判空。调低会更容易判空，也增加遮挡时误判空的风险 |

<a id="timing"></a>
## 8. 分阶段耗时与发布抖动

以下为录包短段回放的一个统计窗口，实际运行耗时随机器负载和点数变化。

```text
耗时(ms) 14 帧均值 转换补偿=1.399 差分=0.558 ROI=0.081 几何=0.471 车辆聚类分类=0.483 Tracker=0.012 块聚类=0.000 块检测=0.020 发布显示=0.250 总计=3.274 整帧峰值=6.592
```

| 字段 | 实际计时范围 |
|---|---|
| 转换补偿 | 从 TF 可用后开始，含 ROS 到 PCL 转换、逐点补偿或整帧变换，到进入 map 点云回调 |
| 差分、ROI | 背景体素查询和可选背景收集，随后场地分流 |
| 几何 | 从差分前点云拟合场地面、清理车辆分支，按需收集 04b |
| 车辆聚类分类、Tracker | 车辆栅格和连通域、ID 分类，随后时间检查、轨迹初始化或预测与关联更新 |
| 块聚类、块检测 | 己方局部栅格聚类，随后三态判断及必要的台面检查。开启完整覆盖率会增加一次有簇帧的台面扫描 |
| 发布显示 | `/transfer_zone` 发布和本帧点云、簇、传递区标记的生成与发布 |
| 总计、整帧峰值 | 统计窗口内各阶段均值之和、同一窗口内耗时最长的一帧。各字段独立四舍五入 |

计时使用单调时钟。未计入消息到达前的延迟、排队和等待位姿、TF 查找、失败跳帧、日志打印、RViz 绘制、独立的 40 Hz 车辆发布与 07。首帧会立即打印，之后按 `debug.log_interval_ms` 分窗口。关掉 `debug.transfer` 或减少图层订阅可能降低计时值。

```bash
ros2 topic hz /tracked_vehicles --window 200
ros2 topic hz /transfer_zone --window 50
ros2 topic hz /cloud_registered_body --window 50
```

1. 输入约 10 Hz 时，点云间隔约 100 ms。车辆定时器约 25 ms 一次。当前执行器单线程，某帧耗时超过 25 ms 可能推迟定时器。即使均值低于 25 ms，也要看峰值和 `hz` 的最大间隔、标准差。
2. 输入稳定、`/transfer_zone` 明显变慢时，先看补偿和 TF 超时警告。总耗时很小也可能在等待输入。`hz` 反映订阅端收到的频率，受本机负载和通信影响。
3. 同一段数据分别测开启 RViz、关闭大量点云图层、`debug.rviz: false`，保留 `debug.timing: true`。再按需单独关闭 `debug.transfer` 比较完整台面统计开销。最后关闭 `debug.enabled`，用外部 `hz` 看决策话题。
4. 定时发布稳定但年龄一直增加时，查同 ID 的 06 和 Tracker 日志，确认持续得到有效观测。实车上最好同时记录输入频率、成功处理频率、车辆发布间隔和点数。

<a id="record"></a>
## 9. 录制、回放和复测

### 9.1 现场一键录制（推荐）

按第 1 节启动雷达、定位和跟踪，等输出稳定。要保存中间图层，确认 `debug.enabled`、`debug.rviz` 为 `true`，传递区图层还需要 `debug.transfer=true`。**可以不开 RViz 窗口**。在另一个已加载第 1 节环境的终端执行：

```bash
python3 ~/point_lio/src/opponent_tracker/tools/record_test.py \
  --seconds 60 --note '蓝方，B 位置，先静止再从近到远移动'
```

脚本先读取运行参数，再启动录包。看到 `Recording...` 和所需话题的 `Subscribed to topic` 后，先静止几秒再做动作。默认录 60 秒，10 Hz 时约 600 帧。**订阅成功不代表已有点云**，先确认跟踪终端有连续的“当前帧”日志。录制中可按一次 `Ctrl+C` 提前结束，等写盘和汇总完成。

- **默认轻量模式（9 个话题）**：`/cloud_registered_body`、`/aft_mapped_to_init`、`/tf`、`/tf_static`、`/opponent_tracker/current`、`/opponent_tracker/roi`、`/opponent_tracker/clusters`、`/tracked_vehicles`、`/transfer_zone`。适合长时间录制，第 9.2 节可从输入重跑运动补偿到跟踪的全部流程。
- **完整模式（原 17 个话题）**：在上述命令末尾加 `--full`，额外保存 `/livox/lidar`、`/livox/imu` 以及 `/opponent_tracker/` 下的 `dilation_removed`、`bg_diff`、`geometry_removed`、`transfer_roi`、`tracks`、`transfer`。要复查 Point-LIO 原始输入或现场实际删除了哪些点时使用。完整模式会增加调试图层发布和写盘开销。
- 两种模式都不主动抽掉连续帧。只在录包端将点云和原始雷达订阅设为 Best Effort、队列深度 5，忙时可能漏帧，避免要求上游重传。TF 等其它话题仍由 rosbag2 适配。录完核对各话题计数、Body 最大帧尾间隔和 `frames.csv`，时间间隔也可能受上游影响。

**整场连续采集**：将 `--seconds` 设为 `0`，保持终端打开，结束时按一次 `Ctrl+C`。例如每隔至少 0.5 秒选一帧做分析：

```bash
python3 ~/point_lio/src/opponent_tracker/tools/record_test.py \
  --seconds 0 --sample-ms 500 --note '蓝方，空场→B 位置静止→移动→两车交会'
```

约每 1 GiB 分卷，不循环覆盖。开始约 5 秒后、随后约每 10 秒打印分卷主文件大小和磁盘余量，不含尚未合并的 WAL。每 2 秒检查可用空间，降至 5 GiB 或以下时停止并汇总。可用 `--output` 指向空间更大的本地磁盘。

**录制中不要查询 `.db3`、执行 `reindex` 或回放同一个包。** 进度只读取文件大小，不打开数据库。脚本启用 SQLite `resilient`（WAL），每个写缓冲上限 16 MiB。子进程退出后才汇总；若录包器异常退出，脚本会标记 `INCOMPLETE.txt`，缺少元数据时尝试重建索引，仍以非零状态退出。恢复不能补回未写入的帧。保留整个 `input/`，包括可能残留的 `-wal`、`-shm`，不要只复制 `.db3`。如果脚本本身也被强制终止，确认录包器已退出，复制完整目录后在缺少元数据的**副本**上运行 `ros2 bag reindex -s sqlite3 /副本路径/input`。

每次新建 `~/point_lio/tracker_logs/日期_时间_微秒/`，可用 `--output` 更换父目录。等终端打印 `已保存` 后，检查各话题消息数和每帧点数中位数：

- `input/`：可回放的 rosbag2，话题见上面的模式说明。`record_qos.yaml` 保存本次录包的订阅覆盖项。
- `frames.csv`：按帧尾 `end_ns` 对齐 `body`、`current`、`dilation_removed`、`bg_diff`、`geometry_removed`、`roi`、`transfer_roi` 点数。空白表示未录该层或缺消息，`0` 表示收到了空云。完整模式下原始 Livox 使用帧头时间，只存入录包，不按相同时间戳强行配对。
- `samples.csv`：从有 `body` 消息的帧中按帧尾时间筛选，默认相邻样本至少间隔 `500 ms`，`--sample-ms 1000` 表示至少 1 秒。只按时间抽取索引和点数，不按场景相似度去重，也不删原包里的点云。分析单帧检测先看这份清单，复查短时漏检、跟踪和运动补偿要回放连续帧。
- `overview.png`：从 `current` 中均匀选取最多九帧，按高度着色的 map 俯视图。没有 `current` 时不生成，其他帧仍可从录包中读取。
- `note.txt`、源码 `tracker.yaml`、实际参数 `actual_params.yaml` 和 `point_lio_params.yaml`、先验图 `prior.pcd`。参数或地图读取失败会告警，请手动补存。终端日志仍按第 1 节保留。

**只保存跟踪器输入的手动方法**（不含原始雷达和中间图层）：

在另一个已加载环境的终端中执行。录制开始后先保持几秒稳定观测，给里程计和 TF 留出历史，再做动作。结束用 `Ctrl+C` 停止录制。

```bash
run="$HOME/point_lio/tracker_logs/$(date +%Y%m%d_%H%M%S)"
mkdir -p "$run"
cp "$HOME/point_lio/src/opponent_tracker/config/tracker.yaml" "$run/tracker.yaml"
ros2 param dump /vehicle_tracker_node > "$run/actual_params.yaml"
echo "$run"
ros2 bag record -s sqlite3 --storage-preset-profile resilient -o "$run/input" \
  /cloud_registered_body /aft_mapped_to_init /tf /tf_static \
  /tracked_vehicles /transfer_zone /rosout
```

```bash
ros2 bag info "$run/input"
```

确认点云、里程计和 `/tf` 有消息。`/tf_static` 只在系统有对应静态变换时才有记录。该录包从本包输入开始，可以复查补偿和检测，不包含原始雷达包或 IMU 原始数据。另行保留第 1 节的终端日志和当次使用的先验图，尤其是非默认 PCD。`tracker.yaml` 是启动文件副本，`actual_params.yaml` 用于核对命令行覆盖和实际路径。

### 9.2 用同一段输入比较两份配置

每个回放终端先加载第 1 节环境，然后使用相同的空闲 ROS 域。以下 `194` 为示例，替换 `run` 为实际录制目录。仅在离线回放终端设置这些环境变量，以免混入实车消息。

```bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=194
run="$HOME/point_lio/tracker_logs/替换为录制目录名"
```

**回放终端 A**。当前 `tracker.launch.py` 没有 `use_sim_time` 启动参数。下面直接运行节点并开启仿真时间，避免用系统当前时间外推历史点云。按 `actual_params.yaml` 核对并恢复当时的阵营、体素和地图路径。

```bash
prior="$run/prior.pcd"  # 若未复制，替换为现场使用的地图路径
ros2 run opponent_tracker opponent_tracker --ros-args \
  --params-file "$run/actual_params.yaml" \
  -p use_sim_time:=true \
  -p prior_map_path:="$prior"
```

**回放终端 B**。需要观察画面时启动 RViz，也使用仿真时间。

```bash
rviz2 -d "$HOME/point_lio/src/opponent_tracker/config/tracker.rviz" --ros-args -p use_sim_time:=true
```

**回放终端 C**。等 A、B 就绪再播放。只播放输入和 TF，避免旧决策结果与新结果混在同一话题中。`--clock 100` 用于生成回放时钟。

```bash
ros2 bag play "$run/input" --clock 100 --topics /cloud_registered_body /aft_mapped_to_init /tf /tf_static
```

**回放终端 D**。用 `ros2 topic echo /transfer_zone` 或 `ros2 topic echo /tracked_vehicles` 检查新结果。重复实验时重新启动跟踪节点，从同一录包起点开始，先复制一份参数文件，仅改一个值，再替换 A 中的 `--params-file`。回放结束后 `/clock` 停止前进，墙钟定时器仍可能重复发布同一时刻的快照，判断超时时应观察正在播放的时间段。

### 9.3 日志筛选

将 `log` 改为本轮第 1 节保存的终端日志。筛选行用于定位故障，原日志要保留时间顺序和上下文。

```bash
log="$HOME/point_lio/tracker_logs/替换为实际日志文件名.log"
grep -E 'FATAL|WARN|跳过|超时|时钟回退' "$log"
grep -E '当前帧|台面覆盖率|OCCUPIED|EMPTY|UNKNOWN' "$log"
grep -E 'Tracker TR_SELF|Tracker TR_OTHER|Tracker BR_OTHER|未分类簇' "$log"
grep -E '最小d²|连续漏检|重置|初始化' "$log"
grep -F '耗时(ms)' "$log"
```

<a id="checklist"></a>
## 10. 现场测试清单

| 顺序 | 场景 | 观察项 | 通过或需记录的现象 |
|---|---|---|---|
| 1 | 己方 BR 静止，观察固定墙角 | 01、02、转换警告 | 核对地图覆盖、XY 和高度对齐，记录持续跳帧 |
| 2 | 己方 BR 直行、转向，同段数据补偿开关对照 | 01、02、04、输入与处理频率 | 比较静止物体边缘厚度、残墙、帧间抖动和丢帧 |
| 3 | 空场 | 04、05、06、07 | 区分散点、误聚类、持续两次以上形成的假轨迹 |
| 4 | 单车近处、远处、侧面和转弯 | 05、06、07、`最小d²` | 检查碎片、漏簇、ID、位置偏差和年龄变化 |
| 5 | 短暂遮挡、恢复、长时间离场 | 07、`连续漏检`、`/tracked_vehicles` | 短时预测，恢复后年龄下降，过期后消失，重新出现需要确认 |
| 6 | 空台面、观察不足、放入和移走块 | 02、08、09、`/transfer_zone` | 分别检验空、未知、有块，比较覆盖率与绝对高度，检查旧标记清理 |
| 7 | 两块分开、紧贴，车辆靠近传递区 | 05、06、08、09 | 确认两侧传递区都从车辆分支排除，记录观测位置与误簇，不按簇数验收块数 |
| 8 | 开关可视化和完整覆盖率 | `耗时(ms)`、两个决策话题 | 比较整帧峰值、发布最大间隔和同段输入的判断一致性 |

每次记录阵营、起点和朝向、先验图版本、测试动作、参数文件、唯一改动、输入与输出频率、异常时间段、对应日志及 RViz 截图。对比多轮时保留一组原始配置作为基准。

## 11. 对照源码

| 需要确认的行为 | 入口 |
|---|---|
| 输入校验、帧尾 TF 和安装外参 | [bodyCloudTransform.cpp](../src/bodyCloudTransform.cpp) |
| 点时间恢复、位姿缓存、插值和逐点补偿 | [motionUndistorter.cpp](../src/motionUndistorter.cpp) |
| 体素差分和八邻域连通域 | [cloudExtraction.cpp](../src/cloudExtraction.cpp) |
| ROI 分流、场地区域和 ID | [fieldRegions.cpp](../src/fieldRegions.cpp) |
| 初始化、关联、重置和快照 | [vehicleTracker.cpp](../src/vehicleTracker.cpp) |
| 传递区三态和覆盖率 | [blockDetector.cpp](../src/blockDetector.cpp) |
| RViz 标记、颜色和清理 | [extractionDisplay.cpp](../src/extractionDisplay.cpp) |
| 日志文字、统计周期和耗时 | [pipelineDebug.cpp](../src/pipelineDebug.cpp) |
| 两条分支、消息组装和定时器 | [main.cpp](../src/main.cpp) |
| 启动覆盖项 | [tracker.launch.py](../launch/tracker.launch.py) |
