# uav-fc-imu 分支：面向无人机（Mid-360 + 飞控 IMU）的 FAST-LIO2 修改

基于官方 `ROS2` 分支（cc3c9e8）。配合以下仓库使用：

- [`fc_imu_sync`](https://github.com/kumarwzx/fc_imu_sync)：把飞控 IMU 硬件对时到雷达时钟，发布 `/fc_imu`；
- [`ekf_pose_ros2`](https://github.com/kumarwzx/ekf_pose_ros2)：把 `/Odometry`（含速度）与 `/fc_imu` 融合成 IMU 频率的里程计，给 MPC 用。

所有新参数都有默认值；关掉对应开关后行为与官方一致。

## 修改内容

| # | 修改 | 参数（默认值） | 为什么 |
|---|------|----------------|--------|
| 1 | **重力对齐**：初始化时把姿态旋转到"测得的比力方向 = 世界 +z"，重力状态设为 `(0,0,-g)`；初始 yaw 保持不变（最小旋转） | `common.gravity_align` (true) | 官方把世界系定义为"第一帧 IMU 系"。如果起飞时机体不水平，世界系的 z 轴就不竖直，MPC 的高度/水平控制会耦合。 |
| 2 | 初始化平均的 IMU 样本数可配置，并打印静止检查结果 | `common.imu_init_count` (200) | 官方只平均 10 个样本（200 Hz 下才 50 ms），噪声直接变成初始倾角误差。初始化时若加速度标准差 > 0.2 m/s² 或角速度 > 0.1 rad/s，会打印 WARNING。 |
| 3 | `/Odometry` 填写 twist：线速度 = 滤波器状态速度，角速度 = 去偏置后的机体角速度；twist 协方差取速度块 | `publish.odom_velocity_en` (true)、`publish.odom_velocity_frame` (`world` / `body`) | 官方的 twist 全是 0；`ekf_pose_ros2` 需要用这个速度。默认 `world`（`camera_init` 系），和 `ekf_pose` 的 `odom_velocity_frame: world` 对应。 |
| 4 | 位姿协方差修正：发布**前**填写，且按 ROS 顺序（x y z rx ry rz） | — | 官方在 publish 之后才填（发出去的是上一帧的协方差），并且把位置块和姿态块对调了。 |
| 5 | IMU 订阅队列 10 → 2000 | `common.imu_queue_depth` (2000) | 处理扫描和接收 IMU 在同一个线程。200 Hz 下某帧处理超过 50 ms，队列深度 10 就会丢 IMU 样本，积分出现空洞。 |
| 6 | C++14 → C++17 | — | Humble 的 rclcpp 以及新版 PCL（≥1.13）都要求 C++17；Jetson 上 apt 装的 PCL 1.12 同样兼容。 |
| 8 | **支持驱动的 PointCloud2 格式**：新增 `lidar_type: 5`，读取 `x y z intensity tag line offset_time`（`offset_time` 为 uint32，单位 ns，相对 `header.stamp`） | `preprocess.lidar_type` (配置里已设为 5) | [`kumarwzx/livox_ros_driver2`](https://github.com/kumarwzx/livox_ros_driver2) 默认 `xfer_format = 0`，发的是这种 PointCloud2（在 Jetson 上比 CustomMsg 省约 38 ms/帧的序列化时间）。官方的 `lidar_type: 1` 只订阅 CustomMsg，收不到数据；官方的 `lidar_type: 4` 不读逐点时间，而是按旋转式雷达从方位角估算，对 Mid-360 的非重复扫描是错的。新处理函数和 CustomMsg 的处理逻辑一致（tag 过滤、`point_filter_num`、`blind`、真实逐点时间）。 |
| 7 | 新配置 `config/mid360_fc_imu.yaml` | — | `imu_topic: /fc_imu`，`time_sync_en: false`，`time_offset_lidar_to_imu: 0.0`，以及上面这些新参数。 |

## 上机前必须做

0. **雷达驱动格式要和 `lidar_type` 对应**：驱动 `xfer_format = 0`（PointCloud2，你的 fork 的默认值）对应 `lidar_type: 5`；`xfer_format = 1`（CustomMsg）对应 `lidar_type: 1`。配错时 FAST-LIO 不报错，只是一直收不到点云。
1. **外参**：把你现在用的配置里的 `extrinsic_T` / `extrinsic_R`（雷达在飞控 IMU 系下的位姿，FLU）复制到 `config/mid360_fc_imu.yaml`。模板里是单位阵占位，**不能直接用**（雷达朝机头倾斜，R 不是单位阵）。外参标好以后，把 `extrinsic_est_en` 设为 false。
2. **时间**：`time_sync_en` 保持 false，`time_offset_lidar_to_imu` 保持 0。`/fc_imu` 和雷达已经在同一个时钟上了，任何非零偏移都会被减到每一个 IMU 时间戳上。
3. **静止初始化**：启动 FAST-LIO 时让飞机静止放置、电机不转，等日志打印 `IMU init over 200 samples ... start tilt X deg` 之后再解锁。
4. 启动方式：
   ```bash
   ros2 launch fast_lio mapping.launch.py config_file:=mid360_fc_imu.yaml
   ```
   启动日志里会有一行 `[uav-fc-imu] gravity_align on, imu_init_count 200, ...`，用来确认参数生效。

## 输出约定

- `/Odometry`：`frame_id = camera_init`（重力对齐的世界系，z 朝上），`child_frame_id = body`（飞控 IMU 系），时间戳 = 扫描结束时刻（雷达时钟）。
- `twist.linear`：默认为世界系速度；`twist.angular`：机体系角速度。
- 协方差：`pose.covariance` 是 6×6，按 x y z rx ry rz 排列；`twist.covariance` 只填了线速度 3×3 块。

## 仿真验证（`test/uav_sim/`）

`sim_lio.py` 在一个带障碍物的房间里，用射线投射生成 Mid-360 风格的扫描（默认是驱动的 PointCloud2 格式，`LIDAR_FMT=custom` 时为 CustomMsg）（10 Hz，逐点时间偏移，含运动畸变），同时生成 200 Hz 的 `/fc_imu`（含重力、噪声、陀螺零偏，以及 0.065 m/s² 的水平加速度计零偏）。飞机在 roll 8° / pitch 5° 的斜面上静止 4 s，之后平移 4 m×2 m、爬升 0.6 m，同时偏航 40°。`eval.py` 把录到的 `/Odometry` 与真值比较。

| 指标（gravity_align on） | 结果 |
|---|---|
| 倾角误差（估计的"上"方向 vs 真值） | 平均 0.36°，最大 0.44°（初始化时由加速度计零偏决定，约 0.37°；零偏为 0 时 ≤ 0.12°） |
| 高度变化误差 | 最大 1.0 cm（真值爬升 0.60 m） |
| 速度大小误差 | 平均 0.4 cm/s，最大 4.4 cm/s（峰值速度 1.16 m/s） |
| 机体角速度误差 | 0.002 rad/s |

gravity_align off 时，同一场景下世界系 z 轴相对竖直方向倾斜 9.4°（等于起始倾角）。

运行方法：先启动 `fastlio_mapping`，用拷贝出来的配置（`extrinsic_R` 为单位阵，`extrinsic_est_en: false`），再运行 `python3 sim_lio.py out.npy`，最后运行 `python3 eval.py out.npy on`。

> 仿真注意：如果起点高度正好让地面/天花板落在 0.5 m 体素边界上（完美平面 + 轴对齐），会出现体素混叠导致的缓慢漂移。这是仿真伪影，所以默认场景用离格的起点（`Z0=1.23 YAW0=17`）。
