# FAST-LIO 中文快速上手（ROS 2 分支）

FAST-LIO（Fast LiDAR-Inertial Odometry）是香港大学 MaRS 实验室的激光-惯性里程计。它用紧耦合的迭代扩展卡尔曼滤波，把激光点云和 IMU 融合在一起，适合快速运动、噪声大或几何退化的场景。本仓库是 FAST-LIO 2：用 [ikd-Tree](https://github.com/hku-mars/ikd-Tree) 做增量建图，可以直接对原始点做 scan-to-map，不必先提特征。

本文档对应当前 **ROS 2** 分支（`ROS2`）的源码。英文说明见 [readme.md](readme.md)，其中部分命令仍是 ROS 1 写法，以本文和源码为准。论文：

- [FAST-LIO2: Fast Direct LiDAR-inertial Odometry](doc/fast_lio_2.pdf)
- [FAST-LIO（arXiv）](https://arxiv.org/abs/2010.08196)

仓库根目录是 colcon 工作空间，里面有四个功能包：

| 包 | 角色 | 包内说明 |
| --- | --- | --- |
| `ikd_tree` | 增量 k-d 树 | [ikd_tree/readme.md](ikd_tree/readme.md) |
| `manifold_toolkit` | 流形类型和复合流形，头文件库 | [manifold_toolkit/readme.md](manifold_toolkit/readme.md) |
| `ikfom` | 流形上的迭代卡尔曼滤波，头文件库，依赖 `manifold_toolkit` | [ikfom/readme.md](ikfom/readme.md) |
| `fast_lio` | 里程计节点，依赖 `ikd_tree` 和 `ikfom` | [fast_lio/readme.md](fast_lio/readme.md) |

可执行文件是 `fastlio_mapping`。平时用 `fast_lio/launch/mapping.launch.py`，需要 gdb 时用 `fast_lio/launch/gdb_debug.launch.py`。配置是 `fast_lio/config/mid360.yaml`。节点内部的数据流、源码文件和状态定义见 [fast_lio/readme.md](fast_lio/readme.md)。

## 1. 环境

| 依赖 | 版本 |
| --- | --- |
| Ubuntu | 24.04 |
| ROS 2 | Jazzy。`fast_lio` 只在这个发行版上编译 |
| PCL | >= 1.8，apt 自带即可 |
| Eigen | >= 3.3.4，apt 自带即可 |

本包不依赖 `livox_ros_driver2`。Livox 雷达由单独启动的驱动节点发布 `sensor_msgs/PointCloud2` 和 `sensor_msgs/Imu`，本节点只订阅这两个标准消息。驱动按 [livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2) 安装，`xfer_format` 必须为 `0`（PointCloud2）。`msg_*_launch.py` 默认 `xfer_format = 1`，发的是 `CustomMsg`，本包不订阅这种消息；MID-360 用 `rviz_MID360_launch.py`。

x86_64 上，CPU 核心数大于 4 时会打开多线程近邻搜索（`MP_EN`，3 核）；4 核时用 2 核。其他架构关闭多线程。

## 2. 编译

在本仓库根目录编译。`fast_lio` 依赖 `ikd_tree` 和 `ikfom`，`ikfom` 再依赖 `manifold_toolkit`，colcon 会按依赖顺序一起编：

```bash
cd ~/github/learning_fast_lio
rosdep install --from-paths . --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

使用自编译 PCL 时，在 `~/.bashrc` 里设置 `export PCL_ROOT=/你的/PCL路径`。

`fast_lio/CMakeLists.txt` 把 `ROOT_DIR` 定成 **fast_lio 包的源码目录**。运行日志写到 `fast_lio/runtime_log/`，不随 install 空间走。

## 3. 启动

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch fast_lio mapping.launch.py
```

配置只有 `fast_lio/config/mid360.yaml`。`config_file` 默认就是它。

| launch 参数 | 默认 | 作用 |
| --- | --- | --- |
| `config_file` | `mid360.yaml` | `config_path` 下的 yaml 文件名 |
| `config_path` | 包内 `share/fast_lio/config` | yaml 所在目录，可指到自己的配置 |
| `rviz` | `true` | 是否启动 RViz2 |
| `rviz_cfg` | `share/fast_lio/rviz/fastlio.rviz` | RViz 配置 |
| `use_sim_time` | `false` | 为 true 时使用 `/clock`。播 bag 时打开 |

关掉 RViz：

```bash
ros2 launch fast_lio mapping.launch.py rviz:=false
```

用 gdb 启动同一节点，参数仍然读 `mid360.yaml`，不另开 RViz：

```bash
ros2 launch fast_lio gdb_debug.launch.py
```

IMU 和雷达必须时间同步。每个点都要带 `timestamp`，否则运动去畸变会失效。点云缺少该字段时，PCL 会打印找不到 `timestamp`。

外参已知时，把对应 yaml 里的 `mapping.extrinsic_estimation_enable` 设为 `false`。在线估计只适合初值接近真值的情况；严格初始化请用 [LI-Init](https://github.com/hku-mars/LiDAR_IMU_Init)。

外参定义：**雷达在 IMU 坐标系下的位姿**（IMU 是基准）。`extrinsic_T` 是平移（米），`extrinsic_R` 是 3×3 旋转矩阵，按行展开。

## 4. 播包

包需要是 ROS 2 格式，并带 `--clock` 播放。ROS 1 bag 的转换见 [rosbags：Convert rosbag versions](https://ternaris.gitlab.io/rosbags/topics/convert.html)。点云必须是 MID-360 的 `PointCloud2`，字段包含 `timestamp`。

```bash
ros2 launch fast_lio mapping.launch.py use_sim_time:=true
# 另一个终端
ros2 bag play 你的bag目录 --clock
```

里程计时间不动时，先确认 launch 带了 `use_sim_time:=true`，并且 `ros2 bag play` 带了 `--clock`。

## 5. 实机

只支持 Livox MID-360。节点订阅 `sensor_msgs/PointCloud2`，点字段需要 `x y z intensity tag line timestamp`。`timestamp` 是驱动写入的绝对时间（纳秒），节点用它相对消息头的差值做运动去畸变，换算成毫秒后写进 `curvature`。

```bash
# 终端 1：驱动单独启动，发布 PointCloud2
ros2 launch livox_ros_driver2 rviz_MID360_launch.py
# 终端 2
ros2 launch fast_lio mapping.launch.py
```

`fast_lio/config/mid360.yaml` 的默认话题是 `/livox/lidar` 和 `/livox/imu`。盲区 0.5 m，视场角 360°，最远距离 100 m，外参平移 `[-0.011, -0.02329, 0.04412]`，在线估计外参默认打开。线数 `scan_line` 是 4。驱动的 `xfer_format` 需要是 `0`，这样点云才是带 `timestamp` 的 `PointCloud2`。改帧率时，改驱动里的 `publish_freq` 后重新编译驱动。

外接 IMU 时，改 `common.lid_topic`、`common.imu_topic`，并填入实测外参。

没有硬件同步时，可以把 `common.time_sync_enable` 设为 `true`。点云回调里，首帧雷达与 IMU 相差超过 1 秒时，用软件对齐一次。精度有限，只在确实无法做外部同步时打开。已知的固定时延写在 `time_offset_lidar_to_imu`（秒，雷达时间减去该值得到对齐后的时间）；不确定就保持 `0.0`。

## 6. 输出

可执行文件是 `fastlio_mapping`，ROS 节点名是 `lidar_mapping_node`。话题名在代码里写死，带前导 `/`，不随节点名改变。

| 话题 | 类型 | 何时发布 |
| --- | --- | --- |
| `/Odometry` | `nav_msgs/msg/Odometry` | 每帧。`frame_id=camera_init`，`child_frame_id=body`。位姿协方差来自滤波协方差的前 6 维 |
| `/path` | `nav_msgs/msg/Path` | `publish.path_enable` 为 true 时，每 10 帧追加一个位姿 |
| `/cloud_registered` | `sensor_msgs/msg/PointCloud2` | `publish.scan_publish_enable` 为 true。世界系，`frame_id=camera_init` |
| `/cloud_registered_body` | `sensor_msgs/msg/PointCloud2` | 上面打开，且 `scan_bodyframe_publish_enable` 为 true。IMU 机体系，`frame_id=body` |
| `/cloud_effected` | `sensor_msgs/msg/PointCloud2` | `publish.effect_map_enable` 为 true。参与匹配的有效点，世界系 |
| `/Laser_map` | `sensor_msgs/msg/PointCloud2` | `publish.map_enable` 为 true。每 1 秒发布一次累积点云，世界系 |
| TF `camera_init` → `body` | — | 与里程计同一时刻 |

`camera_init` 是第一帧 IMU 所在的世界系，`body` 是当前 IMU 系。

`dense_publish_enable` 为 false 时，`/cloud_registered` 和 `/Laser_map` 使用降采样后的点。

## 7. 保存点云地图

当前源码里，退出时写 `fast_lio/pcd/scans.pcd` 的累积代码已被注释，`pcd_save.interval` 因此也不再生效。Ctrl+C 后不会得到 `scans.pcd`。

可用的存图路径是服务 `/map_save`（`std_srvs/srv/Trigger`）：

1. `publish.map_enable: true`：每秒把一帧世界系点云累进内存，并发布 `/Laser_map`。`mid360.yaml` 默认打开。
2. `pcd_save.pcd_save_enable: true`：允许服务写盘。`mid360.yaml` 默认是 true。
3. 调用服务后，点云写到参数 `map_file_path`。默认是 `./test.pcd`，相对**启动 launch 时的工作目录**，不是包目录。

```bash
ros2 service call /map_save std_srvs/srv/Trigger
pcl_viewer test.pcd
```

`map_enable` 没开时，服务仍会返回成功，但写出去的是空点云。累积发生在内存里，长序列会占用内存并影响实时性。只看里程计时保持 `map_enable: false`。

`pcl_viewer` 里按 `1`–`5` 切换着色：随机、X、Y、Z、强度。

## 8. 常用参数

参数全部来自 yaml，launch 只额外传入 `use_sim_time`。ROS 2 参数名用 `.` 而不是 `/`。

**话题与时间**（`common.*`）

- `lid_topic`、`imu_topic`
- `time_sync_enable`：首帧雷达与 IMU 相差超过 1 秒时做一次软件对齐
- `time_offset_lidar_to_imu`：IMU 回调都会减这个偏移

**预处理**（`preprocess.*`）

- `blind`：盲区半径（米），更近的点丢弃。`mid360.yaml` 默认 0.5
- `scan_line`：线数，`mid360.yaml` 默认 4

**建图**（`mapping.*`）

- `fov_degree`：视场角。代码里实际使用的半视场会再加 5°，并封顶到 179.9°
- `det_range`：最远使用距离（米）
- `extrinsic_estimation_enable`、`extrinsic_T`、`extrinsic_R`
- `acc_cov`、`gyr_cov`、`b_acc_cov`、`b_gyr_cov`：IMU 噪声与零偏随机游走。默认 `0.1 / 0.1 / 0.0001 / 0.0001`

**顶层**

- `feature_extract_enable`：默认 `false`，直接用原始点。打开后按扫描线提取面点
- `point_filter_num`：抽点间隔。`mid360.yaml` 默认 3
- `max_iteration`：迭代卡尔曼次数，`mid360.yaml` 为 3（代码缺省值是 4）
- `filter_size_surf`、`filter_size_map`：降采样体素（米），默认 0.5
- `cube_side_length`：局部地图立方体边长（米），`mid360.yaml` 为 1000
- `runtime_pos_log_enable`：为 true 时，退出后把耗时写到 `fast_lio/runtime_log/fast_lio_time_log.csv`。无论是否打开，启动时都会在 `fast_lio/runtime_log/` 下创建 `pos_log.txt`、`mat_pre.txt`、`mat_out.txt`、`dbg.txt`
- `map_file_path`：`/map_save` 的输出路径，默认 `./test.pcd`

**发布**（`publish.*`）

- `scan_publish_enable`：关掉则不发 `/cloud_registered` 和 `/cloud_registered_body`
- `dense_publish_enable`：`false` 时世界系点云更稀
- `scan_bodyframe_publish_enable`：是否发 `/cloud_registered_body`
- `path_enable`：是否发 `/path`。`mid360.yaml` 默认 true
- `effect_map_enable`：是否发 `/cloud_effected`，默认 false
- `map_enable`：是否每秒累积并发布 `/Laser_map`。`mid360.yaml` 默认 true

## 9. 常见问题

**Livox 有数据但程序不吃点云**  
节点只订阅 `sensor_msgs/msg/PointCloud2`。用 `ros2 topic info /livox/lidar -v` 看类型。若类型是 `livox_ros_driver2/msg/CustomMsg`，把驱动的 `xfer_format` 改成 `0`，或改用 `rviz_MID360_launch.py`。点字段需要 `intensity tag line timestamp`。

点云订阅使用 `SensorDataQoS`（Best Effort）。发布端若是 Best Effort，订阅端必须同样是 Best Effort；驱动默认的可靠发布可以和这个订阅匹配。对不上时，`ros2 topic info -v` 里双方没有同一条连接。

**找不到字段 `timestamp`**  
MID-360 的点云必须带 `timestamp`。换 `xfer_format: 0` 的驱动或对应的 bag。

**一开始就飞、或转弯就漂**  
先核对：IMU 与雷达是否同步、`extrinsic_T/R` 是否是「雷达在 IMU 系下」的位姿、`imu_topic` 是否提供角速度和线加速度。外参可靠时关闭 `extrinsic_estimation_enable`。播包时确认 `use_sim_time:=true` 且 `ros2 bag play --clock`。

**调用 `/map_save` 后文件是空的**  
先把 `publish.map_enable` 设为 true，跑一段时间再调用服务。文件在启动 launch 的当前目录（默认 `test.pcd`），不在 `fast_lio/pcd/` 下。

**RViz 卡死**  
保持 `publish.path_enable` 为 false，或把 `dense_publish_enable`、`map_enable` 设为 false。`/path` 即使打开也只每 10 帧追加一次，但长轨迹仍会变大。

## 10. 相关工作

- [ikd-Tree](https://github.com/hku-mars/ikd-Tree)：增量 k-d 树
- [IKFoM](https://github.com/hku-mars/IKFoM)：流形上的迭代卡尔曼滤波工具
- [LI-Init](https://github.com/hku-mars/LiDAR_IMU_Init)：雷达-IMU 外参与时间偏移初始化
- [FAST-LIO-LOCALIZATION](https://github.com/HViktorTsoi/FAST_LIO_LOCALIZATION)：在 FAST-LIO 上加重定位
- [FAST-LIVO](https://github.com/hku-mars/FAST-LIVO) / [FAST-LIVO2](https://github.com/hku-mars/FAST-LIVO2)：激光-惯性-视觉里程计
- [R2LIVE](https://github.com/hku-mars/r2live)：以 FAST-LIO 为激光-惯性前端
