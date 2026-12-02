# FAST-LIO 中文快速上手（ROS 2 分支）

FAST-LIO（Fast LiDAR-Inertial Odometry）是香港大学 MaRS 实验室的激光-惯性里程计。它用紧耦合的迭代扩展卡尔曼滤波，把激光点云和 IMU 融合在一起，适合快速运动、噪声大或几何退化的场景。本仓库是 FAST-LIO 2：用 [ikd-Tree](https://github.com/hku-mars/ikd-Tree) 做增量建图，可以直接对原始点做 scan-to-map，不必先提特征。

本文档对应当前 **ROS 2** 分支（`ROS2`）的源码。英文说明见 [README.md](README.md)，其中部分命令仍是 ROS 1 写法，以本文和源码为准。论文：

- [FAST-LIO2: Fast Direct LiDAR-inertial Odometry](doc/Fast_LIO_2.pdf)
- [FAST-LIO（arXiv）](https://arxiv.org/abs/2010.08196)

可执行文件是 `fastlio_mapping`，唯一的 ROS 2 启动文件是 `launch/mapping.launch.py`。不同雷达靠 `config/` 下的 yaml 切换，不再使用 `mapping_avia.launch` 这类 ROS 1 launch。

## 1. 环境

| 依赖 | 版本 |
| --- | --- |
| Ubuntu | >= 20.04 |
| ROS 2 | >= Foxy，建议 Humble。Foxy / Galactic 在 `CMakeLists.txt` 里走旧的接口链接方式 |
| PCL | >= 1.8，apt 自带即可 |
| Eigen | >= 3.3.4，apt 自带即可 |
| Python | 编译需要 `Python.h`（`python3-dev`） |
| livox_ros_driver2 | 必须安装并 source。`package.xml` 和 CMake 都依赖它；Livox 的 `CustomMsg` 在编译期就会用到 |

Livox 驱动按 [livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2) 安装。编译本包之前，先 source 驱动所在的工作空间，例如：

```bash
source ~/ws_livox/install/setup.bash
```

x86_64 上，CPU 核心数大于 4 时会打开多线程近邻搜索（`MP_EN`，3 核）；4 核时用 2 核。其他架构关闭多线程。

## 2. 编译

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/hku-mars/FAST_LIO.git -b ROS2 --recursive
cd ..
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install --packages-select fast_lio
source install/setup.bash
```

`--recursive` 用来拉取子模块 `include/ikd-Tree`（`.gitmodules` 指向 `hku-mars/ikd-Tree` 的 `fast_lio` 分支）。已经克隆但没有子模块时：

```bash
cd ~/ros2_ws/src/FAST_LIO
git submodule update --init
```

编译前必须已经 source `livox_ros_driver2`，否则 `find_package(livox_ros_driver2)` 会失败。使用自编译 PCL 时，在 `~/.bashrc` 里设置 `export PCL_ROOT=/你的/PCL路径`。

`CMakeLists.txt` 把 `ROOT_DIR` 定成**编译时的源码目录**。运行日志写到该目录下的 `Log/`，不随 install 空间走。

## 3. 启动

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch fast_lio mapping.launch.py config_file:=avia.yaml
```

`config_file` 默认是 `mid360.yaml`。可选文件都在 `config/`：`avia.yaml`、`horizon.yaml`、`mid360.yaml`、`velodyne.yaml`、`ouster64.yaml`。

| launch 参数 | 默认 | 作用 |
| --- | --- | --- |
| `config_file` | `mid360.yaml` | `config_path` 下的 yaml 文件名 |
| `config_path` | 包内 `share/fast_lio/config` | yaml 所在目录，可指到自己的配置 |
| `rviz` | `true` | 是否启动 RViz2 |
| `rviz_cfg` | `share/fast_lio/rviz/fastlio.rviz` | RViz 配置 |
| `use_sim_time` | `false` | 为 true 时使用 `/clock`。播 bag 时打开 |

关掉 RViz：

```bash
ros2 launch fast_lio mapping.launch.py config_file:=avia.yaml rviz:=false
```

IMU 和雷达必须时间同步。每个点都要带时间戳，否则运动去畸变会失效。PCL 打印 `Failed to find match for field 'time'.`（Ouster 则是字段 `t`）就说明点时间戳缺失。

外参已知时，把对应 yaml 里的 `mapping.extrinsic_est_en` 设为 `false`。在线估计只适合初值接近真值的情况；严格初始化请用 [LI-Init](https://github.com/hku-mars/LiDAR_IMU_Init)。

外参定义：**雷达在 IMU 坐标系下的位姿**（IMU 是基准）。`extrinsic_T` 是平移（米），`extrinsic_R` 是 3×3 旋转矩阵，按行展开。

## 4. 播包

官方示例 bag 是 ROS 1 格式，需要先转成 ROS 2，再带 `--clock` 播放。转换方式见 [rosbags：Convert rosbag versions](https://ternaris.gitlab.io/rosbags/topics/convert.html)。

**Livox Avia**（[示例 bag](https://drive.google.com/drive/folders/1CGYEJ9-wWjr8INyan6q1BZz_5VtGB-fP?usp=sharing)）：

```bash
ros2 launch fast_lio mapping.launch.py config_file:=avia.yaml use_sim_time:=true
# 另一个终端
ros2 bag play 你的bag目录 --clock
```

**Velodyne HDL-32E**（[示例 bag](https://drive.google.com/drive/folders/1VBK5idI1oyW0GC_I_Hxh63aqam3nocNK?usp=sharing)。NCLT 原始数据转 bag 的脚本见[这里](https://drive.google.com/file/d/1leh7DxbHx29DyS1NJkvEfeNJoccxH7XM/view)）：

```bash
ros2 launch fast_lio mapping.launch.py config_file:=velodyne.yaml use_sim_time:=true
ros2 bag play 你的bag目录 --clock
```

Ouster 把 `config_file` 换成 `ouster64.yaml`。播包时若里程计时间不动，先确认 launch 带了 `use_sim_time:=true`，并且 `ros2 bag play` 带了 `--clock`。

## 5. 实机

### 5.1 Livox Avia / Horizon / MID-360（CustomMsg）

`lidar_type: 1` 时，节点只订阅 `livox_ros_driver2/msg/CustomMsg`。驱动必须发布这种消息（点里带 `offset_time`），不要用只发 `sensor_msgs/PointCloud2` 的 launch。MID-360 示例：

```bash
# 终端 1
ros2 launch fast_lio mapping.launch.py config_file:=mid360.yaml
# 终端 2
ros2 launch livox_ros_driver2 msg_MID360_launch.py
```

Avia、Horizon 同样把 `config_file` 换成 `avia.yaml` 或 `horizon.yaml`，并改用对应雷达的 msg launch。改帧率时，改驱动里的 `publish_freq` 后重新编译驱动。

三份配置的默认话题都是 `/livox/lidar` 和 `/livox/imu`：

| 雷达 | 配置 | lidar_type | 订阅类型 | 盲区 (m) | 视场角 | 最远距离 (m) | 默认外参平移 (m) | 在线估计外参 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Avia | `config/avia.yaml` | 1 | CustomMsg | 4 | 90 | 450 | `[0.04165, 0.02326, -0.0284]` | 关 |
| Horizon | `config/horizon.yaml` | 1 | CustomMsg | 4 | 100 | 260 | `[0.05512, 0.02226, -0.0297]` | 开 |
| MID-360 | `config/mid360.yaml` | 1 | CustomMsg | 0.5 | 360 | 100 | `[-0.011, -0.02329, 0.04412]` | 开 |

外接 IMU 时，改 `common.lid_topic`、`common.imu_topic`，并填入实测外参。`avia.yaml` 的话题和外参同样适用于 Mid-70、Mid-40 等其他 Livox 雷达，只要消息仍是 `CustomMsg`。

没有硬件同步时，可以把 `common.time_sync_en` 设为 `true`。这个开关**只在 `lidar_type: 1` 的回调里生效**：首帧雷达与 IMU 相差超过 1 秒时，用软件对齐一次。精度有限，只在确实无法做外部同步时打开。已知的固定时延写在 `time_offset_lidar_to_imu`（秒，雷达时间减去该值得到对齐后的 IMU 时间），这项对所有雷达都生效；不确定就保持 `0.0`。

### 5.2 Velodyne

编辑 `config/velodyne.yaml` 后：

```bash
ros2 launch fast_lio mapping.launch.py config_file:=velodyne.yaml
```

需要核对的项：

1. `common.lid_topic`：默认 `/velodyne_points`
2. `common.imu_topic`：默认 `/imu/data`
3. `preprocess.lidar_type`：`2`。此时订阅 `sensor_msgs/PointCloud2`，QoS 为 `SensorDataQoS`（Best Effort）
4. `preprocess.scan_line`：线数，默认 32。点里要有 `ring`
5. `preprocess.scan_rate`：转速，单位 Hz，默认 10。点云没有 `time` 字段时，用它按方位角补时间
6. `preprocess.timestamp_unit`：`time` 字段的单位，`0` 秒、`1` 毫秒、`2` 微秒、`3` 纳秒。默认 `2`
7. `mapping.extrinsic_T` / `extrinsic_R`：默认平移 `[0, 0, 0.28]`，旋转为单位阵

点类型需要字段 `x y z intensity time ring`。`time_sync_en` 对这种 PointCloud2 不生效。

### 5.3 Ouster

```bash
ros2 launch fast_lio mapping.launch.py config_file:=ouster64.yaml
```

`config/ouster64.yaml`：`lidar_type: 3`，话题默认 `/os_cloud_node/points` 和 `/os_cloud_node/imu`，`scan_line: 64`，时间戳字段是 `t`，单位默认纳秒（`timestamp_unit: 3`），盲区 4 m，最远 150 m，外参默认零。点类型需要 `x y z intensity t reflectivity ring ambient range`。非有限坐标的点会被丢掉。

### 5.4 其他 PointCloud2

`preprocess.h` 里的雷达类型：

| `lidar_type` | 枚举 | 输入 | 处理 |
| --- | --- | --- | --- |
| 1 | `AVIA` | `livox_ros_driver2/msg/CustomMsg` | 使用点内 `offset_time`（微秒） |
| 2 | `VELO16` | `PointCloud2` | 字段 `time`、`ring` |
| 3 | `OUST64` | `PointCloud2` | 字段 `t`、`ring` |
| 4 | `MID360` | `PointCloud2` | 字段 `x y z reflectivity tag line`。没有逐点时间，按方位角和 `scan_rate` 估计 |
| 其他 | — | `PointCloud2` | 只读 `x y z intensity`，逐点时间记为 0，扫描内不去畸变 |

只有 `1` 走 CustomMsg 订阅；其余都走 `PointCloud2`。仓库里的 `mid360.yaml` 仍是 `lidar_type: 1`，对应驱动的 CustomMsg。若 MID-360 只发布标准点云，把 `lidar_type` 改成 `4`，并确认点字段与上表一致。

本分支没有 `marsim.yaml`，也没有 MARSIM 的 launch。

## 6. 输出

节点名是 `fastlio_mapping`。话题名在代码里写死，带前导 `/`，不随节点名改变。

| 话题 | 类型 | 何时发布 |
| --- | --- | --- |
| `/Odometry` | `nav_msgs/msg/Odometry` | 每帧。`frame_id=camera_init`，`child_frame_id=body`。位姿协方差来自滤波协方差的前 6 维 |
| `/path` | `nav_msgs/msg/Path` | `publish.path_en` 为 true 时，每 10 帧追加一个位姿 |
| `/cloud_registered` | `sensor_msgs/msg/PointCloud2` | `publish.scan_publish_en` 为 true。世界系，`frame_id=camera_init` |
| `/cloud_registered_body` | `sensor_msgs/msg/PointCloud2` | 上面打开，且 `scan_bodyframe_pub_en` 为 true。IMU 机体系，`frame_id=body` |
| `/cloud_effected` | `sensor_msgs/msg/PointCloud2` | `publish.effect_map_en` 为 true。参与匹配的有效点，世界系 |
| `/Laser_map` | `sensor_msgs/msg/PointCloud2` | `publish.map_en` 为 true。每 1 秒发布一次累积点云，世界系 |
| TF `camera_init` → `body` | — | 与里程计同一时刻 |

`camera_init` 是第一帧 IMU 所在的世界系，`body` 是当前 IMU 系。

`dense_publish_en` 为 false 时，`/cloud_registered` 和 `/Laser_map` 使用降采样后的点。

## 7. 保存点云地图

当前源码里，退出时写 `PCD/scans.pcd` 的累积代码已被注释，`pcd_save.interval` 因此也不再生效。Ctrl+C 后不会得到 `scans.pcd`。

可用的存图路径是服务 `/map_save`（`std_srvs/srv/Trigger`）：

1. `publish.map_en: true`：每秒把一帧世界系点云累进内存，并发布 `/Laser_map`。只有 `mid360.yaml` 默认打开了这一项。
2. `pcd_save.pcd_save_en: true`：允许服务写盘。各 yaml 默认都是 true。
3. 调用服务后，点云写到参数 `map_file_path`。各 yaml 默认是 `./test.pcd`，相对**启动 launch 时的工作目录**，不是包目录。

```bash
ros2 service call /map_save std_srvs/srv/Trigger
pcl_viewer test.pcd
```

`map_en` 没开时，服务仍会返回成功，但写出去的是空点云。累积发生在内存里，长序列会占用内存并影响实时性。只看里程计时保持 `map_en: false`。

`pcl_viewer` 里按 `1`–`5` 切换着色：随机、X、Y、Z、强度。

## 8. 常用参数

参数全部来自 yaml，launch 只额外传入 `use_sim_time`。ROS 2 参数名用 `.` 而不是 `/`。

**话题与时间**（`common.*`）

- `lid_topic`、`imu_topic`
- `time_sync_en`：仅 `lidar_type: 1` 有效
- `time_offset_lidar_to_imu`：所有雷达的 IMU 回调都会减这个偏移

**预处理**（`preprocess.*`）

- `lidar_type`：见第 5.4 节
- `blind`：盲区半径（米），更近的点丢弃
- `scan_line`：线数。Avia / Horizon 默认 6，MID-360 默认 4，Velodyne 默认 32，Ouster 默认 64
- `scan_rate`、`timestamp_unit`：机械雷达，以及 `lidar_type: 4` 的方位角计时

**建图**（`mapping.*`）

- `fov_degree`：视场角。代码里实际使用的半视场会再加 5°，并封顶到 179.9°
- `det_range`：最远使用距离（米）
- `extrinsic_est_en`、`extrinsic_T`、`extrinsic_R`
- `acc_cov`、`gyr_cov`、`b_acc_cov`、`b_gyr_cov`：IMU 噪声与零偏随机游走。各 yaml 默认 `0.1 / 0.1 / 0.0001 / 0.0001`

**顶层**

- `feature_extract_enable`：默认 `false`，直接用原始点。`lidar_type` 为 4 或其他值时，这条不生效
- `point_filter_num`：抽点间隔。Avia / Horizon / MID-360（CustomMsg）/ Ouster 默认 3，Velodyne 默认 4。`lidar_type` 为 4 或其他值时不抽点
- `max_iteration`：迭代卡尔曼次数，各 yaml 为 3（代码缺省值是 4）
- `filter_size_surf`、`filter_size_map`：降采样体素（米），默认 0.5
- `cube_side_length`：局部地图立方体边长（米），各 yaml 为 1000
- `runtime_pos_log_enable`：为 true 时，退出后把耗时写到源码目录 `Log/fast_lio_time_log.csv`。无论是否打开，启动时都会在 `Log/` 下创建 `pos_log.txt`、`mat_pre.txt`、`mat_out.txt`、`dbg.txt`
- `map_file_path`：`/map_save` 的输出路径，默认 `./test.pcd`

**发布**（`publish.*`）

- `scan_publish_en`：关掉则不发 `/cloud_registered` 和 `/cloud_registered_body`
- `dense_publish_en`：`false` 时世界系点云更稀
- `scan_bodyframe_pub_en`：是否发 `/cloud_registered_body`
- `path_en`：是否发 `/path`。MID-360 配置默认 true，其余默认 false
- `effect_map_en`：是否发 `/cloud_effected`，默认 false
- `map_en`：是否每秒累积并发布 `/Laser_map`，默认 false

## 9. 常见问题

**编译找不到 `livox_ros_driver2`**  
先编译驱动并 `source ~/ws_livox/install/setup.bash`，再编译本包。缺 `Python.h` 时安装 `python3-dev`。

**Livox 有数据但程序不吃点云**  
`lidar_type: 1` 只认 `livox_ros_driver2/msg/CustomMsg`。用 `ros2 topic info /livox/lidar -v` 看类型。类型是 `sensor_msgs/msg/PointCloud2` 时，改用发布 CustomMsg 的驱动 launch，或把 `lidar_type` 改成 `4`（字段必须是 Livox 的 `reflectivity/tag/line`）。

另外，CustomMsg 订阅用的是可靠 QoS、队列深度 20；PointCloud2 订阅是 Best Effort。发布端与订阅端可靠性不一致时，`ros2 topic info -v` 里能看到双方没有匹配。

**`Failed to find match for field 'time'`**  
Velodyne 路径要求点字段 `time`（Ouster 是 `t`）。换带该字段的驱动或 bag，并设对 `timestamp_unit`。

**一开始就飞、或转弯就漂**  
先核对：IMU 与雷达是否同步、`extrinsic_T/R` 是否是「雷达在 IMU 系下」的位姿、`imu_topic` 是否提供角速度和线加速度。外参可靠时关闭 `extrinsic_est_en`。播包时确认 `use_sim_time:=true` 且 `ros2 bag play --clock`。

**调用 `/map_save` 后文件是空的**  
先把 `publish.map_en` 设为 true，跑一段时间再调用服务。文件在启动 launch 的当前目录（默认 `test.pcd`），不在包的 `PCD/` 下。

**RViz 卡死**  
保持 `publish.path_en` 为 false，或把 `dense_publish_en`、`map_en` 设为 false。`/path` 即使打开也只每 10 帧追加一次，但长轨迹仍会变大。

## 10. 相关工作

- [ikd-Tree](https://github.com/hku-mars/ikd-Tree)：增量 k-d 树
- [IKFoM](https://github.com/hku-mars/IKFoM)：流形上的迭代卡尔曼滤波工具
- [LI-Init](https://github.com/hku-mars/LiDAR_IMU_Init)：雷达-IMU 外参与时间偏移初始化
- [FAST-LIO-LOCALIZATION](https://github.com/HViktorTsoi/FAST_LIO_LOCALIZATION)：在 FAST-LIO 上加重定位
- [FAST-LIVO](https://github.com/hku-mars/FAST-LIVO) / [FAST-LIVO2](https://github.com/hku-mars/FAST-LIVO2)：激光-惯性-视觉里程计
- [R2LIVE](https://github.com/hku-mars/r2live)：以 FAST-LIO 为激光-惯性前端
