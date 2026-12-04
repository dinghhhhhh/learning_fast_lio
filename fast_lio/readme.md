# fast_lio

激光-惯性里程计节点。订阅 `sensor_msgs/PointCloud2` 和 `sensor_msgs/Imu`，输出位姿、路径和局部地图。可执行文件是 `fastlio_mapping`，启动文件是 `launch/mapping.launch.py`。

怎么编译、接 MID-360、播包、改参数，写在仓库根目录的 [中文说明](../readme_cn.md)。英文上游说明在 [readme.md](../readme.md)，其中部分命令仍是 ROS 1 写法，以中文说明和源码为准。

本包只在 ROS 2 Jazzy 上编译。

## 和另外三个包的关系

仓库根目录是一个 colcon 工作空间。本包是唯一会跑起来的节点，另外三个是它用到的库：

| 包 | 在本节点里干什么 | 说明 |
| --- | --- | --- |
| [ikd_tree](../ikd_tree/readme.md) | 局部地图。插入、按盒子删除、k 近邻 | 点类型是 `PointXYZINormal` |
| [ikfom](../ikfom/readme.md) | 流形上的迭代卡尔曼滤波，类是 `esekfom::Esekf` | 预测和更新的公式在那边 |
| [manifold_toolkit](../manifold_toolkit/readme.md) | `vect`、`SO3`、`S2` 和复合状态 | 本包不直接依赖它，由 `ikfom` 引进来 |

状态和运动模型写在本包的 `src/use_ikfom.hpp`，滤波库只提供 `predict` 和 `update`。

## 一帧怎么走

`LidarMappingNode` 用 100 Hz 定时器取数据。世界系是第一帧 IMU 的坐标系，名字是 `camera_init`。点的 `curvature` 是相对帧起点的毫秒，不是几何曲率。

节点 `LidarMappingNode` 只订阅、发布和读参数。估计在 `LidarInertialOdometry` 里：

1. `syncPackages`：IMU 时间盖过本帧雷达结束时刻，才把这一帧交给后面。
2. `ImuProcess::process`：静止时估计重力和陀螺零偏；之后对每个 IMU 间隔 `predict`，再把点补偿到帧末的雷达系。
3. 体素降采样，在 ikd-Tree 里为每个点找近邻。
4. `shareModel` 填点到面残差，`updateIteratedDynShareModified` 更新状态。
5. `mapIncremental` 把点插进局部地图。靠近地图盒子边缘时，地图平移，滑出去的部分用 `deletePointBoxes` 丢掉。

开头 `INIT_TIME`（0.1 秒）只传播，不把点写入地图。第一帧有效点云只用来建树，不做匹配。

## 目录

```
fast_lio/
  src/lidar_inertial_odometry.hpp  算法接口，不含订阅和发布
  src/lidar_inertial_odometry.cpp  同步、去畸变、匹配、地图更新
  src/lidar_mapping_node.hpp       ROS 节点
  src/lidar_mapping_node.cpp       参数、话题、TF、服务和 main
  src/imu_processing.hpp   IMU 处理接口
  src/imu_processing.cpp   初始化、预测、运动去畸变
  src/pointcloud_preprocess.h    MID-360 点类型和点时间
  src/pointcloud_preprocess.cpp  MID-360 的 PointCloud2 解析
  src/use_ikfom.hpp        状态、输入、过程噪声和 f、dfDx、dfDw
  src/common_define.h      一帧测量、平面拟合、Pose6D 打包
  src/so3_math.h           旋转矩阵的 exp / log，去畸变用
  msg/Pose6D.msg           一次 IMU 间隔末尾的位姿，去畸变时回放
  config/mid360.yaml       唯一配置，Livox MID-360
  launch/mapping.launch.py     正常启动，可选 RViz2
  launch/gdb_debug.launch.py   用 gdb 启动同一节点
  rviz/fastlio.rviz
```

旋转矩阵的 exp / log 在 `src/so3_math.h`。滤波状态是 `Esekf<StateIkfom, 12, InputIkfom>`。

## 状态

```cpp
esekfom::Esekf<StateIkfom, 12, InputIkfom> kf_;
```

`12` 是过程噪声维数：陀螺噪声、加计噪声、陀螺零偏随机游走、加计零偏随机游走，各 3 维。成员名带下划线，和 `MTK_BUILD_MANIFOLD` 生成的字段一致。

| 成员 | 类型 | 切空间维数 | 误差状态下标 | 含义 |
| --- | --- | --- | --- | --- |
| `pos_` | `vect3` | 3 | 0 | 位置 |
| `rot_` | `SO3` | 3 | 3 | 姿态 |
| `offset_r_l_i_` | `SO3` | 3 | 6 | 雷达相对 IMU 的旋转 |
| `offset_t_l_i_` | `vect3` | 3 | 9 | 雷达相对 IMU 的平移 |
| `vel_` | `vect3` | 3 | 12 | 速度 |
| `bg_` | `vect3` | 3 | 15 | 陀螺零偏 |
| `ba_` | `vect3` | 3 | 18 | 加计零偏 |
| `grav_` | `S2` | 2 | 21 | 重力，模长固定为 9.809 |

切空间一共 23 维。嵌入空间是 24 维，因为重力向量是 3 个数、切空间只有 2 维。所以 `getF` 是 `24×1`，`dfDx` 是 `24×23`，`dfDw` 是 `24×12`。`getF` 的排列：0:3 速度，3:6 去零偏角速度，12:15 是 `R(a - ba) + g`，其余为 0。

`hShareModel` 用 5 个近邻拟合平面。残差是点到面的有符号距离，测量值取 0，所以写入滤波器的 `h` 是距离的相反数。`h_x_` 只有 12 列，对应位置、姿态、外参旋转、外参平移。关闭外参估计时，外参那 6 列写成 0。所有点共用标量方差 `LASER_POINT_COV`（0.001）。

初始化在 `ImuProcess::imuInit`：重力沿静止加计的反方向、长度为 `G_m_s2`（9.81），陀螺零偏取均值，外参写入 `offset_*`，再用 `changeX` / `changeP` 放进滤波器。

## 点云

只接受 Livox MID-360 的 `sensor_msgs/PointCloud2`。字段是 `x y z intensity tag line timestamp`。`timestamp` 是绝对时间（纳秒），相对消息头换成毫秒后写入 `curvature`。话题、外参和实机步骤见 [中文说明第 5 节](../readme_cn.md#5-实机)。

## 输出和存图

话题、TF 和 `/map_save` 的行为见 [中文说明第 6 节](../readme_cn.md#6-输出) 和 [第 7 节](../readme_cn.md#7-保存点云地图)。参数表在 [第 8 节](../readme_cn.md#8-常用参数)。
