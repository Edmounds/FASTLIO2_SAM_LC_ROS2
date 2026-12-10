# FASTLIO2_SAM_LC_ROS2 (`fastlio_ros2`)

基于 **FAST-LIO2 + GTSAM (ISAM2) 回环检测 + ICP 先验地图重定位** 的 ROS 2 Humble 激光 SLAM 功能包。默认适配 **Livox Mid-360** 固态激光雷达，开箱包含在线建图、回环优化、自动/手动存图、先验点云地图重定位与实时定位。

---

## 1. 项目结构

功能包名称为 `fastlio_ros2`，文件夹结构如下：

```text
FASTLIO2_SAM_LC_ROS2/
├── CMakeLists.txt
├── package.xml
├── LICENSE                         # Apache-2.0 开源协议
├── README.md                       # 项目说明文档
├── config/                         # 参数配置文件
│   ├── mapping.yaml                # 通用建图配置（带详细中文注释）
│   ├── mapping_indoor.yaml         # 室内建图配置（回环搜索半径 4.0m）
│   ├── mapping_outdoor.yaml        # 室外建图配置（回环搜索半径 18.0m）
│   ├── mapping_original.yaml       # 原版默认建图配置（回环搜索半径 9.0m）
│   └── localize.yaml               # 先验地图重定位与持续定位配置
├── launch/                         # 启动文件
│   ├── mapping_indoor.launch.py    # 室内建图 + RViz2（支持命令行改话题和存图路径）
│   ├── mapping_outdoor.launch.py   # 室外建图 + RViz2
│   ├── mapping_original.launch.py  # 原版参数建图 + RViz2
│   ├── mapping.launch.py           # 通用建图（可通过 config:= 指定任意 yaml）
│   ├── localize.launch.py          # 定位节点 + RViz2
│   ├── log_pose.launch.py          # 轨迹记录节点（保存时间戳与 XYZ 到文本）
│   └── temp_node.launch.py         # 纯 FAST-LIO2 前端里程计测试节点
├── srv/                            # 自定义 ROS 2 服务接口
│   ├── SaveMap.srv                 # 手动保存点云地图
│   ├── SlamReLoc.srv               # 传入 PCD 路径与初始位姿触发重定位
│   ├── SlamRelocCheck.srv          # 查询重定位是否成功
│   ├── SlamHold.srv                # 暂停定位并重置滤波器
│   ├── SlamStart.srv               # 恢复定位
│   └── MapConvert.srv              # 点云地图降采样并预计算法向量
├── rviz/
│   ├── mapping.rviz                # 建图可视化配置
│   └── localize.rviz               # 定位可视化配置
├── include/
│   ├── commons.h                   # 公共数据结构、Livox 点云转换、IMU/雷达时间同步
│   ├── lio_builder/                # FAST-LIO2 前端里程计与 IMU 预积分去畸变头文件
│   ├── localizer/                  # 粗精两级法向量 ICP 重定位头文件
│   ├── ikd-Tree/                   # 增量式 kd-Tree 实现
│   └── IKFoM_toolkit/              # 流形误差状态卡尔曼滤波 (ESIKF) 工具包
└── src/
    ├── map_builder_node.cpp        # 建图主节点（FAST-LIO2 + ISAM2 回环 + 存图）
    ├── localizer_node.cpp          # 定位主节点（FAST-LIO2 + ICP 全局配准修正）
    ├── pose_logger_node.cpp        # 里程计轨迹记录节点
    ├── temp_node.cpp               # 极简前端里程计测试节点
    ├── commons.cpp                 # 点云预处理、坐标转换、传感器同步实现
    ├── lio_builder/                # 前端状态估计与 IMU 处理实现
    └── localizer/                  # ICP 重定位算法实现
```

---

## 2. 环境依赖与编译

### 2.1 依赖项
- **系统与 ROS**：Ubuntu 22.04 + ROS 2 Humble
- **核心库**：PCL、Eigen3、GTSAM、OpenMP
- **雷达驱动**：[`Livox-SDK2`](https://github.com/Livox-SDK/Livox-SDK2) + [`livox_ros_driver2`](https://github.com/Livox-SDK/livox_ros_driver2)

安装 ROS 2 系统依赖库：

```bash
sudo apt update
sudo apt install -y \
  ros-humble-pcl-ros \
  ros-humble-pcl-conversions \
  ros-humble-tf2-eigen \
  ros-humble-gtsam \
  libpcl-dev \
  libeigen3-dev
```

### 2.2 编译
将本功能包与 `livox_ros_driver2` 放入工作空间的 `src/` 目录下，在工作空间根目录编译：

```bash
cd ~/slam_ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select livox_ros_driver2 fastlio_ros2
source install/setup.bash
```

> 使用 `--symlink-install` 后，后续修改 `config/*.yaml` 或 `launch/*.py` **无需重新编译**，直接重启节点即可生效。

---

## 3. 怎么配雷达（以 Livox Mid-360 为例）

### 3.1 配电脑有线网口 IP 与雷达 IP
1. **查雷达 IP**：Mid-360 出厂默认为静态 IP `192.168.1.1xx`，其中 `xx` 是雷达机身二维码下方 **SN 码的最后两位数字**（例如 SN 末尾为 `12`，则雷达 IP 是 `192.168.1.112`；部分批次直接设为了 `192.168.1.12`，不确定可用 Wireshark 抓包看广播源 IP）。
2. **设电脑网口 IP**：将电脑连接雷达的网口 IPv4 设为手动静态 IP：
   - IP 地址：`192.168.1.5`（只要在 `192.168.1.x` 网段且不和雷达冲突即可）
   - 子网掩码：`255.255.255.0`
3. **改驱动配置文件** `livox_ros_driver2/config/MID360_config.json`：
   - 把 `host_net_info` 里的 4 个 IP 全部改成**电脑静态 IP**（如 `192.168.1.5`）；
   - 把 `lidar_configs[0].ip` 改成**雷达实际 IP**（如 `192.168.1.12` 或 `192.168.1.1xx`）。

```json
"host_net_info" : {
  "cmd_data_ip" : "192.168.1.5",
  "push_msg_ip": "192.168.1.5",
  "point_data_ip": "192.168.1.5",
  "imu_data_ip" : "192.168.1.5",
  ...
},
"lidar_configs" : [
  {
    "ip" : "192.168.1.12",
    ...
  }
]
```

### 3.2 确认驱动点云格式（必看）
本包直接订阅 `livox_ros_driver2/msg/CustomMsg` 格式点云（需要利用每个激光点的 `offset_time` 进行 IMU 运动畸变补偿），**不支持直接订阅 `sensor_msgs/msg/PointCloud2`**。

检查 `livox_ros_driver2/launch_ROS2/msg_MID360_launch.py`：
- 必须保持 `xfer_format = 1`（默认值即为 `1`）。
- 启动雷达驱动请用 `msg_MID360_launch.py`（不要用 `rviz_MID360_launch.py`，后者默认 `xfer_format = 0` 发的是 `PointCloud2`）。

### 3.3 改雷达/IMU 话题名与外参
打开 `config/mapping.yaml`（或 `mapping_indoor.yaml` / `mapping_outdoor.yaml` / `localize.yaml`）：

1. **改话题名**：
   ```yaml
   imu_topic: /livox/imu
   livox_topic: /livox/lidar
   ```
   也可以在启动建图时直接通过命令行参数覆盖：
   ```bash
   ros2 launch fastlio_ros2 mapping_indoor.launch.py livox_topic:=/livox/lidar imu_topic:=/livox/imu
   ```

2. **改雷达到 IMU 的外参**（$p_{imu} = R \cdot p_{lidar} + t$）：
   ```yaml
   lio_builder:
     imu_ext_rot: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
     imu_ext_pos: [-0.011, -0.02329, 0.04412]
   ```
   - 默认值是 **Mid-360 内置 IMU** 的出厂外参，使用内置 IMU 时无需改动。
   - 若使用外置 IMU：
     - `imu_ext_rot` 支持填 **9 元素旋转矩阵**（按行展开）或 **3 元素欧拉角 `[roll, pitch, yaw]`**（单位：rad）；
     - `imu_ext_pos` 填 **3 元素平移向量 `[x, y, z]`**（单位：m）。
   - **IMU 加速度单位自适应**：无论 IMU 输出加速度是以 `g`（Livox 默认）还是 `m/s²` 为单位，前端初始化时都会自动根据静止均值模长缩放到 `9.81 m/s²`，无需手动乘除重力常数。

### 3.4 调近处盲区、抽稀比例或换其他 Livox 雷达
如果车体结构遮挡了雷达近处视野，或者换用了非 4 线的 Livox 雷达（如 Avia 6 线），修改以下两处后重新 `colcon build`：
- `include/commons.h`（第 92~93 行）：
  ```cpp
  double blind = 0.5;   // 近处盲区半径 (m)，小于该距离的点直接滤除；车体有遮挡可改为 0.8~1.5
  int filter_num = 3;   // 点云抽稀比例（每 filter_num 个点保留 1 个）；算力紧张可改 4，追求稠密可改 2 或 1
  ```
- `src/commons.cpp`（第 185 行 `LivoxData::livox2pcl`）：
  ```cpp
  if (pt.line < 4 && (pt.tag & 0x20) == 0) // Mid-360 为 4 线，若换用 6 线 Avia 请将 4 改为 6
  ```

---

## 4. 快速运行指南

### 4.1 在线建图
先启动雷达驱动，再启动建图节点（启动时请让雷达保持静止约 2~3 秒以完成 IMU 初始化）：

```bash
# 终端 1：启动 Livox 雷达驱动
source install/setup.bash
ros2 launch livox_ros_driver2 msg_MID360_launch.py

# 终端 2：启动室内建图（默认带 RViz2）
source install/setup.bash
ros2 launch fastlio_ros2 mapping_indoor.launch.py
```

常用可选启动方式：
```bash
# 室外大场景建图（回环搜索半径 18m）
ros2 launch fastlio_ros2 mapping_outdoor.launch.py

# 不开 RViz2，并指定退出时地图自动保存路径与传感器话题
ros2 launch fastlio_ros2 mapping_indoor.launch.py \
  rviz:=false \
  save_path:=~/my_map.pcd \
  livox_topic:=/livox/lidar \
  imu_topic:=/livox/imu

# 加载自定义 yaml 配置文件
ros2 launch fastlio_ros2 mapping.launch.py config:=/path/to/your_mapping.yaml
```

### 4.2 保存点云地图（两种方式）
1. **退出时自动保存（默认开启）**：
   在建图终端按 `Ctrl+C`，节点会在退出前自动把全局回环修正后的点云地图保存为压缩二进制 PCD 文件（默认路径 `/tmp/final_map.pcd`，可在 yaml 的 `autosave.save_path` 或 launch 参数 `save_path:=` 中修改）。
2. **运行过程中手动调用服务保存**：
   建图不用停，直接新开终端调用 `/save_map` 服务（`resolution` 设为 `0.0` 表示不额外降采样，设为 `0.1` 表示按 0.1m 体素滤波后保存）：
   ```bash
   ros2 service call /save_map fastlio_ros2/srv/SaveMap "{save_path: '/tmp/manual_map.pcd', resolution: 0.1}"
   ```

### 4.3 基于先验地图重定位与持续定位
拿到建好的 `.pcd` 地图后，即可在已知地图中定位：

```bash
# 终端 1：启动雷达驱动
ros2 launch livox_ros_driver2 msg_MID360_launch.py

# 终端 2：启动定位节点
ros2 launch fastlio_ros2 localize.launch.py

# 终端 3：调用重定位服务，传入 PCD 地图路径和大致初始位姿 (x, y, z, roll, pitch, yaw)
ros2 service call /slam_reloc fastlio_ros2/srv/SlamReLoc \
  "{pcd_path: '/tmp/final_map.pcd', x: 0.0, y: 0.0, z: 0.0, roll: 0.0, pitch: 0.0, yaw: 0.0}"
```

定位相关辅助服务：
```bash
# 查询重定位是否成功（返回 status: true/false）
ros2 service call /slam_reloc_check fastlio_ros2/srv/SlamRelocCheck "{code: true}"

# 暂停定位并重置内部里程计
ros2 service call /slam_hold fastlio_ros2/srv/SlamHold "{code: 1}"

# 恢复定位
ros2 service call /slam_start fastlio_ros2/srv/SlamStart "{code: 1}"

# 将普通 PCD 地图降采样并预计算法向量另存为新 PCD
ros2 service call /map_convert fastlio_ros2/srv/MapConvert \
  "{map_path: '/tmp/final_map.pcd', save_path: '/tmp/map_norm.pcd', resolution: 0.2}"
```

### 4.4 记录轨迹
将 `/slam_odom` 轨迹按 `ROS_Time,X,Y,Z` 格式以 10Hz 写入文本文件：

```bash
ros2 launch fastlio_ros2 log_pose.launch.py output_path:=~/pose_log.txt
```

---

## 5. 参数怎么调（参数速查表）

### 5.1 建图参数（`config/mapping*.yaml`）

| 参数名 | 默认值 | 说明与调参建议 |
| :--- | :--- | :--- |
| `map_frame` / `local_frame` / `body_frame` | `map` / `local` / `body` | 全局地图系 / 局部里程计系 / 机体(IMU)系名称 |
| `imu_topic` / `livox_topic` | `/livox/imu` / `/livox/lidar` | 订阅的 IMU 和 Livox 自定义点云话题 |
| `local_rate` / `loop_rate` | `20.0` / `1.0` | 前端循环频率 (Hz) / 后端回环检测频率 (Hz) |
| **`lio_builder.det_range`** | `100.0` | 雷达有效探测距离 (m)。Mid-360 室内可设 `40.0~70.0`，室外 `100.0` |
| **`lio_builder.cube_len`** | `500.0` | ikd-Tree 局部地图立方体边长 (m) |
| **`lio_builder.resolution`** | `0.2` | 点云降采样体素大小 (m)。走廊/小房间细节少可调小至 `0.1`~`0.15`；大场景或算力不足调大至 `0.3` |
| **`lio_builder.move_thresh`** | `1.5` | 局部地图滑动触发系数，一般不用改 |
| **`lio_builder.align_gravity`** | `true` | 静止初始化时自动将重力方向对齐到 Z 轴（使建出的地图水平） |
| **`lio_builder.imu_ext_rot`** | `[1,0,0, 0,1,0, 0,0,1]` | 雷达到 IMU 旋转外参（支持 9 元素旋转矩阵或 3 元素 `[r,p,y]`） |
| **`lio_builder.imu_ext_pos`** | `[-0.011, -0.02329, 0.04412]` | 雷达到 IMU 平移外参 `[x, y, z]` (m) |
| **`loop_closure.activate`** | `true` | 是否开启 GTSAM 回环检测。纯里程计建图可设为 `false` |
| **`loop_closure.dist_thresh`** | `1.0` | 新增关键帧的距离阈值 (m) |
| **`loop_closure.rad_thresh`** | `0.2` | 新增关键帧的旋转角阈值 (rad) |
| **`loop_closure.time_thresh`** | `30.0` | 触发回环的最小时间间隔 (s)，防止原地徘徊误触发回环 |
| **`loop_closure.loop_pose_search_radius`** | `4.0` (室内) / `18.0` (室外) | 历史关键帧搜索半径 (m)。累计漂移较大时需调大该值才能搜到历史帧 |
| **`loop_closure.loop_pose_index_thresh`** | `20` | 触发回环所需的最小关键帧数量差 |
| **`loop_closure.submap_resolution`** | `0.25` | 回环 ICP 配准子图的体素大小 (m) |
| **`loop_closure.submap_search_num`** | `25` | 构建历史局部子图时前后拼接的关键帧数量 |
| **`loop_closure.loop_icp_thresh`** | `0.1` | 回环 ICP Fitness Score 阈值。**越小越严格**（防误匹配）；若明明回到原点却不触发回环，可放宽到 `0.15`~`0.25` |
| **`autosave.activate`** | `true` | 节点收到 `Ctrl+C` 退出时是否自动保存全局点云地图 |
| **`autosave.save_path`** | `"/tmp/final_map.pcd"` | 自动保存路径（支持 `~/` 开头） |
| **`autosave.resolution`** | `0.0` | 保存地图时的降采样体素大小 (m)，`0.0` 表示不额外降采样 |

### 5.2 定位参数（`config/localize.yaml`）

| 参数名 | 默认值 | 说明与调参建议 |
| :--- | :--- | :--- |
| `publish_map_cloud` | `true` | 是否向 `/map_cloud` 发布加载的先验地图供 RViz2 显示 |
| **`localizer.rough_resolution`** | `0.5` | 粗配准体素大小 (m) |
| **`localizer.refine_resolution`** | `0.2` | 精配准体素大小 (m) |
| **`localizer.rough_iter`** / **`refine_iter`** | `10` / `5` | 粗配准 / 精配准最大迭代次数 |
| **`localizer.thresh`** | `0.15` | 配准成功的 Fitness Score 阈值。重定位总失败可适当放宽到 `0.2`~`0.3` |
| **`localizer.xy_offset`** | `1.0` | 初始重定位在给定 `(x, y)` 周围做 3×3 网格搜索的步长 (m)，搜索 `[x±xy_offset, y±xy_offset]` |
| **`localizer.yaw_offset`** | `0` | 初始重定位在给定 `yaw` 周围搜索的步数 $N$（整数），搜索 `[-N, +N] * yaw_resolution`。若初始朝向拿不准，可设为 `2` 或 `3` |
| **`localizer.yaw_resolution`** | `0.5` | 初始重定位 Yaw 搜索步长 (rad，约 28.6°)。配合 `yaw_offset` 使用 |

---

## 6. ROS 2 话题、服务与 TF 树

### 6.1 TF 坐标变换树
`map` $\longrightarrow$ `local` $\longrightarrow$ `body`
- **`local -> body`**：由 FAST-LIO2 前端实时高频发布（平滑无跳变）。
- **`map -> local`**：
  - 建图模式下由 GTSAM 回环优化更新，修正累积漂移；
  - 定位模式下由 ICP 全局配准线程（默认 1Hz）更新，将局部里程计对齐到先验地图。
- 需要机器人在全局地图 `map` 下的实时位姿时，直接通过 TF2 查询 `map` 到 `body` 的变换即可。

### 6.2 话题列表

| 话题名 | 消息类型 | 说明 |
| :--- | :--- | :--- |
| `/livox/lidar`（订阅） | `livox_ros_driver2/msg/CustomMsg` | 输入雷达点云（由 `livox_topic` 配置） |
| `/livox/imu`（订阅） | `sensor_msgs/msg/Imu` | 输入 IMU 数据（由 `imu_topic` 配置） |
| `/slam_odom`（发布） | `nav_msgs/msg/Odometry` | `local` 系下的高频里程计 (`local -> body`) |
| `/body_cloud`（发布） | `sensor_msgs/msg/PointCloud2` | 去畸变后的当前帧机体坐标系点云 |
| `/local_cloud`（发布） | `sensor_msgs/msg/PointCloud2` | 去畸变并降采样后的局部世界系点云 |
| `/global_map`（发布，仅建图） | `sensor_msgs/msg/PointCloud2` | 1Hz 拼接发布的全局点云地图（Transient Local QoS） |
| `/local_path` / `/global_path`（发布，仅建图） | `nav_msgs/msg/Path` | 回环优化前 / 优化后的关键帧轨迹 |
| `/loop_mark`（发布，仅建图） | `visualization_msgs/msg/MarkerArray` | 回环检测成功帧连线可视化 |
| `/map_cloud`（发布，仅定位） | `sensor_msgs/msg/PointCloud2` | 定位节点加载的先验点云地图 |

---

## 7. 开源协议与作者

- **开源协议**：本项目采用 [Apache-2.0 License](LICENSE) 开源。
- **作者 / 维护者**：**edmounds**
- **联系邮箱**：[edmounds@163.com](mailto:edmounds@163.com)

