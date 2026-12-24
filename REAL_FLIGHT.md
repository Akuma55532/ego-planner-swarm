# 实机启动与参数说明

适用环境为 ROS 2 Humble。启动入口只负责规划、轨迹、航点、可选通信、检测和可视化。里程计、点云及相机数据均由外部节点提供。原仿真启动方式见 [README.md](README.md)。

## 启动

在本工程根目录构建。只将合并后的工作区加入当前终端环境，避免同名 ROS 包覆盖。

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

按实际硬件选择以下一条命令。示例暂时关闭通信桥，便于单机检查。正式组网时先修改 [swarm.yaml](src/planner/plan_manage/config/swarm.yaml)，再去掉 `use_bridge:=false`。

```bash
ros2 launch ego_planner single_run_in_real.launch.py sensor_mode:=only-lidar use_bridge:=false
ros2 launch ego_planner single_run_in_real.launch.py sensor_mode:=only-d435 use_bridge:=false
ros2 launch ego_planner single_run_in_real.launch.py sensor_mode:=lidar-d435 use_bridge:=false
```

| sensor_mode | 建图输入 | drone_detect 默认状态 | RViz 配置 |
|---|---|---|---|
| only-lidar（默认） | 雷达点云 | 禁用 | super_lio.rviz |
| only-d435 | D435 原始深度图、CameraInfo | 开启 | d435.rviz |
| lidar-d435 | 雷达点云 | 开启，D435 只用于检测 | super_lio.rviz |

- `use_drone_detect:=auto` 随模式选择。两种带相机的模式可用 `use_drone_detect:=false` 关闭检测。纯雷达模式显式要求开启检测会报错。
- `use_rviz:=true` 开启可视化，默认关闭。用 `ros2 launch ego_planner single_run_in_real.launch.py --show-args` 查看可覆盖参数。
- 三种模式使用同一路外部里程计，默认 `/odom_global_001`，规划坐标系为 `world`，控制输出为 `/planning/pos_cmd`。首次联调时断开执行端或保持飞控未解锁。
- 手动目标话题为 `/move_base_simple/goal`。目标 Z 为 0 或低于地图最低有效高度时，使用 `goal_height`（默认 1.0 m）。其余有限高度保留原值，包括地图内的负高度。输入 Z 或替换值为非有限数时拒绝目标，替换值低于最低有效高度时也拒绝目标。D435 建图模式还会等待里程计、同步地图与规划器就绪。
- 雷达建图的下边界为 `ground_height`（默认 -0.01 m），D435 建图的下边界为 `ground_height + map_offset_z`。地图判定在下边界内侧预留 0.0001 m。地图上边界等于下边界加 `map_size_z`。
- 若要保留 Z = -1 m 的目标，可在 `map_offset_z=0` 时使用 `ground_height: -2.0` 和 `map_size_z: 5.0`，地图覆盖 -2 至 3 m。此时 RViz 二维目标仍使用 `goal_height`。将其设为 0.0 可保留世界坐标系 Z=0 的目标，不代表自动降落。

## 参数与数据源

以下五份文件提供启动参数默认值。命令行同名参数优先，例如 `odom_topic:=/odom goal_height:=1.2`。切换传感器模式时重新启动即可。

| 文件 | 作用 |
|---|---|
| [common.yaml](src/planner/plan_manage/config/common.yaml) | 里程计、指令话题、地图尺寸、膨胀、限高和飞行参数。默认最大速度 0.5 m/s，最大加速度 1.5 m/s²，规划视距 6 m |
| [lidar.yaml](src/planner/plan_manage/config/lidar.yaml) | 两种雷达模式共用点云话题与局部更新范围 |
| [d435.yaml](src/planner/plan_manage/config/d435.yaml) | 原始深度话题、相机信息、建图距离范围和局部更新范围 |
| [extrinsics.yaml](src/planner/plan_manage/config/extrinsics.yaml) | 建图与检测共用相机安装外参。机体前左上坐标系，平移单位为米，旋转单位为弧度，默认全零，需按安装位置校准 |
| [swarm.yaml](src/planner/plan_manage/config/swarm.yaml) | 通信桥默认开启，沿用本机 192.168.0.207、下一机 192.168.0.208、组播 224.0.0.255、UDP 8091。请核对本机网卡、地址及 drone_id |

### LiDAR

世界系点云默认来自 `/lio/cloud_world`，机体系点云默认来自 `cloud_body`。机体系点云按当前里程计旋转并平移。两路沿用逐帧刷新局部地图的方式，建议只发布所需的一路，避免互相覆盖。地图偏移作用于点云坐标。起点落入膨胀障碍区时，规划器在附近搜索空闲起点。

### D435

建图使用 `/camera/depth/image_rect_raw`（640×480，16UC1，毫米）和 `/camera/depth/camera_info`。两者的 frame_id 应一致，使用 CameraInfo 的 P 矩阵更新内参。深度与里程计时间差上限为 50 ms。地图偏移作用于地图原点。收到有效数据并更新地图后会输出 `D435 depth map ready`。

### 无人机检测

检测节点直接订阅原始深度、本机里程计及 `/others_odom`。关闭通信桥时需要另有节点提供其他无人机的里程计，才能定位待检测目标。现有检测器支持他机编号 0、1、2，使用 `drone_编号` 形式的 child_frame_id。检测输出 `new_depth_image` 和相对位置误差，不接入规划地图。

检测器独立读取 [camera.yaml](src/planner/drone_detect/config/camera.yaml) 和 [default.yaml](src/planner/drone_detect/config/default.yaml)。实际相机分辨率及内参需要与检测配置一致。建图节点收到的 CameraInfo 不会自动改写检测器标定。
