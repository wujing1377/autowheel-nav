# 差速轮椅实车工作台与仿真系统（nav-car-sim）

后轮差速电动轮椅的 ROS 2 Jazzy 工程，集成 **Autoware Core 1.10.1 对齐的 6-DoF 定位建图**、**Nav2 原生规划/控制/避障**、**Web 工作台**、**ESP32 底盘控制**及 **Gazebo Harmonic 仿真**。

相关文档：[项目交接](HANDOVER.md) · [实机传感器与协议](SENSORS.md) · [轮椅模型](src/nav_car_description/models/wheelchair/README.md) · [底盘固件](firmware/base_controller/README.md) · [第三方授权清单](THIRD_PARTY_LICENSES.md)

---

## 1. 三端工作区与部署

| 角色 | 路径 / 主机 | 说明 |
| --- | --- | --- |
| Windows 开发镜像 | `C:\Users\13775\source\repos\nav-car-sim` | 源码编辑与 Git 推送入口 |
| WSL Ubuntu 24.04 | `/home/setsuna/nav-car-sim` | ROS 2 Jazzy + Gazebo Harmonic 仿真与构建验证 |
| 实车工控机 CV15S | `wheelchair@192.168.1.7:~/nav-car-sim` | Ubuntu 24.04 / ROS 2 Jazzy，开机运行 `nav-car-base.service` 与 `nav-car-workbench.service` |

三端通过 Git `main` 分支保持同一提交。所有 ROS 构建与仿真均在 WSL 或工控机 Linux 环境中执行。

---

## 2. 构建与运行

### 实车工控机（Ubuntu 24.04 / ROS 2 Jazzy）

开机自动运行底盘服务（`nav-car-base.service`）与工作台服务（`nav-car-workbench.service`，HTTP `8080` / rosbridge `9090`，ROS 域 `44`）。桌面「轮椅控制台」打开 `http://127.0.0.1:8080/setup.html`。

```bash
# 首次装机
cd ~/nav-car-sim
sudo bash scripts/prepare_ubuntu_host.sh enp0s31f6
bash ./vehicle --native build --base-paths src --executor sequential
bash scripts/build_official_lidars.sh
bash scripts/build_official_sensors.sh
bash scripts/install_workbench.sh src/nav_car_bringup/config/cv15s_hardware.json

# 日常更新代码后
git pull --ff-only origin main
source /opt/ros/jazzy/setup.bash
colcon build --packages-select <修改的包> --symlink-install
sudo systemctl restart nav-car-workbench.service
```

工作台核心流程：
1. **启动台（`setup.html`）**：按 `cv15s_hardware.json` 预选串口连接 C16（专用网口 `192.168.1.102/32 → 192.168.1.200`）、H30、左右 N10（可选）与 G60（可选）。
2. **IMU 标定（`imu-calibration.html`）**：采集静止陀螺零偏与整圈平面磁场，确认后写入 H30 Flash 并回读验证。
3. **油门标定**：建立临时局部图后执行直线与旋转占空比采样（手柄接管即停，START 放行），写入 `calibration/real_drive.json`。
4. **建图与导航（`navigation.html`）**：在线 6-DoF 建图保存 `map.pcd` + `map.pgm/yaml`；导航模式下支持粗初始位姿 + Autoware TPE 定位初始化、单目标/多路径点导航、运行期动态调节巡航速度/前向停障/膨胀半径。

### WSL 仿真开发

```bash
# 首次初始化与编译
cd ~/nav-car-sim
./setup-native.sh
./vehicle build --executor sequential

# 启动工作流网页控制台（推荐，支持切换场景、标定、建图、导航）
bash scripts/run_workflow_dashboard.sh
# Windows 浏览器打开 http://localhost:8080/
```

简化 CLI 入口（`./vehicle help` 查看全部参数）：

| 命令 | 用途 |
| --- | --- |
| `./vehicle build` | 编译 ROS 2 工作空间 |
| `./vehicle map [--map BASE]` | 仿真建图（自动打开 Web 控制台） |
| `./vehicle save` | 立即保存当前地图（`.pcd` / `.pgm` / `.yaml`） |
| `./vehicle localize [--map BASE]` | 加载地图，仅运行 6-DoF 定位 |
| `./vehicle nav [--map BASE]` | 加载地图并启动 Nav2 导航 |
| `./vehicle calibrate [--auto]` | 油门前馈标定 |
| `NAV_CAR_RVIZ_DEBUG=1 ./vehicle nav` | 附带 RViz 调试图层（初始/候选位姿、配准点云、轨迹） |

---

## 3. 仿真方式与场景

1. **Autoware 风格纯运动学实采点云仿真（推荐，无 Gazebo、6 秒启动）**：
   - 功能包 `nav_car_kinematic_sim`（`kinematic_sim_node`）直接加载任意真机建图产物（`map.pcd` + `map.pgm/yaml`），以 50 Hz 做差速运动学积分与**边开边局部 MAD 去离群 3D 起伏地形贴地拟合**，并以 10 Hz 投影虚拟 C16 球面点云与双 N10 扫描，零改动直通 `pointcloud_filter → Nav2 → collision_monitor → Web 3D 视图`（跳过 NDT）：
     ```bash
     bash scripts/run_kinematic_sim.sh /path/to/map_dir
     ```
2. **Gazebo Harmonic 物理仿真世界**（用于全栈建图/定位回归）：
   - **`campus.sdf`**（默认）：48 m × 40 m 平坦校园，含中央喷泉环路、建筑群与外环直道。
   - **`terrace_courtyard.sdf`**：3D 起伏庭院（连续 `C1` 坡面 `z ∈ [-0.51, +0.64] m`、最大坡度 `3.26°`），由 `src/nav_car_gazebo/scripts/generate_terrace_courtyard.py` 生成。

---

## 4. 核心算法架构

### 4.1 感知与自车裁剪（`nav_car_perception`）

- **统一自车裁剪框**（`base_link` 坐标系，C16 `perception.yaml` 与 N10 `real_sensors.yaml` 一致）：`x ∈ [-0.45, +0.92] m`、`y ∈ [-0.42, +0.42] m`、`z ∈ [-0.18, +1.55] m`。
- **定位/感知分流**（对齐 Autoware Core 1.10.1）：
  - **定位支路**（`/lidar_16/filtered_points`）：保持原始 `base_link` 坐标系，**不做 IMU 调平**，直接供 6-DoF NDT 建图与定位使用。
  - **感知支路**（`/lidar_16/obstacle_points`、`/lidar_16/ground_points`）：在临时副本上做 IMU 重力调平与 **Autoware Core CZM 地面分割**（`autoware_ground_filter.hpp`），供 2D 占据栅格投影、`/scan_nav` 切片与 Nav2 `local_costmap` 使用。

### 4.2 6-DoF 定位与建图（`nav_car_localization` + `nav_car_ndt`）

基于 `src/third_party/autoware_core`（Core multigrid CPU NDT、TPE 粒子搜索、延迟 EKF 数学核）实现全 6-DoF 对齐：

- **融合估计（`core_ekf_node`）**：50 Hz 延迟 EKF 融合 6 状态平面运动模型 `[x, y, yaw, yaw_bias, vx, wz]`，并移植 Autoware `Simple1DFilter` 独立估计 `z / roll / pitch`（含坡度高程预测 `dz = vx · dt · sin(-pitch)` 与 IMU 重力横滚/俯仰软融合）；输出 6-DoF `/ekf/odom` 与 `/ekf/pose_with_covariance`，同时保持 `map -> odom -> base_footprint` 平面 TF 以兼容 Nav2 2D Costmap。
- **6-DoF NDT（`ndt_node`）**：
  - **定位模式**：分辨率 `2.0 m`、`DIRECT7`、`max_source_points: 1500`、`NVTL > 2.3` 门限。支持近距 6-DoF 快速直连收敛与宽范围 6-DoF Autoware TPE 初始化（200 粒子 + 地面高程估计 `estimate_map_ground_z`），连续 3 帧验证通过才切入 `healthy`。
  - **建图模式**：起始关键帧按 IMU 重力对齐，全 6-DoF 跟踪与关键帧插入（平移 `1.0 m` 或旋转 `0.35 rad`），同步以 CZM 障碍/地面点云实时投影生成 `/map`；存盘时在自由路面叠合基于 3D 点云的 **静态 2.5D 保边中值 + Sobel 梯度/台阶软代价**（零固定高度阈值），以 Nav2 原生 `mode: raw` 输出 `map.pcd` + `map.pgm/yaml`。
  - **GNSS 策略**：单点非 RTK GNSS 仅用于地理参考与导航粗初始化种子，不接入 EKF 连续跟踪（`ekf_gnss:=false`）。

### 4.3 Nav2 规划、控制与避障（全原生机制）

配置位于 [src/nav_car_bringup/config/nav2_params.yaml](src/nav_car_bringup/config/nav2_params.yaml) 与 [navigate_no_backup.xml](src/nav_car_bringup/config/navigate_no_backup.xml)，由 `nav2_initializer` 等待 `ndt_health == 'healthy'` 后激活：

- **全局规划（纯静态 + 2.5D 软代价）**：`global_costmap` 仅启用 `["static_layer", "inflation_layer"]`（`trinary_costmap: false`、`inflation_radius: 0.85 m`、`cost_scaling_factor: 6.0`），配合 `SmacPlanner2D`（`cost_travel_multiplier: 2.5`）在有平路时自动绕开 2.5D 陡沿/小坎，必经时仍可通行。
- **局部控制与严禁倒车**：Nav2 原生 `RotationShimController`（`angular_dist_threshold: 0.75 rad`、`0.65 rad/s`）包裹 `MPPIController`（`vx_min: 0.0`），配合无倒车恢复行为树（`ClearLocalCostmap → Spin → DriveOnHeading → ComputePathToPose`）与底盘非零安全低速下限（`0.10 m/s` / `0.35 rad/s`，经实际回传 `/duty/*` 自动与 EKF 开环轮速同步）。
- **差速到达判定**：`StoppedGoalChecker` 设为 `xy_goal_tolerance: 0.40 m`、`yaw_goal_tolerance: 0.30 rad`（~17°）。
- **分层动态避障**：
  - `local_costmap`（8 m × 8 m）：`voxel_layer`（C16 去地面点云，障碍 `0.3–4.5 m`、限高 `1.45 m`、射线清除 `10 m`）+ `obstacle_layer`（左右 N10 `/scan_left/self_filtered`、`/scan_right/self_filtered`，障碍 `0.15–3.5 m`）+ `inflation_layer`。
  - `collision_monitor`（位于自车裁剪框之外的三段防护，`/scan_nav` 限距 `5.0 m` / 离地 `≤ 1.43 m`）：
    - `PolygonStop`（`velocity_polygon` 分向硬停）：前进保持前角切角 `x ≤ +1.06 m` 充裕停障距；原地左/右转采用镜像凸 6 边形扫掠包络（双 N10 侧向护航），防前障锁死旋转脱困；
    - `PolygonSlowdown`（`action_type: "limit"` 仅封顶上限）：`linear_limit: 0.25 m/s`、`angular_limit: 0.50 rad/s`，上限以下速度曲线 1:1 透传；
    - `FootprintApproach`（动态时间外推）：`time_before_collision: 0.65 s`。

---

## 5. 关键配置与主要话题

| 配置文件 | 作用 |
| --- | --- |
| `src/nav_car_bringup/config/perception.yaml` | C16 自车裁剪、体素滤波、IMU 调平与 Autoware CZM 地面分割参数 |
| `src/nav_car_bringup/config/core_ekf.yaml` | 6-DoF EKF 与 `Simple1DFilter` 噪声/门限参数 |
| `src/nav_car_bringup/config/core_ndt.yaml` | NDT 分辨率、TPE 初始化、健康门限与 2D 栅格投影参数 |
| `src/nav_car_bringup/config/nav2_params.yaml` | Nav2 规划、控制、`local/global_costmap` 与 `collision_monitor` 配置 |
| `src/nav_car_bringup/config/real_sensors.yaml` | 实车传感器外参、统一自车裁剪框与最小量程 |
| `src/nav_car_bringup/config/cv15s_hardware.json` | 工控机 USB 串口序列号与网口配置 |

| 话题 | 用途 |
| --- | --- |
| `/lidar_16/filtered_points` | 定位支路点云（原始 `base_link`，保留地面） |
| `/lidar_16/obstacle_points`、`/lidar_16/ground_points` | 感知支路 CZM 分割结果 |
| `/scan_left/self_filtered`、`/scan_right/self_filtered`、`/scan_nav` | 自车裁剪后的 2D 避障扫描 |
| `/ekf/odom`、`/ekf/pose_with_covariance` | 6-DoF 融合里程计与位姿 |
| `/ndt/pose_with_covariance`、`/ndt/health` | 6-DoF NDT 配准输出与健康状态 |
| `/map` | 建图期实时投影或导航期 `map_server` 发布的静态栅格图 |
| `/cmd_vel`、`/duty/left`、`/duty/right` | 经 `collision_monitor` 保护后的速度指令与电机占空比 |

---

## 6. 许可证与第三方声明

- 本项目原创代码与三维/场景资产采用 **Apache License 2.0**（见 [LICENSE](LICENSE) 与 [NOTICE](NOTICE)）。
- 全部第三方依赖与厂商驱动（含 Autoware Core、ndt_omp、roslibjs，以及独立进程隔离运行的 LeiShen C16 / N10 (GPL-3.0) / Yesense H30 / WHEELTEC G60）的授权详情、修改记录与合规边界见 [THIRD_PARTY_LICENSES.md](THIRD_PARTY_LICENSES.md)。
