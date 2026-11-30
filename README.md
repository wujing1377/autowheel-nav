# 差速轮椅自主导航与仿真系统（autowheel-nav）

面向后轮差速电动轮椅的 ROS 2 Jazzy 工程，集成 **Autoware Core 1.10.1 对齐的 6-DoF 定位建图**、**Nav2 原生规划/控制/避障**、**Web 工作台**、**ESP32 底盘固件与串口控制**、**纯运动学点云回放仿真**及 **Gazebo Harmonic 物理仿真**。

相关文档：[实机传感器与协议](SENSORS.md) · [底盘固件与串口协议](firmware/base_controller/README.md) · [轮椅模型](src/autowheel_description/models/wheelchair/README.md) · [第三方授权清单](THIRD_PARTY_LICENSES.md)

---

## 1. 环境要求与仓库结构

- **目标系统**：Ubuntu 24.04 LTS + ROS 2 Jazzy（仿真支持 Gazebo Harmonic；Windows 下可通过 WSL2 Ubuntu 24.04 运行仿真与构建）。
- **核心目录**：
  - `src/autowheel_*`：第一方 ROS 2 功能包（感知、6-DoF EKF 定位、6-DoF NDT 建图/定位、运动学仿真、Gazebo 仿真、轮椅模型、底盘控制与 bringup）。
  - `src/third_party/`：第三方算法核心（`autoware_core`、`ndt_omp`）及独立进程隔离构建的传感器驱动（`lslidar_c16`、`lslidar_n10`、`yesense_h30`、`wheeltec_g60`）。
  - `scripts/`：主机初始化、隔离驱动构建、systemd 服务安装、Web 工作台后端（`workflow.py` / `workflow_dashboard.py` / `web_server.py`）与端到端回归脚本。
  - `web/`：无外部 CDN 依赖的原生 Web 控制台（启动台 `setup.html`、IMU 标定 `imu-calibration.html`、油门标定 `index.html`、建图/导航与 WebGL 3D 视图 `navigation.html`）。
  - `firmware/base_controller/`：ESP32-IDF 轮椅底盘 PWM/方向/急停控制固件。
  - `calibration/`、`maps/`：默认油门前馈曲线与示例静态地图。

---

## 2. 构建与运行

### 2.1 仿真开发环境（Ubuntu 24.04 / WSL2）

```bash
# 1. 首次安装系统依赖并编译主工作空间
# （注：setup-native.sh 默认使用清华 TUNA ROS 2 镜像源，海外网络可按需替换其中的 apt 源地址）
cd /path/to/autowheel-nav
./setup-native.sh

# 2. 启动 Web 工作流控制台（推荐：支持切换场景、标定、建图、导航与动态调参）
bash scripts/run_workflow_dashboard.sh
# 浏览器打开 http://localhost:8080/
```

其他常用仿真与测试入口：

| 命令 | 用途 |
| --- | --- |
| `source /opt/ros/jazzy/setup.bash && colcon build --base-paths src --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release` | 重新编译第一方 ROS 2 工作空间（增量修改可用 `--packages-select <pkg> --symlink-install`） |
| `bash scripts/run_kinematic_sim.sh /path/to/map_dir` | 启动纯运动学实采点云仿真（无需 Gazebo，直接加载 `map.pcd` + `map.pgm/yaml`） |
| `bash scripts/run_full_e2e_watch.sh` | 运行全流程端到端自动化仿真回归测试 |
| `ros2 launch autowheel_bringup bringup.launch.py ...` | 底层 ROS 2 仿真/导航 launch 入口（参数见 [bringup.launch.py](src/autowheel_bringup/launch/bringup.launch.py)） |

---

### 2.2 实车车载主机部署（Ubuntu 24.04 / ROS 2 Jazzy）

实车运行在车载工控机上，默认使用 `ROS_DOMAIN_ID=44`、`rmw_cyclonedds_cpp` 本机回环通信，并通过两个 systemd 常驻服务提供底盘控制与 Web 工作台（HTTP `8080` / rosbridge `9090`）：
- `autowheel-base.service`：运行底盘节点 `real_base` 与手柄接管节点 `xbox_gamepad`。
- `autowheel-workbench.service`：运行工作台与传感器管理后端（桌面快捷方式默认打开 `http://127.0.0.1:8080/setup.html`）。

#### 首次装机步骤

1. **准备硬件配置档 JSON**：复制并修改参考模板 [src/autowheel_bringup/config/cv15s_hardware.json](src/autowheel_bringup/config/cv15s_hardware.json)（或新建自定义路径 `<hardware_profile.json>`），将其中 `serial_port`（ESP32 底盘串口）、`track_m`（实测轮距）和 `sensor_ports`（`imu`、`n10`、`n10_right`、`gnss`）替换为实际设备稳定的 `/dev/serial/by-id/...` 路径。
2. **配置主机串口权限、C16 网口与依赖安装**：
   ```bash
   cd /path/to/autowheel-nav
   # 将 <eth_iface> 替换为连接 C16 激光雷达的专用有线网卡名（如 enp0s31f6 / eth0）
   sudo bash scripts/prepare_ubuntu_host.sh <eth_iface>
   ```
   > 该脚本将当前用户加入 `dialout` 组、配置专用网口静态地址 `192.168.1.102/32` 与单主机路由 `192.168.1.200/32`（避免干扰 WLAN `192.168.1.0/24`），并安装全部 ROS 2 与系统依赖。执行后建议重新登录以使 `dialout` 串口权限生效。
3. **编译主工作空间与独立传感器驱动**：
   ```bash
   source /opt/ros/jazzy/setup.bash
   colcon build --base-paths src --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release
   bash scripts/build_official_lidars.sh
   bash scripts/build_official_sensors.sh
   ```
4. **安装并启动实车常驻服务**（`<hardware_profile.json>` 留空时默认使用仓库内置示例配置）：
   ```bash
   bash scripts/install_base_service.sh <hardware_profile.json>
   bash scripts/install_workbench.sh <hardware_profile.json>
   ```
   若不使用 systemd 常驻服务，也可在前台手动启动实车工作台：
   ```bash
   AUTOWHEEL_HARDWARE_PROFILE=/path/to/hardware_profile.json bash scripts/run_workflow_dashboard.sh --hardware
   ```

#### 日常更新代码后

```bash
git pull --ff-only
source /opt/ros/jazzy/setup.bash
colcon build --packages-select <修改的包> --symlink-install
sudo systemctl restart autowheel-base.service autowheel-workbench.service
```

#### 工作台标准操作流程

1. **启动台（`setup.html`）**：按硬件配置档预选串口，连接 C16（网口 `192.168.1.200`）、H30（IMU）、左右 N10（可选）与 G60（可选），确认顶部 ESP32、手柄及传感器状态正常。
2. **IMU 标定（`imu-calibration.html`）**：采集静止陀螺零偏与整圈平面磁场，确认后自动暂停 H30 驱动、写入 H30 Flash 并回读验证。
3. **油门标定（`index.html`）**：建立临时局部图后执行直线与旋转占空比采样（支持手柄随时接管急停），标定结果写入 `calibration/active_real_drive.json`（默认出厂/基线曲线为 `calibration/real_drive.json`）。
4. **建图与导航（`navigation.html`）**：
   - **建图**：在线 6-DoF NDT 建图同步投影生成静态栅格，保存为 `map.pcd` + `map.pgm/yaml`。
   - **导航**：加载已保存地图后直接沿用建图期生成的 `map.pgm/yaml`（不做离线重投影），支持粗初始位姿 + Autoware TPE 6-DoF 定位初始化、单目标/多路径点导航、运行期动态调节巡航速度/前向停障/膨胀半径与一键急停锁存。

---

## 3. 仿真方式与场景

1. **Autoware 风格纯运动学实采点云仿真（推荐，无 Gazebo、数秒启动）**：
   - 功能包 `autowheel_kinematic_sim`（`kinematic_sim_node`）直接加载任意真机或仿真建图产物（`map.pcd` + `map.pgm/yaml`），以 50 Hz 做差速运动学积分与**边开边局部 MAD 去离群 3D 起伏地形贴地拟合**，并以 10 Hz 投影虚拟 C16 球面点云与双 N10 扫描，零改动直通 `pointcloud_filter → Nav2 → collision_monitor → Web 3D 视图`（跳过 NDT）：
     ```bash
     bash scripts/run_kinematic_sim.sh /path/to/map_dir
     ```
2. **Gazebo Harmonic 物理仿真世界**（用于全栈建图/定位回归）：
   - **`campus.sdf`**（默认）：48 m × 40 m 平坦校园，含中央环路、建筑群与外环直道。
   - **`terrace_courtyard.sdf`**：3D 起伏庭院（连续 `C1` 坡面 `z ∈ [-0.51, +0.64] m`、最大坡度 `3.26°`），由 [generate_terrace_courtyard.py](src/autowheel_gazebo/scripts/generate_terrace_courtyard.py) 生成。

---

## 4. 核心算法架构与模块入口

| 模块 | 主要代码与配置 |
| --- | --- |
| 实车传感器与自车裁剪 | [real_sensors_node.py](scripts/real_sensors_node.py) · [lidar_self_filter.py](scripts/lidar_self_filter.py) · [real_sensors.yaml](src/autowheel_bringup/config/real_sensors.yaml) |
| IMU 与油门标定 | [h30_calibration.py](scripts/h30_calibration.py) · [drive_calibrator.py](src/autowheel_control/autowheel_control/drive_calibrator.py) · [imu-calibration.html](web/imu-calibration.html) |
| 感知分流 | [pointcloud_filter.cpp](src/autowheel_perception/src/pointcloud_filter.cpp) · [autoware_ground_filter.hpp](src/autowheel_perception/include/autowheel_perception/autoware_ground_filter.hpp) · [perception.yaml](src/autowheel_bringup/config/perception.yaml) |
| 6-DoF 定位与建图 | [core_ekf_node.cpp](src/autowheel_localization/src/core_ekf_node.cpp) · [ndt_node.cpp](src/autowheel_ndt/src/ndt_node.cpp) · [core_ekf.yaml](src/autowheel_bringup/config/core_ekf.yaml) · [core_ndt.yaml](src/autowheel_bringup/config/core_ndt.yaml) |
| Nav2 规划、控制与避障 | [nav2_params.yaml](src/autowheel_bringup/config/nav2_params.yaml) · [navigate_no_backup.xml](src/autowheel_bringup/config/navigate_no_backup.xml) · [navigation.launch.py](src/autowheel_bringup/launch/navigation.launch.py) |
| 工作流编排与 Web 控制台 | [workflow.py](scripts/workflow.py) · [workflow_dashboard.py](scripts/workflow_dashboard.py) · [web_server.py](scripts/web_server.py) · [navigation.js](web/navigation.js) |

### 4.1 感知与自车裁剪（`autowheel_perception`）

- **统一自车裁剪框**（`base_link` 坐标系，[perception.yaml](src/autowheel_bringup/config/perception.yaml) 与 [real_sensors.yaml](src/autowheel_bringup/config/real_sensors.yaml) 保持一致）：`x ∈ [-0.45, +0.92] m`、`y ∈ [-0.42, 0.42] m`、`z ∈ [-0.18, 1.55] m`。
- **定位/感知分流**（对齐 Autoware Core 1.10.1）：
  - **定位支路**（`/lidar_16/filtered_points`）：保持原始 `base_link` 坐标系，**不做 IMU 调平**，直接供 6-DoF NDT 建图与定位使用。
  - **感知支路**（`/lidar_16/obstacle_points`、`/lidar_16/ground_points`）：在临时副本上做 IMU 重力调平与 **Autoware Core CZM 地面分割**（`autoware_ground_filter.hpp`），供 2D 占据栅格投影、`/scan_nav` 切片与 Nav2 `local_costmap` 使用。

### 4.2 6-DoF 定位与建图（`autowheel_localization` + `autowheel_ndt`）

基于 `src/third_party/autoware_core`（Core multigrid CPU NDT、TPE 粒子搜索、延迟 EKF 数学核）实现全 6-DoF 对齐：

- **融合估计（`core_ekf_node`）**：50 Hz 延迟 EKF 融合 6 状态平面运动模型 `[x, y, yaw, yaw_bias, vx, wz]`，并移植 Autoware `Simple1DFilter` 独立估计 `z / roll / pitch`（含坡度高程预测 `dz = vx · dt · sin(-pitch)` 与 IMU 重力横滚/俯仰软融合）；输出 6-DoF `/ekf/odom` 与 `/ekf/pose_with_covariance`，同时保持 `map -> odom -> base_footprint` 平面 TF 以兼容 Nav2 2D Costmap。
- **6-DoF NDT（`ndt_node`）**：
  - **定位模式**：分辨率 `2.0 m`、`DIRECT7`、`max_source_points: 1500`、`NVTL > 2.3` 门限。支持近距 6-DoF 快速直连收敛与宽范围 6-DoF Autoware TPE 初始化（200 粒子 + 地面高程估计 `estimate_map_ground_z`），连续 3 帧验证通过才切入 `healthy`。
  - **建图模式**：起始关键帧按 IMU 重力对齐，全 6-DoF 跟踪与关键帧插入（平移 `1.0 m` 或旋转 `0.35 rad`），同步以 CZM 障碍/地面点云与可逆 Log-Odds 实时投影生成 `/map`（`0.15–1.40 m` / `8 m` 障碍 / `12 m` 空闲 + 单像素去噪）；存盘时在自由路面叠合基于 3D 点云的 **静态 2.5D 保边中值 + Sobel 梯度/台阶软代价**（零固定高度阈值），以 Nav2 原生 `mode: raw` 输出 `map.pcd` + `map.pgm/yaml`。
  - **GNSS 策略**：单点非 RTK GNSS 仅用于地理参考与导航粗初始化种子，不接入 EKF 连续跟踪（`ekf_gnss:=false`）。

### 4.3 Nav2 规划、控制与避障（全原生机制）

配置位于 [nav2_params.yaml](src/autowheel_bringup/config/nav2_params.yaml) 与 [navigate_no_backup.xml](src/autowheel_bringup/config/navigate_no_backup.xml)，由 `nav2_initializer` 等待 `ndt_health == 'healthy'` 后激活：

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
| [perception.yaml](src/autowheel_bringup/config/perception.yaml) | C16 自车裁剪、体素滤波、IMU 调平与 Autoware CZM 地面分割参数 |
| [core_ekf.yaml](src/autowheel_bringup/config/core_ekf.yaml) | 6-DoF EKF 与 `Simple1DFilter` 噪声/门限参数 |
| [core_ndt.yaml](src/autowheel_bringup/config/core_ndt.yaml) | NDT 分辨率、TPE 初始化、健康门限与 2D 栅格投影参数 |
| [nav2_params.yaml](src/autowheel_bringup/config/nav2_params.yaml) | Nav2 规划、控制、`local/global_costmap` 与 `collision_monitor` 配置 |
| [real_sensors.yaml](src/autowheel_bringup/config/real_sensors.yaml) | 实车传感器外参、统一自车裁剪框与最小量程 |
| [cv15s_hardware.json](src/autowheel_bringup/config/cv15s_hardware.json) | 参考硬件配置模板（底盘与传感器 `/dev/serial/by-id/` 串口映射、轮距 `track_m`） |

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

## 6. 已验证仿真基线与当前边界

- **6-DoF 斜坡闭环建图（`terrace_courtyard`）**：从 `1.96°` 斜坡原点出发完成 55 m / 14 航点起伏环路（高程 `0.00 m → +0.55 m → -0.02 m`），Z 轴闭环误差 `0.021 m`，输出 704×648 洁净 PGM 栅格（无上坡地面误涂黑）。
- **6-DoF 斜坡定位与 TPE 重定位**：直连快路径 `1.25 s` 进入 `healthy`；`+3.8 m / +80°` 大偏差 6-DoF TPE `41.05 s` 收敛（`z` 误差 `0.001 m`，横滚/俯仰差 `< 0.1°`）。
- **Nav2 纯静态全局层 + 原地旋转掉头 + 自车裁剪外停障**：在 `terrace_courtyard` 4 组目标实测中，180° 掉头主动触发 `RotationShimController` 原地旋转，航向误差 `2.1°–8.2°`，动态改参可经工作台正常下发至 MPPI 与 `collision_monitor`。
- **硬件适配与后续待完善项**：
  - 部署到新实车时需复测各传感器相对后轴地面的安装外参（更新 [real_sensors.yaml](src/autowheel_bringup/config/real_sensors.yaml)），并完成 H30 陀螺零偏/磁场标定与油门标定。
  - 暂缓功能（后续按需扩展）：离线语义地图编辑器与 Nav2 `KeepoutFilter`、具备可信逐点时间戳后的逐点运动去畸变。

---

## 7. 许可证与第三方声明

- 本项目原创代码与三维/场景资产采用 **Apache License 2.0**（见 [LICENSE](LICENSE) 与 [NOTICE](NOTICE)）。
- 全部第三方依赖与厂商驱动（含 Autoware Core、ndt_omp、roslibjs，以及独立进程隔离运行的 LeiShen C16 / N10 (GPL-3.0) / Yesense H30 / WHEELTEC G60）的授权详情、修改记录与合规边界见 [THIRD_PARTY_LICENSES.md](THIRD_PARTY_LICENSES.md)。
