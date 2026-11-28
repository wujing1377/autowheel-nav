# 项目交接：差速轮椅实车与仿真

更新于 2026-11-28。本页汇总当前仓库状态、核心模块入口、已验证基线与后续待办。架构细节见 [README.md](README.md)，硬件接线与协议见 [SENSORS.md](SENSORS.md)。

---

## 1. 三端仓库与服务状态

- **Git 分支**：`main`，Windows（`C:\Users\13775\source\repos\nav-car-sim`）、WSL（`/home/setsuna/nav-car-sim`）与实车工控机 CV15S（`wheelchair@192.168.1.7:~/nav-car-sim`）同步在同一提交。
- **工控机常驻服务**：`nav-car-base.service` 与 `nav-car-workbench.service` 均已启用并在线（`http://127.0.0.1:8080/health` 返回 `{"status":"ok"}`，ROS 域 `44`）。桌面「轮椅控制台」打开 `http://127.0.0.1:8080/setup.html`。

---

## 2. 核心模块现状与入口

| 模块 | 当前状态 | 主要代码 / 配置 |
| --- | --- | --- |
| 实车传感器与启动台 | 支持 C16（网口）、双 N10、H30 与可选 G60，统一自车裁剪 `[-0.45..0.92] × [-0.42..0.42]` | [real_sensors.launch.py](scripts/real_sensors.launch.py) · [lidar_self_filter.py](scripts/lidar_self_filter.py) · [real_sensors.yaml](src/nav_car_bringup/config/real_sensors.yaml) |
| IMU 与油门标定 | 工作台内置 H30 陀螺零偏/2D 磁场写入与回读、手推/遥控建立局部图后自动油门标定 | [h30_calibration.py](scripts/h30_calibration.py) · [drive_calibrator.py](src/nav_car_control/nav_car_control/drive_calibrator.py) · [imu-calibration.html](web/imu-calibration.html) |
| 感知分流 | C16 定位支路保持原始 `base_link`（无 IMU 调平）；感知支路经 IMU 调平 + Autoware Core CZM 地面分割 | [pointcloud_filter.cpp](src/nav_car_perception/src/pointcloud_filter.cpp) · [autoware_ground_filter.hpp](src/nav_car_perception/include/nav_car_perception/autoware_ground_filter.hpp) · [perception.yaml](src/nav_car_bringup/config/perception.yaml) |
| 6-DoF 定位与建图 | `core_ekf_node`（6-state + Autoware `Simple1DFilter` `z/roll/pitch` + 坡度高程预测）+ `ndt_node`（6-DoF 跟踪、IMU 重力建图起点、6-DoF Autoware TPE 初始化、可逆 Log-Odds 静态图 `0.15–1.40 m` / `8 m` 障碍 / `12 m` 空闲 + 单像素去噪） | [core_ekf_node.cpp](src/nav_car_localization/src/core_ekf_node.cpp) · [ndt_node.cpp](src/nav_car_ndt/src/ndt_node.cpp) · [core_ndt.yaml](src/nav_car_bringup/config/core_ndt.yaml) · [core_ekf.yaml](src/nav_car_bringup/config/core_ekf.yaml) |
| Nav2 规划与避障 | 纯静态 `global_costmap`（`static_layer` + `inflation_layer`，`0.85 m`）+ `SmacPlanner2D`；`RotationShimController` 包裹 `MPPIController`；`StoppedGoalChecker`（`0.40 m / 0.30 rad`）；`local_costmap`（C16 `4.5 m / ≤1.45 m` + N10 `3.5 m` 近距补盲）+ 自车裁剪外 `collision_monitor`（`PolygonStop` / `PolygonSlowdown` / `FootprintApproach`，`/scan_nav ≤5 m / ≤1.43 m`） | [nav2_params.yaml](src/nav_car_bringup/config/nav2_params.yaml) · [bringup.launch.py](src/nav_car_bringup/launch/bringup.launch.py) · [navigation.launch.py](src/nav_car_bringup/launch/navigation.launch.py) |
| 工作流与 Web 控制台 | 统一编排仿真与实车会话（标定 / 建图 / 导航 / 动态改参 / 急停锁存） | [workflow.py](scripts/workflow.py) · [web_server.py](scripts/web_server.py) · [navigation.js](web/navigation.js) |
| 仿真场景 | `campus.sdf`（平坦校园）+ `terrace_courtyard.sdf`（3D 起伏斜坡庭院） | [terrace_courtyard.sdf](src/nav_car_gazebo/worlds/terrace_courtyard.sdf) · [generate_terrace_courtyard.py](src/nav_car_gazebo/scripts/generate_terrace_courtyard.py) |

---

## 3. 已验证基线（WSL 仿真 + 真机部署）

- **6-DoF 斜坡闭环建图（`terrace_courtyard`）**：从 `1.96°` 斜坡原点出发完成 55 m / 14 航点起伏环路（高程 `0.00 m → +0.55 m → -0.02 m`），**Z 轴闭环误差 `0.021 m`**，保存 704×648 洁净 PGM（无上坡地面误涂黑）；参考地图保留在 WSL `log/workflow_runs/20261128-151842-mapping-426a2c/`。
- **6-DoF 斜坡定位与 TPE 重定位**：直连快路径 `1.25 s` 进入 `healthy`；`+3.8 m / +80°` 大偏差 6-DoF TPE `41.05 s` 收敛（`z` 误差 `0.001 m`，横滚/俯仰差 `< 0.1°`）。
- **Nav2 纯静态全局层 + `RotationShimController` + 自车裁剪外停障**：在 `terrace_courtyard` 实测 4 组目标（含两次 180° 原地掉头与爬坡往返），`launch.log` 零 `ERROR`、零 `circumscribed` 告警，180° 掉头主动触发纯原地旋转，4 点航向误差均在 `2.1°–8.2°`，动态改参经 `RotationShimController` 下发至 MPPI 与 `collision_monitor` 正常生效。
- **静态图策略已定案**：导航期直接沿用建图期 `ndt_node` 同步生成的 `map.pgm / map.yaml`，保持与 SLAM 建图一致，不做离线重投影。

---

## 4. 已知边界与下一步待办

1. **实车场地复测**：在 `192.168.1.7` 现场试跑新版 6-DoF 建图定位与 Nav2 参数（确认 `RotationShimController` 原地转向手感、自车裁剪外 `PolygonStop / PolygonSlowdown` 停障距离、斜坡表现）。
2. **实车硬件细节补齐**：
   - 复测两台 N10 实装光心高度并核对 [real_sensors.yaml](src/nav_car_bringup/config/real_sensors.yaml) 外参；
   - H30 整车磁标定与陀螺零偏写入后，复核断电持久化与多已知方向绝对航向残差。
3. **暂缓功能（后续按需开启）**：
   - 离线语义地图编辑器与 Nav2 原生 `costmap_filter_info_server` + `KeepoutFilter`（可通行区 / 禁行区 / 偏好路线）；
   - 逐点运动去畸变（待具备可信逐点时间戳与稳定平移速度输入后再评估）。
