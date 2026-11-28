# 实机传感器：特性、配置与操作

更新于 2026-11-28。实车工控机 CV15S（Ubuntu 24.04 / ROS 2 Jazzy）接入一台镭神 C16、两台镭神 N10、一台 WHEELTEC H30 及可选的 WHEELTEC G60。

工作台启动流程见 [README.md](README.md#2-构建与运行)。本页记录接线、外参、自车裁剪、H30 标定协议、GNSS 对齐及雷达软件停机命令。

---

## 1. 工控机接线与通信

- **设备映射**：[cv15s_hardware.json](src/nav_car_bringup/config/cv15s_hardware.json) 按稳定 `/dev/serial/by-id/` 预选串口；N10 序列号 `5A6C086726`（`/scan_left`）与 `5A6C086194`（`/scan_right`）。
- **C16 专用网口**：`enp0s31f6` 配置主机地址 `192.168.1.102/32` 并仅对 `192.168.1.200/32` 设主机路由（避免与 WLAN `192.168.1.0/24` 冲突）；MSOP 点云 UDP `2368`，DIFOP 设备包 UDP `2369`。
- **DDS 与端口**：实车使用 `ROS_DOMAIN_ID=44`、`rmw_fastrtps_cpp` 本机回环（[real_sensors_dds.xml](src/nav_car_bringup/config/real_sensors_dds.xml)），工作台 HTTP `8080`、rosbridge `9090`。终端检查数据时先加载：
  ```bash
  source /opt/ros/jazzy/setup.bash
  source install/setup.bash
  NAV_CAR_DESKTOP_SERVICE=1 source scripts/real_sensors_env.sh
  ```

---

## 2. 传感器特性与当前配置

### C16（三维 16 线激光雷达）
- 水平 360°、10 Hz、约 3.1 万点/帧，提供 `x/y/z/intensity/ring/time`；必须保留 DIFOP 接收用于型号与通道角度解析。
- 配置 [real_c16.yaml](src/nav_car_bringup/config/real_c16.yaml)：`min_range=0.15 m`、`max_range=200 m`、`coordinate_opt=true`、`publish_scan=false`。
- 主输入用于 6-DoF NDT 建图/定位，以及经 Autoware CZM 地面分割后的 3D 障碍点云与 `/scan_nav` 切片。

### N10（两侧 2D 单线激光雷达）
- 单线 360° TOF、10 Hz，原始话题 `/scan_left/vendor`、`/scan_right/vendor`，经适配节点修正 `angle_increment` 后发布 `/scan_left`、`/scan_right`，再经 [lidar_self_filter.py](scripts/lidar_self_filter.py) 过滤自车回波输出 `/scan_left/self_filtered`、`/scan_right/self_filtered`。
- 仅用于近距低矮避障（`local_costmap` + `collision_monitor`），**不接入 `global_costmap`**，防止斜坡俯仰将坡面误标入静态规划层。

### H30（姿态与磁场传感器）
已回读并写入 Flash 开启 AHRS 与磁场输出：

| 项目 | 当前值 | 说明 |
| --- | --- | --- |
| 算法模式 | AHRS (`0x01`) | 已从 VRU (`0x02`) 切换 |
| 输出掩码 | `0x00F8` | 含加速度 `0x10`、角速度 `0x20`、磁归一化 `0x30`、原始磁场 `0x31`、欧拉角 `0x40`、四元数 `0x41` |
| 频率 / 波特率 | 200 Hz (`0x09`) / 460800 (`0x04`) | 460800 以回读为准（手册 406800 为笔误） |

- 载体 FLU、地理 ENU，+X 朝向车头。标准 `/imu/data` 用于 6-DoF EKF（横摆角速度 `wz` 与重力横滚/俯仰软融合）以及感知支路调平；原始磁场位于 `/h30/sensor_10axis`（`mag_raw` 单位 mGauss，换算 tesla 为 `×1e-7`）。

### G60（单天线 GNSS）
- NMEA0183、1 Hz、9600 波特率（注意恢复出厂可能变为 115200，勿随意恢复出厂）；标称水平精度 `< 2.5 m`。
- 仅用于地理参考与导航粗初始化种子，**不接入 EKF 连续跟踪**（`ekf_gnss:=false`），避免米级多径漂移干扰 NDT 跟踪。

---

## 3. 驱动来源、外参与自车裁剪

- **官驱隔离构建**：`src/third_party/{lslidar_c16,lslidar_n10,yesense_h30,wheeltec_g60}`，来源与修改见 `scripts/official_lidars.json`、`scripts/official_sensors.json`；分别通过 `scripts/build_official_lidars.sh` 和 `scripts/build_official_sensors.sh` 编译到 `.cache/`。
- **传感器外参**（[real_sensors.yaml](src/nav_car_bringup/config/real_sensors.yaml)，相对离地 `0.13 m` 的 `base_link`，单位 m / rad）：

| frame | xyz | rpy |
| --- | --- | --- |
| `lidar_16_link` | `[-0.16, 0.0, 1.32]` | `[0.0, 0.0, 0.0]` |
| `scan_left_link` | `[0.57, 0.27, 0.41]` | `[0.0, 0.0, 1.5708]` |
| `scan_right_link` | `[0.57, -0.27, 0.41]` | `[0.0, 0.0, -1.5708]` |
| `imu_link` | `[-0.16, 0.16, 1.24]` | `[0.0, 0.0, 0.0]` |
| `gnss_link` | `[-0.16, -0.16, 1.24]` | `[0.0, 0.0, 0.0]` |

> 注：以上为当前仓库使用的对称 CAD 对齐外参；两台 N10 实装光心高度仍待现场复测微调。

- **统一自车回波截断**（`base_link` 坐标系，[real_sensors.yaml](src/nav_car_bringup/config/real_sensors.yaml#L20-L28) 与 [perception.yaml](src/nav_car_bringup/config/perception.yaml#L8-L12) 保持一致）：
  - `min_xyz: [-0.45, -0.42, -0.18]`，`max_xyz: [0.92, 0.42, 1.55]`
  - 最小有效测距：`lidar_16: 0.50 m`（`pointcloud_filter` `min_range: 0.45 m`），`scan_left / scan_right: 0.25 m`。
  - Nav2 `collision_monitor` 的 `PolygonStop`（`x ∈ [-0.53, +1.06]`, `y ∈ [-0.50, +0.50]`）严格位于自车裁剪框之外，保证有效停障。

---

## 4. H30 标定、协议与诊断探针

### 工作台一键标定
通过「标定 → IMU 标定」（[imu-calibration.html](web/imu-calibration.html)、[h30_calibration.py](scripts/h30_calibration.py)）采集静止陀螺零偏与整圈平面磁场，确认后自动暂停 H30 官驱、直写 Flash 并回读验证、再恢复官驱；记录位于 `log/imu_calibration/`。

### H30 已核对串口写入协议（YIS106-AQMI V01.02.03）
校验算法：从字节 2 至载荷末字节依次累加 `ck1 = (ck1 + b) & 0xff`、`ck2 = (ck2 + ck1) & 0xff`。

- **模式与输出配置**：
  - 查询模式：`59 53 4D 08 00 02 57 4E`；查询掩码：`59 53 04 00 00 04 0C`
  - AHRS 写 Flash：`59 53 4D 12 00 02 01 62 CE`；`0x00F8` 写 Flash：`59 53 04 12 00 F8 00 0E 4C`（写掩码前应先查询再 OR bit5，勿盲写）
- **陀螺零偏写 Flash**（**增量叠加**当前存储值）：`59 53 05 72 00 03 0C` + 3 个 `int32`（静止均值 `×1e6` 截断，小端）+ 2 字节校验。实测静止 Z 轴均值可从 `2.016°/s` 降至 `-0.003°/s`。
- **2D 磁校准写 Flash**（57 字节，与 YIS Manager V2.8.7 `slotWriteCalib2D` 逐字节一致）：帧头 `59 53` + `05 92 01 07 30` + 48 字节（行优先 `3×3` 矩阵 `R` 与偏置 `X0` 共 12 个 `int32`，`×1e6` 截断，小端）+ 2 字节校验。

### 独立传感器诊断录包
```bash
cd ~/nav-car-sim
source /opt/ros/jazzy/setup.bash
source .cache/official_sensors/h30/install/local_setup.bash
NAV_CAR_DESKTOP_SERVICE=1 source scripts/real_sensors_env.sh
python3 scripts/sensor_probe.py record log/sensor-probe-$(date +%Y%m%d-%H%M%S)
python3 scripts/sensor_probe.py summarize "log/imu_calibration/<会话目录>"
```

---

## 5. GNSS、磁航向与地图对齐

| 场景 | 流程 |
| --- | --- |
| 有 GNSS 建图 | 用有效 GNSS 与经 WMM2025 磁偏角修正的车头航向建立地理参考，保存 WGS84 原点 |
| 无 GNSS 建图 | 以出发车体位姿为本地原点保存地图 |
| 有 GNSS + 地理参考地图导航 | 自动生成粗初始位姿种子（含天线杆臂换算），由 6-DoF NDT 匹配确认 |
| 其他导航组合 | 在网页手动给定粗初始位姿与朝向 |

地理坐标与 WMM2025 磁偏角换算由 [geo_reference.py](scripts/geo_reference.py) 提供。

---

## 6. 雷达软件停机与恢复

> **安全提示**：停止驱动、关网页或拔网线均**不等于断电**；彻底省电或检修时请直接切断 C16 电源与 N10 USB/5V 供电。

保持官驱运行并加载 C16 消息环境（`.cache/official_lidars/c16/install/local_setup.bash` + `NAV_CAR_DESKTOP_SERVICE=1 source scripts/real_sensors_env.sh`）：

```bash
# 软件停机：先关 C16 激光，等至少 1 个新 DIFOP（约 2 秒）再停电机
ros2 service call /lslidar_control lslidar_msgs/srv/LslidarControl '{laser_control: 0}'
ros2 service call /motor_control lslidar_msgs/srv/MotorControl '{motor_control: 0}'
ros2 topic pub --once /lslidar_order std_msgs/msg/Int8 '{data: 0}'
ros2 topic pub --once /n10_right/lslidar_order std_msgs/msg/Int8 '{data: 0}'

# 恢复：先启 C16 电机，等新 DIFOP 后再开激光
ros2 service call /motor_control lslidar_msgs/srv/MotorControl '{motor_control: 1}'
ros2 service call /lslidar_control lslidar_msgs/srv/LslidarControl '{laser_control: 1}'
ros2 topic pub --once /lslidar_order std_msgs/msg/Int8 '{data: 1}'
ros2 topic pub --once /n10_right/lslidar_order std_msgs/msg/Int8 '{data: 1}'
```

若 C16 完全停流导致官驱无法刷新 DIFOP（服务返回 `false`），可使用工控机 `~/navcar-lidar-calibration/ab-test/restore_c16.py` 基于有效 DIFOP 发送一次组合恢复包。工控机静止实测确认：三台雷达停转前后 H30 航向均值仅变化 `+0.030°`，磁场均值变化 `0.062 µT`。
