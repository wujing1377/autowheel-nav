# 第三方组件与资产授权清单（Third-Party Licenses & Asset Provenance）

本仓库第一方代码与自研资产默认采用 **Apache License 2.0**（见根目录 [LICENSE](LICENSE) 与 [NOTICE](NOTICE)）。所有第一方 ROS 2 功能包（`src/autowheel_*`）均在各自的 `package.xml` 中统一声明 `Apache-2.0`。

下文列出仓库中全部第三方代码、厂商驱动、前端库及三维/场景资产的授权与合规边界。

---

## 1. 随主工作空间编译链接的第三方代码

| 组件路径 | 上游来源 | 许可证 | 版权声明 | 本地修改与隔离说明 |
| --- | --- | --- | --- | --- |
| `src/third_party/autoware_core` | Autoware Core 1.10.1 (`autoware_kalman_filter`, `autoware_ekf_localizer`, `autoware_localization_util`, `autoware_ndt_scan_matcher`) | **Apache-2.0**（内嵌 `ndt_omp` 为 **BSD-2-Clause**） | Autoware Foundation / TIER IV, Inc.；`ndt_omp` 版权归 `k.koide (2019)` | 保留原始 `LICENSE`；通过 `COLCON_IGNORE` 隔离并按源文件由 `autowheel_localization` / `autowheel_ndt` 显式编入 |
| `src/autowheel_perception/include/autowheel_perception/autoware_ground_filter.hpp` | 改编自 Autoware Core 1.10.1 `autoware_ground_filter` (CZM) | **Apache-2.0** | Autoware Foundation / TIER IV, Inc. | 适配为独立 PCL `PointXYZ` 头文件，文件头保留改编与 Apache-2.0 声明 |
| `src/third_party/ndt_omp` | `koide3/ndt_omp` | **BSD-2-Clause** | Copyright (c) 2019, k.koide | 保留原始 `LICENSE`；已剔除未使用的示例点云与截图（`data/`） |

---

## 2. 独立进程运行的硬件厂商驱动（非链接隔离）

下列驱动位于 `src/third_party/` 且均带有 `COLCON_IGNORE`，**不参与主 ROS 2 工作空间编译，也不与任何第一方 Apache-2.0 二进制静态或动态链接**；仅通过 `scripts/build_official_{lidars,sensors}.sh` 独立编译至 `.cache/` 并作为独立 ROS 2 节点运行，通过标准 ROS 2 话题通信。

| 组件路径 | 上游来源 / 版本 | 许可证 | 版权 / 声明 | 本地修改与合规说明 |
| --- | --- | --- | --- | --- |
| `src/third_party/lslidar_c16` | `Lslidar/Lslidar_ROS2_driver` (`C16_V4.0`, commit `c73152cd`) | **Apache-2.0**（根目录 `LICENSE`；`package.xml` 另标 `BSD`） | Copyright 2022 LeiShen Intelligent | 保留原始 `LICENSE`；改动详见 [scripts/official_lidars.json](scripts/official_lidars.json) |
| `src/third_party/lslidar_n10` | `Lslidar/Lslidar_ROS2_driver` (`N10_V1.0`, commit `bef9d813`) | **GPL-3.0-or-later**（`package.xml` 与源码头声明） | LeiShen Intelligent / Nick Shu | **强 Copyleft 隔离边界**：已补齐官方 GPL-3.0 全文于 `src/third_party/lslidar_n10/LICENSE`；仅作为独立进程发布 `/scan_*` 话题，不与主工作空间链接；修改点见 [scripts/official_lidars.json](scripts/official_lidars.json) |
| `src/third_party/yesense_h30/serial_ros2` | WHEELTEC H30 SDK 随附 `wjwwood/serial` ROS 2 移植版 | **MIT**（源码头） / **Apache-2.0**（`package.xml`） | Copyright (c) 2012 William Woodall | 保留源码头原始 MIT 许可声明；独立进程运行 |
| `src/third_party/yesense_h30/yesense_ros2` | WHEELTEC H30 产品包 Yesense ROS 2 SDK | **Apache-2.0**（`package.xml` 声明） | WHEELTEC / Yesense | 未再分发厂商说明文档；改动详见 [scripts/official_sensors.json](scripts/official_sensors.json) |
| `src/third_party/wheeltec_g60` | WHEELTEC G60 产品包（`nmea_msgs` / `nmea_navsat_driver`） | **BSD-3-Clause**（源码头及 `package.xml`） | Copyright (c) 2013, Eric Perko 等 | 保留原始 BSD 声明，未再分发厂商文档；改动详见 [scripts/official_sensors.json](scripts/official_sensors.json) |

---

## 3. 前端与脚本资源

| 文件路径 | 来源 | 许可证 | 说明 |
| --- | --- | --- | --- |
| `web/roslib.min.js` | RobotWebTools `roslibjs` | **BSD-3-Clause** | 完整许可证保存在 [web/ROSLIB-LICENSE](web/ROSLIB-LICENSE) |
| `web/qr.js`、`web/chase-view3d.js` 及其他 `web/*.{html,js,css}` | 本项目原创（零外部 CDN 依赖） | **Apache-2.0** | 纯原生 HTML/CSS/JS/WebGL 实现 |
| `scripts/ros.key` | ROS 2 官方 APT 签名公钥 | 公开公钥文件 | 仅用于 `setup-native.sh` 校验并安装 ROS 2 APT 软件源密钥环（附 SHA-256 校验） |

---

## 4. 三维模型、仿真场景与固件资产归属

| 资产路径 | 来源 | 许可证 | 说明 |
| --- | --- | --- | --- |
| `src/autowheel_description/models/wheelchair/`（含 `wheelchair.glb`、`meshes/*.obj`、`sensors/lidar-brackets-flipped.step`、`generate_model.py`） | 本项目自有实车扫描重建 + 自研支架 CAD 与程序化建模脚本 | **Apache-2.0** | 详见 [src/autowheel_description/models/wheelchair/README.md](src/autowheel_description/models/wheelchair/README.md) |
| `src/autowheel_gazebo/worlds/`（`campus.sdf`、`terrace_courtyard.sdf`、贴图与网格） | 本项目程序化生成脚本 `generate_terrace_courtyard.py` 与自有场景建模 | **Apache-2.0** | 无外部第三方贴图或模型依赖 |
| `firmware/base_controller/` | 本项目原创 ESP-IDF 固件 | **Apache-2.0** | 依赖外部安装的 ESP-IDF（Apache-2.0） |

---

## 5. 系统级运行时依赖（未打包进仓库）

由 Ubuntu 24.04 / ROS 2 Jazzy APT 源安装，不在本仓库再分发：
- **ROS 2 Jazzy / Nav2 / Gazebo Harmonic / PCL / Eigen3 / OpenMP / rosbridge_suite**（主要为 Apache-2.0 / BSD-3-Clause / MPL-2.0）。

> **合规提示**：若未来将本仓库公开对外分发或用于闭源商业打包，需特别保留 `src/third_party/lslidar_n10/` 的 GPL-3.0 源码公开义务（或将其改为用户装机时通过脚本从上游拉取，不随仓库一并分发）。
