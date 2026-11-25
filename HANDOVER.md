# 项目交接：差速轮椅实车与仿真

## 实车交接（2026-11-24）

实车部署在 Ubuntu 24.04 / ROS Jazzy 工控机 `wheelchair@192.168.1.7`，项目目录为 `~/nav-car-sim`。`nav-car-workbench.service` 已启用且在线，桌面「轮椅控制台」打开 `http://127.0.0.1:8080/setup.html`。开发及仿真在 WSL 的同名目录，Windows 是工作镜像。 [启动与部署](README.md#实车当前状态)

### 已实现

| 模块 | 当前行为 | 接手入口 |
| --- | --- | --- |
| 开机服务 | HTTP 8080、rosbridge 9090 仅监听本机，ROS 域 44 | [服务安装](scripts/install_workbench.sh) · [服务运行](scripts/workflow_dashboard.py) |
| 启动台 | 仅提供实车。选择 H30 和左右 N10 端口，可选 G60，连接后锁定端口设置。C16 走专用网口 | [启动台](web/setup.html) · [端口交互](web/setup.js) · [工控机配置](src/nav_car_bringup/config/cv15s_hardware.json) |
| 油门标定 | 遥控移动建立局部地图，直线和旋转各自一次启动。可按直线结果估算旋转。START 放行来自底盘上报，接管中止自动采样。结束会话释放临时地图，记录和 MCAP 留在工控机 `log/workflow_runs/` | [会话编排](scripts/workflow.py) · [采样](src/nav_car_control/nav_car_control/drive_calibrator.py) · [页面](web/index.html) |
| 传感器与相对定位 | 官驱读取 C16、双 N10、H30 和可选 G60。C16 自车过滤点云进入临时 NDT 建图，50 Hz Core EKF 融合 NDT 平面位姿与 H30 横摆角速度。轮速、开环速度和加速度位移积分未接入手推会话 | [传感器 launch](scripts/real_sensors.launch.py) · [外参](src/nav_car_bringup/config/real_sensors.yaml) · [NDT](src/nav_car_ndt/src/ndt_node.cpp) · [EKF](src/nav_car_localization/src/core_ekf_node.cpp) |
| 可选 GNSS | 无定位时照常输出本地里程计。有有效定位后，公共地理参考模块用 WMM2025 磁偏角和天线杆臂建立本地与 ENU 的关系，显示真北方位。GNSS 位置经 EKF 门控更新，室外 bag 已确认这条链路 | [地理参考](scripts/geo_reference.py) · [实测摘要](SENSORS.md#gnss磁航向与地图对齐) |
| IMU 标定 | 当前启动台入口为「标定」。工控机直连 H30 采集静止零偏和整圈磁场，支持可选真北参考、拟合预览、设备写入回读。之前的定位检查入口保留在程序内部 | [标定界面](web/imu-calibration.html) · [拟合与串口协议](scripts/h30_calibration.py) |

ESP32 底盘固件和接线仍在仓库，手推会话不启动底盘控制。固件文档中 ESP32 QEMU 与 USB 底盘接入页面属于先前的联调入口。 [底盘固件](firmware/base_controller/README.md)

### 待接手

- **当前验收**先核对手推里程计精度。已有室外 bag，待补独立位置参考。两台 N10 的实际光心高度待测，外参仍使用模型高度。
- **航向**工作台已接入 H30 标定流程。待现场完成整圈采样、写入实机、复核断电后的持久化及已知方向。 [磁标定记录](SENSORS.md#整车平面拟合进度)
- **工作台后续**油门标定待实车完成整套采样。正式地图保存和实车导航尚未接入当前界面。正式建图按是否接入 GNSS 生成地理或本地地图，只有 GNSS 可用且地图有地理参考时才自动提供导航初始位姿。 [地图和导航初始化规则](SENSORS.md#gnss磁航向与地图对齐)

## 仿真验收记录（2026-11-18）

WSL 三模块流程曾完成「新空图手推/锁图/24 点左右等效标定 → 同次曲线动力学手操建中心花坛环路 → 关联新图粗初始化/自主往返导航」。成果链为 `log/workflow_runs/20261117-233431-calibration-c27c3f`、`20261117-234627-mapping-250b61`、`20261118-002429-navigation-911b3c`。三个分析报告均通过，完整 bag 留 WSL，真值只用于评分。 [仿真验收记录](TRANSFER.md#三模块仿真验收2026-11-18)

以下各节保留 2026-10-29 的交接快照，历史分支为 `main`。

## 1. 当前架构

- 通用小型差速载具，不是阿克曼汽车。
- 仅保留校园场景，支持 Docker 与 Ubuntu 24.04 + ROS Jazzy 原生开发。
- 定位与建图只使用 **LiDAR + IMU**。GNSS、虚拟轮速及其节点、参数、CLI 和 RViz 项均已移除。
- 局部 EKF 只融合 IMU 航向和角速度，发布 `odom -> base_footprint`；没有平移里程计输入。
- NDT 发布 `map -> odom`，使用上一帧激光位姿和速度外推辅助 scan-to-map 配准。
- 初始化使用 16 个位置/航向候选，连续 3 帧合格后才 `healthy`；丢失后在最后可信位姿附近限频局部重定位。
- 局域网 Web 控制台随 `map/localize/nav/calibrate` 自动启动并打开浏览器，退出后清理；也可 `./vehicle web` 手动启动。页面使用 8080，rosbridge 使用 9090，仅限可信局域网。
- Pygame 控制台和自定义 RViz 面板已移除；RViz 仅在 `NAV_CAR_RVIZ_DEBUG=1` 时用于原生调试图层。
- 电机接口区分 `DRIVE/BRAKE/COAST/MIXED`：零 duty 两端拉低抱闸，`/vehicle/coast` 显式请求两端拉高悬空；`/vehicle/stop` 提供电机节点内急停锁存。
- 建图按 1.0 m 或 0.35 rad 插入关键帧；自动保存由独立工作线程执行，手动保存等待结果。PCD/PGM/YAML 仍非跨文件事务。
- 点云诊断补充点数、丢弃比例、年龄、耗时和时间字段；逐点 de-skew 尚未实现。
- 支持 `use_odometry:=false` 的纯 LiDAR 对照路径。
- 正常建图、定位、导航和标定默认打开 Gazebo 与 Web 控制台。`NAV_CAR_HEADLESS=1` 仅用于自动化环境，不启动网页。
- Autoware 参考源码位于 `/home/wujing/autoware/`，未把整套汽车栈引入构建。

统一入口为 `./vehicle`，详细使用流程见 `README.md`。

## 2. 已完成的验证

| 项目 | 结果 |
| --- | --- |
| Docker / 原生构建 | `./vehicle image`（含 rosbridge）与 `./vehicle build` 均通过 |
| 子命令帮助 | `map/save/localize/nav/calibrate/test-mapping/shell/build/image --help` 正常 |
| 建图与保存 | 旋转关键帧、异步自动保存和另一终端 `save` 均成功，PCD/PGM/YAML 均生成 |
| 完整 mock 建图 | 214.69 m、4 m/s、1504 样本无缺失；位置 RMS 0.194 m、最大 0.353 m、最大航向误差约 0.66°，返回 0 |
| 纯 LiDAR 对照 | 无 odom、无 IMU 预测，214.90 m、1508 样本无缺失；位置 RMS 0.220 m、最大 0.428 m，返回 0 |
| 初始化 | 正确粗位姿及 `(0.8 m, 0.3 m, 0.6 rad)` 偏差均经 16 候选与连续验证进入 `healthy` |
| 电机三态 | `BRAKE -> COAST -> BRAKE` 服务与话题 smoke 通过 |
| RViz | 自定义面板已移除；原生地图和 Debug 图层保留 |
| Web 控制台 | 自动启动、健康检查、桌面/手机布局、实时地图与状态、初始化、手动驾驶、急停锁存、两点路径执行均通过；返回 `finished with status 4` |
| Nav2 | 生命周期 active 后完成一个真实 `NavigateToPose`，返回 `STATUS_SUCCEEDED (4)` |
| 标定（较早一轮完整采集） | 40 点全部完成；正反向满档约 +3.765/-3.684 m/s，最大角速度约 3.225 rad/s |

主要测试产物：

- `log/mapping_test.json` 与 `log/mapping_test/campus.*`
- `log/lidar_mapping_test.json` 与 `log/lidar_mapping_test/campus.*`
- `log/calibration_test/drive.json`

测试地图和标定曲线不会自动覆盖用户地图或 `calibration/drive.json`。电机已恢复为旧版空载 1.6 m/s 配置，与默认曲线的约 1.45 m/s 满档速度一致；短时满档实测约 1.369 m/s。`log/calibration_test/drive.json` 是此前空载 6.0 m/s 配置的历史曲线，不适用于当前电机。

## 3. 最近修复

- 油门标定重构为实机友好的 **「悬空手推粗建局部图 → `/ndt/freeze_map` 内存锁图 → 跑道零点重锁 → 24 点自动标定」** 两阶段流程：
  - `ndt_node` 支持 `mode:=calibration` 细精度临时会话（0.10 m 滤波体素、0.75 m NDT 分辨率、0.40 m 关键帧步长、每关键帧即时刷新局部 target，纯内存不写盘）及 `/ndt/freeze_map` 服务。
  - Gazebo `KinematicDrive` 插件新增基于单步物理外力矩（`AddWorldWrench`）的仿真手推通道，仅在电机处于 `COAST` 悬空且未急停时响应 `/vehicle/push_cmd`，松手后完全交还物理引擎与电机力矩。
  - Web 控制台新增「手推与标定」卡片，支持按住手动推拉、一键「仿真往返手推」和「锁定局部图并标定」，同时支持终端回车触发与 `--auto` 全自动模式。
- 电机空载速度从 6.0 恢复为 1.6 m/s；相关包构建通过，4 秒满档 smoke 测得约 1.369 m/s。
- 新增 H 桥三态接口与电机节点内急停锁存；日常操作改为局域网 Web 控制台，RViz 自定义面板已移除。
- NDT 新增多假设初始化、连续帧验证、局部重定位、候选/修正/质量轨迹标记；粗位姿时间戳过新时回退最新 odom。
- 建图新增旋转关键帧、保存状态与单工作线程异步保存；纯 LiDAR 验证发现稀疏地图 TP 硬门限会冻结轨迹，已改为建图默认只显示 TP，在线定位仍独立门控。
- Nav2 在定位丢失时取消目标并发布抱闸指令，恢复后不自动继续旧目标。

- 移除失效的 `cancel_all_goals()`，统一改用标准 `CancelGoal` action 服务。
- 修复正常标定完成和 Ctrl-C 时的 `ExternalShutdownException`。
- 修复 `autosave_interval:=0` 的整数/double 类型崩溃，启动标定前等待 NDT 位姿。
- 标定默认单段空间改为 20 m，地点改到南侧外环直路 `(24,3)` 朝 +X，避开中央喷泉。
- 恢复标定和普通使用时的 Gazebo/RViz 默认显示。
- 角速度阶段不再误用直线行驶的横向误差限制；横向车道检查仅用于线速度阶段。
- 标定新增独立单线激光防撞：
  - 输入 `/scan_left`、`/scan_right`。
  - 阈值为固定距离 + 速度×反应时间 + 制动距离。
  - 默认固定距离 0.65 m、反应时间 0.45 s、制动减速度 4.0 m/s²、激光超时 0.5 s。
  - 障碍过近或激光超时立即抱闸。
- RViz 新增 `Calibration Status`，显示档位、状态、估计速度和最近障碍距离。
- 秒级 smoke 已验证：角速度不再被横向误差误杀、直线限制仍有效、近障碍抱闸和激光超时抱闸。

**重要边界：两路单线激光只覆盖前向，不能声称全向防撞；后退仍需要空旷后方和独立急停。**

## 4. 当前未完成 / 未复验事项

1. **最新标定安全逻辑与手推锁图流程已完成 4 点端到端物理 smoke，尚未跑完整 24 点长流程复验。**
2. 默认标定采样已调整为 24 点（`--full-grid` 保留 40 点）：
   - 线速度：`±0.1、±0.2、±0.4、±0.6、±0.8、±1.0`
   - 角速度：`±0.15、±0.25、±0.4、±0.5、±0.65、±1.0`
3. RViz/Gazebo 的视觉效果、视角和操作手感需要用户实际检查，自动化只验证了窗口与插件加载。
4. 已验证正确/偏差初始化，但尚未独立故障注入验证自动 `lost -> relocalizing -> healthy`；导航也未覆盖完整校园路线、动态避障和所有退出场景。
5. 自动保存已异步化，但 PCD/PGM/YAML 仍不是跨文件整体事务，也没有统一地图版本元数据。
6. 逐点运动去畸变尚未实现：当前缺少可信逐点时间和独立平移速度输入，不能把整帧 TF 当成 de-skew。
7. Nav2 `FollowPath.desired_linear_vel` 当前仍为 0.35 m/s；恢复低速电机后，仍需结合新标定曲线验证导航速度与制动表现。
8. 当前是借鉴 Autoware UI 和初始化行为的轻量实现，尚未迁移完整 `autoware_ndt_scan_matcher/pose_initializer` 包及其协方差估计。
9. 真实电机、载荷、打滑、抱闸和实机传感器均未验收，仿真结果不能直接作为实机部署依据。

## 5. 建议下一步

优先由用户进行可视化与长流程测试，避免重复自动跑长测试：

```bash
# 最新安全逻辑的完整标定：确认最后 ±1.0 角速度档位不再被横向误报中止
./vehicle calibrate --output calibration/drive.json --space 20.0

# 检查 RViz 状态、障碍显示、视角和操作手感
./vehicle map
./vehicle nav --map log/mapping_test/campus

# 检查候选位姿、修正箭头、关键帧、质量轨迹和配准点云
NAV_CAR_RVIZ_DEBUG=1 ./vehicle nav --map log/mapping_test/campus

# 需要重新验证完整建图时再运行，约 160 秒
./vehicle test-mapping
```

标定通过并检查曲线后，再决定是否将默认采样改成上述 24 点。不要把未经检查的测试曲线直接覆盖到实机配置。

## 6. 仓库状态与协作注意

- 当前分支为 `main`，没有提交历史；源码目前均为 untracked。**不要执行 `git clean` 或误删这些文件。**
- 当前没有运行中的 Docker 容器或后台测试。
- 长时间建图、完整标定和视觉验收交给用户运行；后续修改优先使用静态检查和秒级 smoke。
