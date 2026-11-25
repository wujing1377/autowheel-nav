# 差速轮椅实车工作台与校园仿真

后轮差速轮椅的 ROS 2 工程。实车工作台提供 IMU 和油门标定，仓库保留 Gazebo 校园仿真及 Nav2、建图和前馈标定的验收记录。 [轮椅模型与装配](src/nav_car_description/models/wheelchair/README.md)

## 实车当前状态

更新于 2026-11-24。Ubuntu 24.04 / ROS Jazzy 工控机 CV15S（`wheelchair@192.168.1.7`）开机运行 `nav-car-workbench.service`。桌面「轮椅控制台」打开本机启动台 `http://127.0.0.1:8080/setup.html`。本次核对服务已启用并运行，启动台返回 HTTP 200。

1. 在启动台选择传感器端口并连接。C16 和 H30 用于局部定位，两台 N10 可选，G60 由 GNSS 开关控制。实车启动台只提供实物入口。
2. 进入「标定 → IMU 标定」，采集静止零偏，再旋转一整圈采集平面磁场。可在开始前开启「对齐真北」，应用前再对准起始方向。确认后写入 H30。
3. 结束会话返回启动台，传感器保持连接。IMU 标定记录留在工控机的 `log/imu_calibration/`。

油门标定从启动台单独进入。用手柄移动建立局部地图，摆车后一次启动直线采样，再选择实际旋转采样或按直线结果估算。页面设置直线范围（默认 5 m）、旋转范围（默认 360°）和共用二分次数（默认 5）。手柄接管时停止本段，松开摇杆后按 START 放行，再从页面启动。直线和旋转记录保留在工控机的 `log/workflow_runs/`，应用后写入 `calibration/real_drive.json`。底盘服务使用轮椅实测后轮中心距 0.510 m，标定档位从底盘配置的最大占空比逐次减半。

现有定位链由 C16 NDT 和 H30 横摆角速度组成 50 Hz 融合里程计。有效 GNSS 位置更新已在室外实测中确认，正式地图保存和实车自主导航仍待接入工作台。 [GNSS 与定位实测](SENSORS.md#gnss磁航向与地图对齐)

静止时三台雷达软件停机，H30 航向均值仅变化 0.030°，三路扫描均已恢复。当前按固定装车磁场偏差做平面标定，已有离线拟合，尚未写入 H30。 [磁标定进度](SENSORS.md#整车平面拟合进度) · [三雷达启停实测](SENSORS.md#63-工控机三雷达启停与-h30-实测2026-11-23)

仿真命令见下文，使用 WSL Ubuntu 24.04 和仓库根目录的 `./vehicle`。Docker 保留供历史环境复现。

## 本机固定开发目录

- **实际开发与运行（WSL Ubuntu-24.04）**：`~/nav-car-sim`，即 `/home/setsuna/nav-car-sim`。
- **Windows 工作镜像**：`C:\Users\13775\source\repos\nav-car-sim`，同步源码、地图和说明，不复制构建缓存、导航 bag 或运行日志。
- **Windows 直接访问实际项目**：`\\wsl.localhost\Ubuntu-24.04\home\setsuna\nav-car-sim`。

继续开发以 WSL 目录为准，建议用编辑器的 WSL 远程模式打开它。Windows 镜像用于浏览、检索与查阅说明；在 Windows 镜像单独修改的源码不会自动回传 WSL。不要在 `/mnt/c` 镜像中运行 ROS 构建或仿真。

```bash
# WSL 终端
cd ~/nav-car-sim
./run-transfer.sh build --executor sequential
./run-transfer.sh nav --map log/mapping_runs/visual-final-20261116/campus

# 开发修改并核对 SHA256SUMS 后，同步到 Windows
python3 scripts/sync_windows_workspace.py
```

Windows 在本项目目录运行 `sync-from-wsl.cmd`，效果相同。同步前会校验 WSL 清单，并检查 Windows 是否有相对其清单的本地修改；有冲突时拒绝覆盖，不删除 Windows 独有文件。`README.md`、`TRANSFER.md`、`HANDOVER.md` 同步为相同内容。源码变更后先核对并更新 `SHA256SUMS`，再同步，不能用重新生成清单掩盖未经检查的修改。

历史临时解包目录已迁移，不再用于开发。地图、完整 bag 和验收结果均保留在 WSL 实际项目的 `log/` 中；Core 迁移录制为 `log/navigation_e2e/core-migration-4` 与 `core-migration-5`。`accepted-web` 是迁移前历史基准，不能替代新版本验收。

## 1. 构建

### Ubuntu 24.04 工控机

工控机安装 ROS 2 Jazzy。开机启动 `nav-car-workbench.service`，桌面「轮椅控制台」打开本机启动台 `http://127.0.0.1:8080/setup.html`。选择实车传感器端口后进入「标定」。

```bash
cd ~/nav-car-sim
sudo bash scripts/prepare_ubuntu_host.sh enp0s31f6
bash ./vehicle --native build --base-paths src --executor sequential
bash scripts/build_official_lidars.sh
bash scripts/build_official_sensors.sh
bash scripts/install_workbench.sh src/nav_car_bringup/config/cv15s_hardware.json
```

准备脚本使用专用网口地址 `192.168.1.102/32`，并只为 C16 的 `192.168.1.200` 设置有线主机路由。工作台使用 `cv15s_hardware.json` 中的 USB 序列号来预选传感器端口。两台 N10 可选，G60 由启动台的 GNSS 开关控制。实测外参填写到 `src/nav_car_bringup/config/real_sensors.yaml`。系统服务日志可用 `journalctl -u nav-car-workbench` 查看。

### WSL 原生（默认，方案 B）

开发平台采用 Windows 11 + WSL Ubuntu 24.04。ROS Jazzy、Gazebo Harmonic、NDT、Nav2 与网页桥接在 WSL 原生运行。Windows 串口桥和厂家 SDK 可用于传感器联调，实车部署使用上面的 Ubuntu 工控机。 [Windows + WSL 联调接线](SENSORS.md#1-windows--wsl-联调接线与通信)

```bash
cd ~/nav-car-sim
./setup-native.sh
# 后续源码修改只需重新编译
./vehicle build --executor sequential
./vehicle nav --map log/mapping_runs/visual-final-20261116/campus
```

`setup-native.sh` 安装依赖并进行 Release 编译，需要 Ubuntu/ROS 软件源联网和 sudo 权限。如果提示权限不足，先在 Ubuntu 终端执行 `sudo -v` 后重试。`./vehicle` 默认原生；`./run-transfer.sh` 也固定使用原生，并按 `transfer-runtime` 选择 CPU/GPU 渲染。渲染选择不是 NDT 后端选择。

### Docker（历史可选）

旧容器配置保留作复现参考，不是当前部署路径。需要 Docker Engine、Compose 及对应 runtime，显式选择：

```bash
./vehicle --docker image
./vehicle --docker build
```

原生与容器的 `build/install` 缓存不能混用；切换前应分别保留缓存并重新构建。旧 `setup-transfer.sh` 只负责联网构建容器，不用于原生安装。

### GPU 与 CUDA

WSL 使用 Windows NVIDIA 驱动，不在 Ubuntu 安装 NVIDIA 内核驱动。GPU 渲染通过 WSLg/Mesa；本机需 `GALLIUM_DRIVER=d3d12`，实测 renderer 为 `D3D12 (NVIDIA GeForce RTX 3050 Ti Laptop GPU)`、`Accelerated: yes`。原生 Gazebo 服务端与 GUI 均列为 NVIDIA 图形进程，GUI 确认存在 `nav_car` 跟随目标；同一运行的网页导航 bag 已通过。`transfer-runtime` 已设为 `gpu`，`run-transfer.sh` 设置相关变量；需要回退时使用 `LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe ./run-transfer.sh nav --map log/mapping_runs/visual-final-20261116/campus`。

本机曾误装 Linux NVIDIA 580 驱动库，使默认 CUDA 查询发生段错误。已通过 apt 正式卸载 580 驱动、535 与 CUDA 12 残留，并移除当前导航不使用的 cuDNN 13.2 混装组件，保留官方 WSL-Ubuntu CUDA Toolkit 13.1。登录和交互式 shell 统一 `CUDA_HOME/CUDA_PATH=/usr/local/cuda`，不再全局设置 `LD_LIBRARY_PATH`。默认环境下设备查询和 SM 8.6 核函数实测正常（结果 42），D3D12 NVIDIA 渲染正常；项目已移除 `wsl_cuda_env.sh` 的临时驱动路径绕行。ZED SDK、ROS、地图与 bag 未删除。

本工程只在 WSL 内构建、运行，不要求 Windows CUDA Toolkit、cuDNN 或 Windows C++ 编译器。Windows 已使用 NVIDIA 正式卸载器移除 CUDA 12.8/13.1 和 cuDNN 9.20，清除系统/用户 CUDA 环境变量与 PATH 条目；注册表复核无剩余 CUDA 组件，RTX 3050 Ti 驱动 591.86 保留并正常响应，无需重启。没有安装额外 Windows 编译工具。后续硬件 SDK 按实际设备需要安装；CUDA 构建只使用 WSL Toolkit。清理记录与环境备份位于 Windows 镜像 `log/gpu_probe/windows-clean-20261117/`，维护脚本为 `scripts/clean_windows_cuda.ps1`。已打开的 Windows 终端可能仍继承旧 PATH，新开终端生效。

已引入 NVIDIA 官方 [cuPCL](https://github.com/NVIDIA-AI-IOT/cuPCL/tree/x86_64_lib) 的 `cuNDT`，固定提交 `edafe2ae16a5a40b888a89d727b5bb3ec5b02054`，MIT 许可证保留。`./scripts/probe_cundt.sh` 编译并执行未修改的官方样例，只覆盖 PCL/CUDA 构建路径，结果在 `log/gpu_probe/official-*/result.log`，不覆盖地图。其 SASS 为 SM 60/61/62/70/72，PTX 为 SM 72；主分支库为 ARM，不能替代。但本机 Driver API 已成功 JIT 加载其内嵌 PTX，不能仅凭缺少 SM 86 SASS 认定不支持。清理系统后的完整样例仍报 CUDA 209，复测日志为 `log/gpu_probe/official-20261117-004922/result.log`；内部内核注册/启动问题尚未定位，CUDA NDT 仍不可用。

当前定位已迁移为 **Autoware Core multigrid CPU NDT + Core 延迟 EKF**，见第 6 节；建图继续使用原 `ndt_omp`。cuNDT 官方二进制缺少现有后端的收敛状态与配准概率接口，接入不得伪造指标或绕过质量门限。GPU 渲染、CUDA 核函数可用、CUDA NDT 加速是三项独立结论；当前 NDT 计算不使用 CUDA。

正常使用会打开 Gazebo 和 Web 控制台，包括建图、定位、导航与标定，不再启动 Pygame 或 RViz 操作面板。网页服务随命令自动启动，并自动打开浏览器；退出命令后停止网页服务。只有自动化或无显示器环境才使用 `NAV_CAR_HEADLESS=1`，此时也不会启动网页。设置 `NAV_CAR_WEB=0` 可仅关闭网页。

### Web 控制台

`map`、`localize`、`nav`、`calibrate` 会自动启动网页并打开浏览器。已有网页服务时直接复用，也可手动启动或改端口：

```bash
./vehicle web
./vehicle web --port 8081
```

浏览器访问 `http://<运行主机IP>:8080`。页面提供地图/位姿/路径显示、初始位姿设置、单目标和多路径点、手动驾驶。点击并拖动可确定朝向；遥控默认锁定，松开发方向键即抱闸。`急停并锁存` 在电机节点内屏蔽所有驱动，必须显式解除后重新解锁。

网页服务使用 HTTP 8080 和 rosbridge WebSocket 9090，**没有认证或加密，仅用于可信局域网**。原生首次安装执行 `./setup-native.sh`，其中包含 rosbridge。

### 工作流网页开发入口

在 WSL 项目根目录启动：

```bash
cd ~/nav-car-sim
bash scripts/run_workflow_dashboard.sh
# Windows 浏览器打开 http://localhost:8080/
```

实车工作台默认使用 ROS 域 44、HTTP 8080 和 rosbridge 9090。可用 `bash scripts/run_workflow_dashboard.sh 8081 9092` 改端口。需要测试实车接口时可用 `NAV_CAR_REAL_DOMAIN_ID` 指定隔离域。工控机日常操作从桌面入口进入。

先选好 H30、N10 和可选的 G60 端口，再点「连接实车传感器」。在直连串口的 Ubuntu 工控机上，H30 就绪后点「进入标定」。结束会话回到启动台，「断开传感器」释放串口。此前用于定位实测的会话下文保留为记录。

当前可用的手动操作阶段独立于底盘、轮距和油门曲线。临时地图只在会话中使用，结束后释放。MCAP bag 保存 NDT、IMU、可选的 GNSS 和融合里程计。准确度通过实测参考另行比较。正式建图和导航初始化的规则见[传感器文档](SENSORS.md#gnss磁航向与地图对齐)。

工控机工作台使用 Fast DDS 本机回环。WSL 调试继续使用共享内存配置。另开终端检查时，先加载 ROS、项目安装目录和 `scripts/real_sensors_env.sh`。

油门标定记录保存在 `log/workflow_runs/<时间>-calibration-<唯一编号>/`，包含 `session.json`、`events.jsonl`、进程日志和 MCAP bag。下方的标定、动力学建图和导航结果为历史验收记录。

#### 建图、定位与导航联动

- 建图栅格从 LiDAR 原点逐格追踪低位射线，先记录障碍命中，再清空可见的前方空间。占据格阻断后续清空射线。在线地图和保存文件共用这一结果。采样移动阈值在 `core_ndt.yaml` 的 `grid.update_*` 中配置。 [Cartographer 栅格插入](https://github.com/cartographer-project/cartographer/blob/master/cartographer/mapping/2d/probability_grid_range_data_inserter_2d.cc)
- NDT 按采样时间校验输入，短时缺少全局 EKF 预测时使用最近一次匹配锚定的里程计。初始或自动重定位的粗匹配经后续两帧确认后才提交全局 EKF。未获得可信匹配 0.65 s 后降级，1.50 s 后失定位。时限由 `tracking.*` 配置。 [Autoware NDT 输入与诊断](https://autowarefoundation.github.io/autoware_core/main/localization/autoware_ndt_scan_matcher/)
- Nav2 等待地图、最新 TF 和定位状态就绪后激活。失定位或健康心跳超时会制动并取消目标。全局路径使用 SmacPlanner2D 的代价感知 A*，RPP 按速度改变前视距离并用固定距离判断弯道曲率。 [Nav2 Smac 规划器](https://github.com/ros-navigation/navigation2/tree/jazzy/nav2_smac_planner) · [Nav2 RPP 参数](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_regulated_pure_pursuit_controller/src/parameter_handler.cpp)

**原三模块仿真 E2E 基线（2026-11-18）**：实际浏览器完成新空图手推/锁图/24 点左右等效开环标定，再加载同次标定动力学手操 52.644 m 建立中心花坛环路与南侧接近路，最后加载该新图及关联标定，用有偏差的网页粗初始位姿对齐并完成 Nav2 花坛往返。验收成果链如下，三个阶段的真值都仅旁观录包、离线评分，不初始化、驾驶或融合：

| 阶段 | 会话（位于 `log/workflow_runs/`） | 验收报告 |
| --- | --- | --- |
| 标定 | `20261117-233431-calibration-c27c3f` | `calibration_analysis.json` 为 true |
| 动力学手操建图 | `20261117-234627-mapping-250b61` | `mapping_analysis.json` 为 true |
| 新图网页导航 | `20261118-002429-navigation-911b3c` | `navigation_analysis.json` 为 true |

导航粗输入 `(0.7401,0.8856,0.1974 rad)`，位置偏差 1.154 m、朝向偏差 11.31°，18.372 仿真秒后 healthy。网页单目标 `(-0.0250,21.5433,π/2)` 和返回 `(-0.0250,13.7010,-π/2)` 的直线穿过中心池体；不发绕障中间点，Nav2 自主从西侧绕行。两个独立动作 UUID 均首次终态 4，分别耗时 70.311 / 37.801 仿真秒（去程包含从地图原点接近花坛），真值终点误差 0.1998 / 0.2492 m、航向 0.08388 / 0.12920 rad。保守车体矩形至实体池体最小间距 0.4330 / 0.3942 m，计划中心点不进入池体。

严格导航门限未改：NDT RMS 0.01630 m / 最大 0.02515 m，TF P95 0.02822 m / 最大 0.06094 m；无 lost、无异常停顿、真值录制无间隙。曾短暂 degraded 共 7 条健康消息后恢复，不声称全程零降级。实测巡航中位 0.35374 m/s，约为 0.35 m/s 指令的 1.0107 倍；沿用 Nav2 默认架构和当前车体配置、碰撞监控，没有为通过关闭避障或提速。日常 NDT 配准墙钟中位 22.70 ms / P95 35.53 ms；该统计不包含 TPE 初始化搜索，不是 CUDA 或严格性能基准。

每阶段 `bag/` 均保存完整 MCAP。工作流录包已加 `--include-hidden-topics`，同时记录 Nav2 动作 UUID/终态、碰撞状态、NDT TP/NVTL/耗时以及原有传感器、TF、控制话题。首次新图导航 `20261118-001417-navigation-24e356` 虽网页两次到达，因遗漏隐藏 action status，严格报告为 false；不能用它代替补齐动作录包的通过记录。部分 action 类型的嵌入消息定义有 rosbag 警告，但 CDR 消息已实际反序列化并评分；离线分析须 source 本项目 ROS/install 环境。导航预览 `navigation_preview.png` 红色去程、绿色返回、蓝色规划。标准 `./vehicle build --executor sequential` 全部 7 包通过，原有 PCL CMake policy 警告未处理；旧导航评分模式也经原 bag 回归通过。

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python3 scripts/analyze_workflow_navigation.py log/workflow_runs/20261118-002429-navigation-911b3c
```

本次完成的是科研仿真三阶段和上述中心花坛往返，不覆盖整个校园、任意目标、动态障碍、长时间稳定性或实机标定/导航。左右曲线是传感器推算的等效开环模型，不是编码器测量，也未独立辨识转向滑移；响应时间常数仍为经验值。原默认地图/标定以及并行实机配置保持不变，完整 bag 留 WSL，源码、地图、预览和评分同步 Windows。下文较早的失败或短链路记录是历史诊断，不代表此新成果链尚未通过。

### RViz 调试

日常操作使用网页，RViz 只保留原生地图和调试图层。需要初始/结果箭头、修正线、候选位姿、关键帧、质量轨迹和配准点云时运行：

```bash
NAV_CAR_RVIZ_DEBUG=1 ./vehicle map
NAV_CAR_RVIZ_DEBUG=1 ./vehicle nav
```

电机零 duty 为两端拉低抱闸；只有显式请求才进入两端拉高悬空：

```bash
ros2 service call /vehicle/coast std_srvs/srv/SetBool "data: true"   # 悬空
ros2 service call /vehicle/coast std_srvs/srv/SetBool "data: false"  # 恢复抱闸
```

## 2. 仿真建图、保存、加载与导航

默认地图基名为 `maps/campus`，输出：

- `maps/campus.pcd`：NDT 点云地图。
- `maps/campus.yaml` 和 `maps/campus.pgm`：Nav2 栅格地图。

### 建图

```bash
./vehicle map
```

网页中解锁手动驾驶，使用方向按钮或 WASD / 方向键，松开即抱闸。使用其他地图名：

```bash
./vehicle map --map maps/library
```

建图按平移 1.0 m 或旋转 0.35 rad 插入关键帧；配准未收敛、修正量异常或显式质量门限不满足时不会插入。建图每 5 秒由独立工作线程自动保存，重复请求会合并，NDT 回调不再同步写磁盘。PCD/PGM/YAML 分别原子替换，但不是跨文件整体事务。需要立即保存时，在另一个终端执行：

```bash
./vehicle save
# 原生环境：./vehicle --native save
```

### 加载地图并初始化

```bash
./vehicle localize
```

系统不会根据 Gazebo 出生点自动设置定位。请在网页点击 **初始位姿**，在地图上按下并拖动，给出粗位姿。Core NDT 随后进行 TPE 粒子搜索，默认 200 粒子（航向搜索覆盖全圆），并经过连续 3 帧验证后才进入 `healthy`；Nav2 在此之前不激活。EKF 等待首个可信 NDT 对齐后才建立全局 map TF，粗输入不直接作可靠测量。`initializing/degraded/lost/relocalizing` 会显示在页面顶部，丢失后在最后可信位姿附近限频重定位，也可以重新设置粗位姿。此模式不启动 Nav2，仍可手开。当前默认初始化实测约 40–45 秒墙钟时间，不是快速初始化；初始化期间保持车辆停稳。

### 导航

关闭 `localize`，然后运行：

```bash
./vehicle nav
```

先用网页 **初始位姿** 完成初始化。Nav2 等待定位连续验证为 `healthy` 后自动激活，再使用 **单目标** 或 **路径点** 设置目标。单目标通过 `/web/goal_pose` 调用 `NavigateToPose`，网页显示剩余距离及到达、取消、失败结果；初始化未完成或已有活动目标时拒绝重复提交。默认线速度指令为 0.35 m/s，终点位置/航向容差为 0.25 m / 0.15 rad。定位 `lost` 时会取消活动目标并发布抱闸指令，恢复定位后不会自动继续旧目标。其他地图保持基名一致：

```bash
./vehicle localize --map maps/library
./vehicle nav --map maps/library
```

## 3. 仿真油门前馈标定

标定采用 **「悬空手推粗建局部图 → 锁图清零 → 自动标定」** 流程（无轮速计、局部图仅驻留内存不落盘）。使用 NDT 后轴位姿的车体前向位移导数，并结合按测量时间积分、去静态零偏的 IMU 加速度与陀螺仪；仿真默认补偿 IMU 前置 0.15 m 的向心加速度。固定跑道投影只用于安全边界，不用于转向时的车体速度。默认采集 24 个占空比点（线速度 `±0.1, ±0.2, ±0.4, ±0.6, ±0.8, ±1.0` 共 12 点；角速度 `±0.15, ±0.25, ±0.4, ±0.5, ±0.65, ±1.0` 共 12 点；加 `--full-grid` 可切回 40 点）。每步至少 10 个独立 LiDAR/IMU 测量，必要时稳态窗最多额外延长 3 秒，不重复旧位姿凑数。

输出 version 3：保留 `curve`、`angular_curve`，新增 `wheel_curves.left/right`。左右等效轮周速度由传感器估计的 `vx ± track*wz/2` 与实际左右 duty 配对，轮距默认 0.30 m；左右曲线只用无抱闸的直线激励拟合，不将转向滑移工况混入。角速度曲线保留实际电机 MIXED/制动行为，样本记录各侧制动比例。这是简化的等效开环模型，不是编码器轮速或独立滑移参数辨识。`exit_on_done:=false` 可让工作流继续显示完成/失败状态；CLI 默认完成后退出。

### 安全前提

- 仿真标定固定在南侧外环直路 `(24,3)` 朝 +X，避开中央喷泉；实机选择等效空旷直路。
- 启动标定后电机自动切入 `COAST`（H 桥两端拉高悬空），不会立即给油门：
  - **实机**：沿标定直道往前手推数米再拉回起点摆正车头，确认网页上轨迹方向正确、定位 `healthy` 且关键帧 ≥ 2，人员退开跑道后点击网页 **「锁定局部图并标定」**（或在终端按回车）。
  - **仿真**：可在网页点击 **「仿真往返手推」** 自动完成前后手推，或按住面板手推按钮 / 方向键模拟手推，也可加 `--auto` 一键自动手推并开跑。手推使用带加速度限制的运动学速度指令，仅在 `COAST` 且急停未锁存时允许；松手渐停，急停立即撤销旁路，停止后移除 Gazebo 速度命令组件，恢复电机动力学，不使用真值反馈控力。
- 点击开始后，系统自动恢复 `BRAKE` 抱闸、调用 `/ndt/freeze_map` 锁定内存局部图（标定期间不再插入畸变关键帧），并以当前停稳姿态重新锁定跑道零点 `yaw0`。
- 线速度阶段检查单段位移、横向偏差及起点后退余量；角速度阶段不再误用直线横向限制。
- 标定驱动期间，`/scan_left`、`/scan_right` 独立检查障碍，按固定距离、反应时间和当前制动距离提前抱闸；激光超时或定位丢失也会立即抱闸。两路单线只覆盖前向，后退仍需空旷后方和独立急停。
- 网页「手推与标定」卡片及 RViz 的 `Calibration Status` 实时显示当前阶段、关键帧数、已推距离和最近障碍距离。
- 实机首次上电仍建议先腾空驱动轮核对正反转与抱闸，并准备独立硬件急停。

### 执行

```bash
# 交互式：启动后手推（或网页点“仿真往返手推”），再点“锁定局部图并标定”或按回车
./vehicle calibrate --output calibration/drive.json --space 20.0

# 仿真全自动：自动仿真往返手推建局部图 -> 锁图 -> 完成标定
./vehicle calibrate --auto --output calibration/drive.json --space 20.0
```

`--space` 是线速度阶段单段最大位移，不是整个标定场地大小；角速度阶段原地转向。默认输出 `calibration/drive.json`，后续 `map`、`localize` 和 `nav` 自动加载，也可显式指定：

```bash
./vehicle nav --calibration calibration/drive.json
```

`curve` 提供线速度前馈，`angular_curve` 提供角速度前馈，IMU 横摆反馈保留；`/pwm` 仍是直接占空比控制。零油门对应 H 桥两端拉低抱闸，换向时先制动再允许反向；显式 `/vehicle/coast` 请求对应两端拉高悬空。`/vehicle/motor_state` 发布 `DRIVE/BRAKE/COAST/MIXED`，`/brake/left` 和 `/brake/right` 保留兼容抱闸状态。此前空载速度 6.0 m/s 的电机配置曾完成全部 40 个采样点：正反向满档线速度约 +3.765/-3.684 m/s，最大角速度约 3.225 rad/s；该历史曲线位于 `log/calibration_test/drive.json`，不会自动覆盖用户曲线。当前电机已恢复为空载 1.6 m/s，与该测试曲线不匹配。

**现有曲线必须匹配当前电机和载荷。** 默认 `calibration/drive.json` 对应恢复后的低速电机配置；实机仍需重新标定。

## 4. 命令速查

| 命令 | 用途 |
| --- | --- |
| `./vehicle --docker image` | 构建历史可选 Docker 镜像 |
| `./vehicle build` | 编译 ROS 工作空间 |
| `./vehicle shell` | 打开开发 shell |
| `./vehicle map [--map BASE]` | 手开建图 |
| `./vehicle save` | 立即保存当前地图 |
| `./vehicle localize [--map BASE]` | 加载地图，仅定位 |
| `./vehicle nav [--map BASE]` | 加载地图并启动 Nav2 |
| `./vehicle calibrate [--output FILE] [--space M]` | 自动标定前馈 |
| `./vehicle web [--port PORT]` | 启动局域网网页控制台 |
| `./vehicle test-mapping` | 运动学跑完整校园并评估 LiDAR 建图 |
| `./vehicle help` | 查看帮助 |

所有子命令支持 `--help`。`BASE` 不带扩展名，例如 `maps/library` 同时对应 `maps/library.pcd` 和 `maps/library.yaml`。

### 分阶段性能采集

在 WSL 实际项目根目录、已加载 ROS 与 `install/setup.bash` 的终端执行：

```bash
ROS_DOMAIN_ID=61 GZ_PARTITION=nav-car-performance \
GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA \
LIBGL_ALWAYS_SOFTWARE=0 \
GZ_SIM_SYSTEM_PLUGIN_PATH="$PWD/install/nav_car_gazebo/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}" \
python3 scripts/performance_capture.py --seconds 20
```

输出为 `log/performance/<时间>/`，包含分阶段 JSON、进程/线程 CPU、同时间戳消息接收差、算法内部耗时和诊断 bag。使用后轴地图 `log/mapping_runs/rear-axle-20261117/campus`，独立 ROS 域 61、Gazebo partition、HTTP 8082 与 rosbridge 9093，不连接实机。每阶段预热 4 秒后采样；导航阶段临时设为 0.7 m/s，采样结束后取消未完成的目标，不修改默认巡航参数。该采集不是完整导航到达验收。

CPU 100% 代表一个逻辑核；消息接收差包含调度/传输，不是纯算法时间，不能逐项相加。实时倍率由 Gazebo 仿真/实际时间增量计算；采集器和 bag 的 CPU 单独记录。网页测量使用 WebSocket 客户端，不包含浏览器 Canvas 绘制开销。

2026-11-17 采集中 Gazebo GUI 在 NVIDIA/WSL D3D12 驱动栈崩溃，默认与 `xcb` 路径均失败，不能将退出后的样本当作正常 GUI 开销。`--skip-gui` 可显式补测无 GUI 的后端、网页和导航；此时结果标记 `gui_measured: false`。`NAV_CAR_PROFILE_BASELINE=<目录>` 可复用已通过的物理/传感器基线；`--resume-backend <目录>` 复用阶段 03–06 的已保存数据，但仍重新启动并初始化后端。复用条目保存原目录，跨轮比较仅作定位线索。

## 5. 校园与比例

唯一世界是 `src/nav_car_gazebo/worlds/campus.sdf`，约 **48 m × 40 m**：

- 出生点 `(24, 6)`，朝 +Y，两侧均有建筑；围墙外也有建筑提供激光地标。
- 主道路宽 3.2–3.6 m，建筑面宽 10 m、进深 8 m，层高约 2.5–3 m。
- 载具约 0.54 m 长、0.40 m 宽；电机空载速度为 1.6 m/s，满档实测约 1.4 m/s。
- 道路和广场采用同一标高的非重叠铺装，斑马线仅为 0.6 mm 视觉薄层。
- Gazebo 和 RViz 常规启动默认使用可自由调整的俯视视角；开启 GUI 的自动建图测试会跟随载具。Gazebo 服务端先启动，创建小车成功后再连接 GUI，避免本机 GUI 漏显示动态生成的车辆。

世界坐标不是地图坐标：从默认出生点开始建图时，首帧地图位姿为 `(0,0,0)`。此时 `x_map = y_world - 6`、`y_map = 24 - x_world`、`yaw_map = yaw_world - π/2`。网页或 RViz 的初始位姿必须使用地图坐标。

## 6. 定位与点云管线

坐标系：`map -> odom -> base_footprint -> base_link`。`base_footprint` 原点为驱动后轴中点的地面投影，`base_link` 与其水平位置相同、高 0.13 m；三个仿真雷达使用翻转后装配的光心外参。IMU 与 GNSS 的水平位置沿用 x=+0.15 m。Nav2 footprint 和点云自车过滤采用轮椅外廓。出生位姿与 Gazebo 模型真值现在指后轴参考点。实机外参须实际测量，仿真改动不自动覆盖并行硬件会话的配置。默认由 `nav_car_localization/core_ekf_node` 独占发布 `odom -> base_footprint` 和 `map -> odom`，NDT 不再发布同名 TF。局部滤波只融合 IMU 横摆率和可选标定开环线速度，保持 odom 连续；全局滤波另外融合 NDT 位姿及可选 GNSS 位置。关闭整个 `use_odometry` 时才由 NDT 发布其原有直接定位 TF，并同时关闭 EKF 预测。

### Autoware Core 算法与启动配置

上游源码固定于 `src/third_party/autoware_core`，提交 `9799c6da7cdf4cb0bd9d9766e62acb406fd2f73c`。使用未修改的 Core multigrid CPU NDT、TPE 初始搜索和延迟 EKF 数学源码，保留上游许可证。不是移植完整 Autoware ROS 节点：动态地图、服务接口、三维高度滤波等没有引入；本项目提供二维 ROS 观测适配器。

- 定位 NDT 使用官方 DIRECT7、分辨率 2.0 m、epsilon 0.01、step 0.1、最多 30 次迭代；TPE 为 200 粒子 / 100 启动试验。默认采用 NVTL > 2.3 门限；TP > 3.0 是可选评分方式，两者不是同一数值。迭代有效性不冒充 PCL 收敛标志。
- 正常 NDT 位姿使用上游固定协方差；粗位置不作为可靠 EKF 测量。NDT 使用 `/ekf/odom` 按 LiDAR 时间插值预测，最多外推 0.2 秒；预测过期报 degraded，不重复叠加旧速度外推。
- EKF 复用六状态模型 `[x,y,yaw,yaw_bias,vx,wz]`；默认 50 Hz / 50 步历史、pose 平滑 5 步 / twist 2 步、门限 49.5 / 46.1、过程噪声 0.005 / 10 / 5。IMU 只观测 wz，开环只观测 vx，GNSS 只观测 x/y，不给缺失维度填假零。
- 启动时选择 `ekf_imu`、`ekf_ndt`、`ekf_gnss`、`ekf_open_loop`；没有动态切换。仿真定位默认开启前三者，有标定文件时开启开环。建图默认关闭 GNSS，有标定文件时默认开启开环；未提供标定文件则关闭开环。标定模式强制关闭开环，即使传入 true 也不启动开环节点，避免循环标定。
- 开环速度来自实际左右 duty、抱闸/悬空状态和所选标定文件的前后向曲线，绝不读取 `/joint_states` 或 Gazebo 真值。version 3 分别使用 `wheel_curves.left/right`；旧 version 2 文件兼容共用线速度曲线。响应时间 0.20 s 仍为简化经验值，未完成动态响应和转向滑移辨识。悬空和过期 PWM 不发布速度测量。新标定验收结果保存在独立会话，尚未覆盖旧默认 `calibration/drive.json`。
- GNSS 无 fix、尚未初始化或地图原点未配置时拒绝融合；未知协方差使用 2 m 标准差回退，IMU 未知角速度协方差回退 0.03 rad/s。仿真 `core_ekf_sim.yaml` 配置当前校园 ENU 与 map 变换；实机必须另配 GNSS 地图原点、天线外参，不能沿用仿真原点。

需要显式选择观测源时直接使用 launch（`vehicle` 简化命令目前不透传这些参数）：

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch nav_car_bringup bringup.launch.py \
  mode:=localization use_nav:=true use_octomap:=false \
  map_path:=$PWD/log/mapping_runs/visual-final-20261116/campus.pcd \
  grid_path:=$PWD/log/mapping_runs/visual-final-20261116/campus \
  grid_yaml:=$PWD/log/mapping_runs/visual-final-20261116/campus.yaml \
  calibration:=$PWD/calibration/drive.json \
  ekf_imu:=true ekf_ndt:=true ekf_gnss:=true ekf_open_loop:=true
```

算法配置在 `src/nav_car_bringup/config/core_ndt.yaml`、`core_ekf.yaml`，仿真 GNSS 原点覆盖在 `core_ekf_sim.yaml`。建图继续使用原 koide3 `ndt_omp`，不是改用 Core 建图。

| 阶段 | 处理 |
| --- | --- |
| 原始输入 | 16 线点云 10 Hz，另有左右两路单线激光 |
| 预处理 | TF 到 `base_link`、非有限点剔除、自身 CropBox；各模式统一 0.45–30 m / 0.10 m 体素；已通过静态低障碍保存测试，以及中心花坛动力学环路建图和关联新图导航验收；不代表全校园覆盖 |
| NDT | 按测量时间戳预测；原算法建图分辨率 1.0 m，Core 在线定位 2.0 m，局部标定 0.75 m，局部目标半径 40 m；定位配准源额外降采样至 0.20 m，点云队列只保留最新一帧，默认 4 线程 |
| 地图 | 保存时按 0.10 m 体素降采样；栅格分辨率 0.05 m，点云地图保留地面。`base_link` z=0.02–1.40 m、12 m 内端点标障碍，仅 z=0.02–0.25 m 的射线用于二维清空，已占用单元不被射线擦除 |
| Nav2 障碍切片 | `base_link` 高度 -0.07–0.25 m，距离 0.28–20 m |
| 近处避障 | `/scan_left`、`/scan_right`、`/scan_nav` 接入局部代价地图和 collision monitor |
| 可视化 | 固定状态面板、速度 overlay、NDT 初始/结果与候选位姿、协方差、关键帧、质量轨迹、配准点云和标定状态 |

点云诊断包含各阶段点数、丢弃比例、数据年龄、耗时和逐点时间字段。当前未启用运动去畸变：还缺少可信的逐点时间及独立平移速度输入，诊断会明确显示 `deskew_status`，不把整帧 TF 当作 de-skew。

主要话题：

| 话题 | 用途 |
| --- | --- |
| `/imu/data` | IMU 横摆率观测与标定数据 |
| `/gnss/fix` | 可选 GNSS 位置观测，不是速度 |
| `/open_loop/twist` | 标定 duty 推算的 vx，不是真实轮速 |
| `/odom` | Core 局部 EKF 输出，保持 odom 连续 |
| `/ekf/odom`、`/ekf/pose_with_covariance` | Core 全局 EKF 输出与 NDT 预测输入 |
| `/ekf/twist_with_covariance` | Core 融合速度输出 |
| `/initialpose` | 网页或 RViz 粗初始位姿 |
| `/lidar_16/points` | 原始 16 线点云 |
| `/lidar_16/filtered_points` | 预处理点云 |
| `/scan_nav` | Nav2 二维障碍切片 |
| `/ndt_map` | NDT 点云地图 |
| `/ndt/pose_with_covariance` | Core 定位为固定协方差的可信位姿；粗输入为大协方差 |
| `/ndt/transform_probability` | 配准 TP 显示值 |
| `/ndt/nearest_voxel_transformation_likelihood` | Core NVTL，默认质量门限使用此值 |
| `/ndt/trajectory` | NDT 实际轨迹 |
| `/ndt/health` | waiting、initializing、healthy、degraded、lost |
| `/diagnostics` | 点云、NDT 质量/耗时及 EKF 观测接收/拒绝统计 |
| `/map` | 建图投影或加载的栅格地图 |
| `/pwm` | 直接占空比与差速手操 |
| `/cmd_vel` | 速度指令，经前馈转换为占空比 |
| `/duty/left`、`/duty/right` | 左右轮最终占空比 |

## 7. 自动化验收

```bash
./vehicle test-mapping
```

测试旁路电机，以 4 m/s 沿外环和喷泉环线行驶约 215 m，使用实际 Gazebo IMU 和局部 EKF，不注入假 IMU 或 odom TF。Gazebo 实际姿态只用于路线驾驶和按时间戳评分，不进入定位算法。

默认无 GUI；报告保存到 `log/mapping_test.json`，地图保存到 `log/mapping_test/campus.*`。指定独立输出目录可保护已有测试地图，并开启 GUI 跟随小车：

```bash
NAV_CAR_GAZEBO_GUI=true \
NAV_CAR_MAPPING_OUTPUT=log/mapping_runs/visual-final-20261116 \
./run-transfer.sh test-mapping
```

GUI 在模型创建成功后启动，测试会检查渲染场景中确实存在 `nav_car` 跟随目标，不仅检查服务返回成功。上述命令使用运动学旁路，不是 PWM 电机或 Nav2 自动导航验收。重复运行同一输出目录会更新其中的地图与报告。

门限为位置 RMS ≤0.60 m、最大误差 ≤1.50 m、航向误差 ≤0.35 rad。原设备历史回归返回 0：214.69 m、1504 个样本、无缺失，位置 RMS 0.194 m、最大 0.353 m、最大航向误差约 0.66°。

主流程回归还覆盖了电机三态、旋转关键帧、异步自动保存与另一终端手动 `save`、正确及带偏差的多候选初始化，以及 `nav` 激活后执行一个真实 `NavigateToPose` 目标；目标返回 `STATUS_SUCCEEDED (4)`。这不代表全部路线、避障场景、自动失定位恢复或实机已验收。

纯 LiDAR 对照测试会关闭 odom 和 IMU 预测，从空白地图开始：

```bash
bash scripts/run_lidar_mapping_test.sh
```

其报告位于 `log/lidar_mapping_test.json`。最新对照返回 0：214.90 m、1508 个样本、无缺失，位置 RMS 0.220 m、最大 0.428 m。建图 TP 默认只作显示，在线定位仍使用独立质量门限。这些结果只覆盖当前仿真环境和路线，不代替真实电机、在线导航或实机验收。

### 网页导航 E2E 与 bag 评分

使用已完成的高密度地图，保持真实速度指令 → 电机前馈 → duty → Gazebo 的链路，不使用建图测试的运动学旁路。在 WSL 项目目录启动：

```bash
./run-transfer.sh nav --map log/mapping_runs/visual-final-20261116/campus
# 另一个 WSL 终端，RUN 必须是不存在的新目录名
cd ~/nav-car-sim
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=42
RUN=log/navigation_e2e/my-web-run
python3 scripts/navigation_e2e.py "$RUN" --duration 600
```

录制期间在网页地图坐标中设置粗初始位姿，例如 `(-0.47,-0.43,0.20 rad)`，等待 `healthy`；设置直行目标 `(5.88,0.08,0)`，到达后再设置转弯目标 `(8.05,-4.85,-π/2)`。这些坐标仅适用于上述出生点和地图。点击决定位置，拖动决定朝向；目标选择可通行道路，不选建筑内。录制器只观察网页输入，不代发目标。两个目标完成后可用 Ctrl+C 正常结束录制，再在同一终端评分：

```bash
python3 scripts/analyze_navigation_bag.py "$RUN"
ros2 bag info "$RUN/bag"
```

MCAP 包含初始位姿、网页目标/结果、LiDAR、IMU、GNSS、标定开环速度、Core EKF 输出、TF、NDT TP/NVTL 及配准诊断、规划/速度指令、电机 duty/抱闸和独立 Gazebo 真值。真值 `/e2e/ground_truth` 仅用于离线评分，绝不输入定位或导航。没有发布的可选话题可以为零，例如本流程不使用直接 `/pwm` 手操。

`analysis.json` 和 `localization_errors.json` 给出初始化耗时、测量时间的 NDT/EKF 定位误差、因果最近 TF 的误差、配准延迟、失定位、实测速度、每个动作 UUID 的终点误差和途中停顿。评分器保留第一次终态，避免续录的历史 action 状态覆盖真实到达时间。完整验收要求：网页初始输入和目标存在、所有目标成功、真值终点误差 ≤0.40 m / 0.15 rad、NDT RMS ≤0.25 m / 最大 ≤0.60 m、TF P95 ≤0.25 m / 最大 ≤0.60 m、无健康话题或诊断中的 `lost`。途中无故停顿上限为 0.75 仿真秒：忽略目标提交首秒、距终点 0.8 m 内减速和主动转向，不把正常转弯判为停车。EKF 误差另外报告，不替代 NDT/TF 门限。

仅续录而没有初始输入的 bag 不能单独作为完整 E2E 通过。同一仿真时钟下的延续录制可以联合评分，评分结果明确列出输入目录及录制间隙，不插值跨越间隙、不代表未录制期间已验证：

```bash
python3 scripts/analyze_navigation_bag.py log/navigation_e2e/core-migration-4 \
  --append log/navigation_e2e/core-migration-5
```

### Core 迁移实测（2026-11-17）

上述两段录制联合评分为 `passed: true`，报告在 `core-migration-4/analysis.json`。网页粗初始 `(1.753,0.240,0.201 rad)`，约 1.77 m / 11.5° 偏差，26.879 仿真秒后 healthy；该次 TPE 墙钟耗时 45.159 秒。直行目标 `(4.733,0.010,0)`、转弯目标 `(6.910,-4.803,-π/2)` 均成功，分别耗时 11.811 / 16.056 仿真秒，真实终点误差 0.0574 m / 0.0546 rad、0.1834 m / 0.1286 rad。

NDT RMS 0.1045 m / 最大 0.1285 m，EKF RMS 0.1123 m / 最大 0.2812 m，TF P95 0.1648 m / 最大 0.2860 m；无 lost、无异常停车。转弯曾有短暂 degraded 后恢复，不能称全程零降级。两段录制之间有 22.555 仿真秒间隙。Core 日常配准墙钟中位 37.0 ms / P95 70.8 ms，**该统计不包含 TPE 搜索耗时**；与旧实现不是严格同负载基准测试，不声称 CUDA 加速。

**尚未全部验收**：负载复验 `core-migration-clean-6/analysis.json` 的直行虽到达，TF P95 0.300 m 超过 0.25 m，报告为 false；该 bag 在第二目标前已结束，不能声称录到两段。建图并行复验 `core-ekf-regression-20261117.json` RMS 2.656 m / 最大 8.218 m，独占 Gazebo 复验 `core-ekf-isolated-20261117.json` 仍为 RMS 11.730 m / 最大 16.301 m，均未通过。出现重复建筑方向的平移错配，但根因尚未确认，不能仅归因于双仿真负载；纯 LiDAR 对照 `core-pure-lidar-20261117.json` 已通过完整 214.909 m 路线：1327 样本、无缺失，RMS 0.2021 m / 最大 0.3996 m。该对照关闭整个 odom/EKF，启动与渲染条件也不完全相同，下一步仍需同条件核对 odom/IMU 预测及 TF 时间接线，不能直接认定 EKF 数学算法有错。失败地图只供诊断，不应加载用于导航。标准建图门限不变。

其他局限：默认 TPE 200 粒子初始化明显慢；实际巡航中位 0.4394 m/s，比 0.35 m/s 指令高约 25.5%，本轮没有重做默认标定。开环观测是近似模型，不是真实轮速。实机 GNSS 原点/外参、长时间稳定性、动态障碍、自动失定位恢复、逐点去畸变和完整实机导航均未验收。原高质量地图及默认标定没有覆盖。

迁移时已修正 Gazebo 的 `/world/campus/clock` 桥接，避免多仿真实例下全局 clock 不发布导致 ROS 时间停在零；GNSS 水平噪声按 Gazebo 8 实际经纬度单位设置为 0.000018 度，而不是 2 度。必须隔离 ROS_DOMAIN_ID 和 GZ_PARTITION，不与实机源混用。最新标准 Release 构建通过 7 包；标定模式显式开启开环仍被强制禁用，正式桥接时钟/IMU 自启动实测通过。

### 无 NDT 短程轴向检查（2026-11-17）

`log/ekf_truth/axis-check-20261117-2/bag` 已完成静止、前进、制动、倒车、左右转和停稳，MCAP 共 71687 条消息、33.279 仿真秒。启用真实 PWM 电机链、IMU、GNSS 和标定开环速度，不启动 NDT 或 Nav2。通过测试专用 `/test/reference_initial_pose` **只注入一次**可靠真值初始位姿；随后真值 `/test/ground_truth` 仅用于离线对照。诊断里的 `ndt.accepted=1` 是这次初始化，不是持续 NDT 观测。

在 WSL 项目根目录加载 ROS 和 install 环境后复现（输出目录必须不存在）：

```bash
export ROS_DOMAIN_ID=46 GZ_PARTITION=nav-car-ekf-axis-test
export GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA LIBGL_ALWAYS_SOFTWARE=0
export GZ_SIM_SYSTEM_PLUGIN_PATH="$PWD/install/nav_car_gazebo/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
python3 scripts/ekf_axis_capture.py log/ekf_truth/axis-new
python3 scripts/analyze_ekf_axes.py log/ekf_truth/axis-new
```

本次分析在同目录 `analysis.json`：稳态前进真值中位 +0.4291 m/s，开环 +0.3328；倒车真值 -0.4292 m/s，开环 -0.4540。左右转真值中位 +1.0443 / -1.0473 rad/s，IMU +1.0443 / -1.0452，未见陀螺仪轴向、正负号或度/弧度错误。IMU wz 全程对照 RMS 0.00854 rad/s；局部 EKF 航向 RMS 0.00452 rad。GNSS 34 帧均有 fix，ENU 转 map 后位置 RMS 2.721 m；全局 EKF 位置 RMS 0.610 m / 最大 1.004 m、航向 RMS 0.02265 rad。这里只做基本接线检查，不作为精度、长期稳定性或导航通过记录；短路线和 GNSS 米级噪声也不能排除细小外参误差。

**该历史录制发现的问题**：当时标定默认 `imu_accel_sign=-1`，与仿真前向 x 加速度不匹配；左右共用非对称旧曲线，等幅反向 PWM 时开环约 -0.0606 m/s；车体中心比驱动后轴前移 0.15 m，转向时中心实测侧向速度约 `0.15*wz`，与零侧向速度 EKF 模型参考点不一致。这段录制本身没有改曲线或运动学，不作为修复后验收。后续已把参考点改为后轴、标定加速度符号改为 +1，并将标定速度计算改为直接 NDT 位姿及其测量时间戳；还修正 `run_calibration.sh` 缺少 `use_sim_time=true` 导致用墙钟计量仿真速度的问题。实机电机未启动。

### 后轴参考点、重新标定与建图复验（2026-11-17）

后轴坐标与传感器外参已按第 6 节统一；没有改变轮距、轴距、车体尺寸或传感器相对车体的物理安装位置。标定加速度符号改为 +1；直接订阅 `/ndt/pose_with_covariance`，只在新的测量时间戳到来时更新速度估计，避免读取融合 TF 和重复旧位姿。仿真标定节点显式开启 `use_sim_time=true`。这次找到的墙钟/仿真时钟混用会使原标定速度受实时因子影响，旧曲线不作为准确基准。

正常「手推建图→锁图→标定」流程已完成默认 24 点，无真值输入、无开环反馈，结果为 `log/calibration_runs/rear-axle-20261117-4/drive.json`，已更新默认 `calibration/drive.json`；旧默认保存在同目录 `previous-default-drive.json`。标定过程 bag 为 `capture/bag`（约 286.6 MiB）。未做左右轮独立辨识或完整动态响应标定。

无 NDT 短程复验为 `log/ekf_truth/rear-axle-20261117/bag` 和同目录 `analysis.json`：真值只初始化一次，之后只评分。前进稳态真值/开环中位 +0.42915/+0.41801 m/s（约 -2.6%），倒车 -0.42915/-0.42379（幅值约 -1.25%）。左右转后轴 vy RMS 约 0.00007 m/s，原来的 0.15*wz 参考点偏差已消除；实际转向仍有约 +0.06 m/s 纵向滑移，简化开环模型没有描述它，不当作精确轮速。局部 EKF 位置 RMS 0.1027 m / 航向 RMS 0.00390 rad；全局位置 RMS 0.1146 m / 最大 0.2700 m、航向 RMS 0.00911 rad。GNSS 33 帧有效，按静态外参补偿 0.15 m 杆臂后位置 RMS 2.505 m。这只是短程接线和输入验证，不是长期定位验收。

完整建图通过现有门限，未降低阈值：`log/mapping_runs/rear-axle-20261117.json`，13 段 / 217.632 m / 1316 个有效样本 / 0 缺失，位置 RMS 0.21687 m / 最大 0.39384 m、最大航向 0.01543 rad，`passed: true`。本次启用局部 Core EKF/IMU 与 NDT，未注入位姿或 IMU 真值；仍为标准 **4 m/s 运动学旁路建图**，不是 PWM 导航验收。旁路转向的实测后轴 vy/w 中位约 4.3e-9 m，参考点处理一致。NDT 建图仍为原 koide3 实现，NVIDIA 用于渲染，不声称 CUDA NDT。

地图基名 `log/mapping_runs/rear-axle-20261117/campus`：PCD 180749 点，栅格 1009×1196、0.05 m 分辨率，预览 `map-preview.png`；bag 位于 `capture/bag`（约 171.0 MiB）。原默认地图和旧高质量地图保持不变。复现：

```bash
export ROS_DOMAIN_ID=48 GZ_PARTITION=nav-car-rear-axle-mapping
export GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA LIBGL_ALWAYS_SOFTWARE=0
NAV_CAR_MAPPING_OUTPUT=log/mapping_runs/rear-axle-new ./vehicle test-mapping
./vehicle nav --map log/mapping_runs/rear-axle-20261117/campus
```

最后一行是使用新图的启动方式，本轮没有重新验收网页初始化或导航。实机外参、实机标定、长期稳定性和动态障碍仍未验收；并行实机进程和配置没有改动。最终标准构建 7 包通过，短程脚本与配置语法通过。

### 新三阶段流程：运动学手推与动力学切换验收（2026-11-17）

`scripts/hand_push_e2e.py` 从空局部图启动，按仿真时钟执行手推往返、左右转、松手、锁图、急停拒绝旁路命令、恢复 PWM 动力学和制动。真值只通过 `/workflow/ground_truth` 录制及离线评分，不初始化定位、不参与估计。运行需要 `ROS_DOMAIN_ID=64`、`GZ_PARTITION=nav-car-hand-push-e2e`，先 source ROS/工作区并设置上述 NVIDIA 渲染环境，然后执行 `python3 scripts/hand_push_e2e.py`。

录制与结果位于 `log/workflow_e2e/hand-push-20261117-215832/`，包括 `bag/`、`events.json` 和 `result.json`。运行阶段检查通过：手推前后速度 ±0.44987 m/s，转向约 ±0.29794 rad/s 且 IMU 一致；生成 16 个关键帧，锁图后不再增长；切回 PWM 0.35 后实测 0.50068 m/s。312 对同时间戳 NDT/真值位置 RMS 0.07203 m、最大 0.11197 m。修复了松手后残留 Gazebo 速度命令组件使动力学被持续约束的问题。

这是标定入口的短程传感器/切换验收，不是完整三模块或网页验收，也没有完成新的左右轮标定。Gazebo 在测试结束收到 SIGINT 后仍出现渲染栈段错误，电机 Python 节点退出也有中断异常；运行数据与 bag 已正常获取，但关闭过程稳定性尚未通过。

### 新三阶段流程：传感器标定与左右开环模型验收（2026-11-17）

`scripts/wheel_calibration_e2e.py` 在独立空地图会话中完成运动学往返手推、确认抱闸/锁图服务、IMU 静态零偏、默认 24 个动力学采样点，再加载本次新标定验证开环。要求 `ROS_DOMAIN_ID=65`、`GZ_PARTITION=nav-car-wheel-calibration-e2e`，source ROS/工作区并设置上述 NVIDIA 渲染环境后执行 `python3 scripts/wheel_calibration_e2e.py`。标定阶段没有任何开环输出；真值只录 bag 和离线评分。关闭服务确认超时、IMU 无数据/时间间隙和稳态有效测量不足均停止标定。

`log/workflow_e2e/wheel-calibration-20261117-222413/` 保存 `drive.json`、`result.json`、`events.json` 和约 152 MiB 的 `bag/`。运行阶段验收通过：手推累计 11.05 m、锁图 25 个关键帧；24 点每步 11–15 个独立测量。与真值同时间窗比较，最大车体速度误差 0.03124 m/s、最大角速度误差 0.01498 rad/s；直线满档估计约 +1.429/-1.424 m/s。加载左右新曲线后，未用于拟合的 PWM ±0.35 工况真值约 ±0.5012 m/s，开环误差 -0.00438/+0.00656 m/s。

这次仿真左右电机本身对称，不能据此声称已辨识实际左右硬件差异；独立曲线选择另经不对称输入检查。90° 车头方向的车体速度计算、version 2 兼容和错误符号拒绝也已检查。当前默认旧标定未覆盖，后续三模块使用新会话成果。网页模块、动力学整图和新图 Nav2 仍待联合验收。另有偶发冷启动 DDS 能发现话题但收不到时钟/位姿的问题，根因未确认；Gazebo 退出偶有挂起，本次只强制清理了本测试遗留的子进程，关闭稳定性尚未通过。

### 新工作流网页完整标定验收（2026-11-17）

`log/workflow_runs/20261117-233431-calibration-c27c3f/` 是采用本机 SHM 后从网页启动的全新空地图会话：网页点击「仿真往返手推」累计 11.0 m，再点击「锁定局部图并标定」，完成默认 24 个动力学采样点，锁定后始终为 24 个关键帧，输出独立 version 3 左右曲线。网页实际显示已完成及左右模型摘要；停止后曲线仍可选择，不覆盖旧默认标定。`bag/` 约 294.8 MiB。

`calibration_analysis.json` 为 true：每步至少 10 个独立测量；标定期间 `/open_loop/twist` 为零，未形成反馈循环。独立真值仅旁观录包及离线评分，1967 对 NDT/真值位置 RMS 0.07785 m、最大 0.11779 m；24 点最大车体速度误差 0.04010 m/s、最大横摆率误差 0.00604 rad/s，均满足既有 0.10 m/s / 0.12 rad/s 标定门限。标定、仿真、bag 和网页 supervisor 关闭均未强制终止。第一阶段完整通过；本次曲线的未采样 PWM 和动力学建图复验见下一节，关联新图导航也已通过，见第 1 节三模块 E2E 记录。

离线重新评分：source ROS/install 后执行 `python3 scripts/analyze_workflow_calibration.py log/workflow_runs/20261117-233431-calibration-c27c3f`。需要给下一次测试独立录真值时，显式设置 `ROS_DOMAIN_ID=67 GZ_PARTITION=nav-car-workflow-test FASTDDS_BUILTIN_TRANSPORTS=SHM` 并在工作流会话已启动后运行 `python3 scripts/workflow_reference_capture.py <会话目录>`；该工具只观察 Gazebo，不发送初始化或驾驶命令，结束测试时先用 SIGTERM 正常停此旁观录制器，再停止工作流刷新 bag。普通网页启动不会自动启用真值。

### 同次标定的网页动力学花坛环路建图验收（2026-11-18）

`log/workflow_runs/20261117-234627-mapping-250b61/` 从网页「2 建图」加载上节同次 `drive.json`，从空地图开始。使用网页按钮动力学手操，先完成 PWM ±0.35 前后直行，再沿南侧接近路、花坛西侧、北侧、东侧及南侧闭合环路，累计 52.644 m。转向/停靠根据 NDT 位姿观察，没有用真值驾驶或运动学旁路；`/vehicle/hand_push_enabled` 全程 false。最后实际点击「停车并保存地图」，确认急停锁存和 PCD/PGM/YAML 保存。所有进程组正常关闭，无强制终止。

`mapping_analysis.json` 为 true：7353 对同测量时间 NDT/真值位置 RMS 0.01486 m、最大 0.07448 m，最大航向误差 0.004081 rad；无 lost。未用于拟合的 ±0.35 占空比稳定段，开环速度误差最大 0.00530 m/s。地图分辨率 0.05 m、677×769 格；中心池体半径 2.70 m 的四象限边界，在 0.15 m 邻域内占用覆盖均为 100%，半径 2.40 m 内部抽样没有误标 free。把未知区和障碍按 0.46 m 保守半径膨胀后，起点与环路南/西/北/东五个检查点仍连通。该离线连通性检查不是 Nav2 路径执行验收。

地图基名为该会话的 `map`，`mapping_preview.png` 绿色线为离线真值轨迹、红点为连通性检查点。覆盖范围是中心花坛完整环路及南侧接近路，不声称整校园或其他低花坛均已覆盖；也不能用建图定位误差替代新图导航定位误差。bag、独立旁观录制说明和事件记录保留在 WSL；地图、预览和评分同步 Windows。复核：

```bash
python3 scripts/analyze_workflow_mapping.py log/workflow_runs/20261117-234627-mapping-250b61
```

关联新图导航已在网页「3 导航」选择此地图及同次标定，用有偏差的粗初始位姿初始化，完成 Nav2 自主绕过中心花坛往返；未给绕障中间点。保持现有 Nav2 架构、碰撞监控和严格导航验收门限，完整动作录包评分通过，详见第 1 节三模块 E2E 记录。

### 中心花坛绕行：两目标成功，严格总评分未通过（2026-11-17）

用户澄清要绕过中心花坛/喷泉，不是门口柱子。测试中心为世界 `(24,20)`，实体池体半径 2.70 m；正常出生 `(24,16,π/2)`，粗初始地图输入 `(10.7,0.4,0.2)`（约 0.81 m / 11.5° 偏差）。目标为地图 `(18,0,0)` 和返回 `(10,0,π)`，两点直线穿过池体，不给绕障中间点。保持新图、新默认标定、Core NDT/EKF、真实 PWM 链路、全部避障监控；真值只评分。

`log/navigation_e2e/center-rear-axle-20261117-2/center_analysis.json` 的总评分为 false，未降低门限。两目标状态均为 4，均从池体西侧绕行，路径长 10.793 / 10.499 m、耗时 33.989 / 35.267 仿真秒，真值终点误差 0.2560 / 0.3667 m、航向 0.1095 / 0.1324 rad。保守车体矩形至实体池体最小间距 0.3487 / 0.3481 m；两段异常停顿均为 0，真值录制无间隙，无 lost。

初始化耗时 15.891 仿真秒；NDT RMS 0.1941 m / 最大 0.2407 m，航向 RMS 0.00560 rad；TF P95 **0.252845 m > 0.25 m**（唯一未满足的既有数值门限），最大 0.2692 m。巡航实测中位 0.35975 m/s，指令约 0.35，比例中位 1.02785。首轮 `center-rear-axle-20261117-1` 在已行驶 1.34 m 时因 Nav2 follow_path 目标确认超时而返回状态 6；同配置复跑未复现，不声称已修复此偶发问题。当前 BT default_server_timeout=20 的单位为毫秒，而非秒。

复现（加载 ROS/install 环境并使用不存在的新运行目录）：

```bash
export ROS_DOMAIN_ID=50 GZ_PARTITION=nav-car-center-test
export GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA LIBGL_ALWAYS_SOFTWARE=0
export GZ_SIM_SYSTEM_PLUGIN_PATH="$PWD/install/nav_car_gazebo/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
python3 scripts/navigation_pillar_test.py log/navigation_e2e/center-new --scenario center
python3 scripts/analyze_center_bag.py log/navigation_e2e/center-new
```

沿用测试入口名称但显式选择 center，不会执行柱子场景。测试输入经过 `/initialpose` 和 `/web/goal_pose` 后端，没有实际网页点击。bag 为对应目录 `capture/bag`；图 `center-trajectory.png` 红线去程、绿线返程、蓝线规划、紫圈实体池体。脚本、报告和图同步 Windows，完整 bag 留 WSL，实机未动。门口低矮花坛的独立失败如下，不能将其代替中心绕行结果。

### 交互游玩中心场景

加载 ROS/install 后，设置 `ROS_DOMAIN_ID=50 GZ_PARTITION=nav-car-center-play` 和上述 NVIDIA 渲染、插件路径，执行 `python3 scripts/run_center_play.py`。默认网页为 `http://127.0.0.1:8081/?rosbridge_port=9092`，不要去掉连接端口参数；实机页面保持原端口。游玩脚本只启动仿真、NDT/Nav2和网页，不自动发导航目标，也不自动初始化。使用「初始位置」点击、拖动方向，等待 healthy / Nav2 ACTIVE 后用「导航目标」设置目标；本轮交互启动时已单独提交粗初始 `(10.7,0.4,0.2)` 并验证就绪。

可通过 `--http-port`、`--rosbridge-port` 指定独立端口；网页 `rosbridge_port` 查询参数只改变当前页面连接，缺省仍为 9090，实机页面不受影响。进程与日志保存在 `log/center_play/日期时间/`，停止脚本会清理自己启动的进程组，不停止实机。

导航网页的蓝色实时点来自滤波 3D 点云，按采样时刻的 TF 投影到地图；配准点云可在「NDT 配准」中单独查看。点云或定位数据过期后会显示对应状态。「ROS 已连接 · 时钟断流」表示 WebSocket 在线，但仿真时钟未送达，应检查 `ros_gz_bridge`。

### 绕柱导航验收未通过（2026-11-17）

使用上述新图、默认新标定、实际 PWM 电机链和 Core NDT/EKF，隔离 ROS_DOMAIN_ID=49 / GZ_PARTITION=nav-car-pillar-test。从图书馆左柱附近世界坐标 `(5.6,15.65,0)` 正常出生，柱子为 `(7.0,15.55)`、半径 0.16 m；粗初始地图位姿 `(10.35,18.8,-1.3708)` 约偏差 0.81 m / 11.5°。发送柱子另一侧目标 `(9.65,15.2,-π/2)`，成功后才允许返回目标，不提供绕障中间点。输入通过 `/initialpose` 和 `/web/goal_pose` → web_navigation，但没有实际浏览器点击，不作为网页交互通过记录。真值只评分，不输入控制。

首轮 `pillar-rear-axle-20261117-1` 因目标在 Nav2 ACTIVE 前发送而被拒绝；测试脚本已明确查询 bt_navigator 生命周期 ACTIVE 再发目标。第二轮 `log/navigation_e2e/pillar-rear-axle-20261117-2/pillar_analysis.json` 为 `passed: false`：4.464 仿真秒后 healthy，NDT RMS 0.06686 m / 最大 0.09268 m，TF P95 0.07009 m / 最大 0.10863 m，无 lost；车辆只前进约 0.40 m，目标未完成、返回段未执行，途中连续停滞约 90.85 仿真秒，未降低验收门限。

确认首条 Nav2 路径有 15 个中心点落入真实低矮花坛实体范围（world x=4.7–6.9、y=15.9–16.7、高 0.36 m），近距激光检测到花坛，collision monitor 为 FootprintApproach 阻断运动；期间另有一次 scan_nav 超时。静态地图该花坛区域抽样 588 格中 516 格错误为 free，因此不能把建图轨迹精度通过称为完整导航地图质量通过。当时 `ndt_node.cpp::mark_grid` 只取 base_link 高度 0.20–1.40 m 并将射线二维投影清空，建图输入还有 0.5 m 体素降采样；没有改 Nav2 参数、关闭碰撞监控或手工补地图。

**后续低障碍保存回归已通过，整图仍待验收**：建图预处理改为 0.10 m，按第 6 节扩大低障碍高度范围、限制二维清空射线高度，`nav_car_ndt` / `nav_car_bringup` 构建通过。`scripts/map_grid_e2e.py` 通过真实 NDT 节点检查低障碍、高障碍、可见空地及高射线不清空遮挡后方，再用真实 Gazebo LiDAR 静止观察该花坛并实际保存 PCD/PGM/YAML。结果 `log/workflow_e2e/map-grid-20261117-233242/result.json` 为 true：66 帧点云和 NDT 位姿、8.01 仿真秒，正面 40 个采样点在 0.10 m 邻域的占用覆盖率 100%（门限 70%），所有进程正常关闭，bag 同目录保留。该指标只验可见障碍边界，不冒充花坛内部完整覆盖或整图导航质量。复现时 source ROS/install，设置 `ROS_DOMAIN_ID=67 GZ_PARTITION=nav-car-workflow-grid-test FASTDDS_BUILTIN_TRANSPORTS=SHM` 及 NVIDIA 渲染环境，再运行 `python3 scripts/map_grid_e2e.py`。

通信对照进一步缩小问题：同启节点能通信，晚约 2 秒加入的节点在默认 UDP 发现下不收数据；纯 FastDDS SHM 晚加入测试收到 70 条消息，两节点名称正常可见。新工作流因此明确固定本机 SHM，而不是改用 Cyclone。默认传输失败记录仍在 `log/workflow_e2e/dds-loopback-20261117/result.json`，成功对照另存 `resolved-local-shm.json`；镜像网络底层原因未确认。没有改全局网络或防火墙；Cyclone、抓包工具只作显式诊断安装。旧地图未覆盖，仍需完成新标定→动力学整图→新图导航闭环。

复现脚本：`scripts/navigation_pillar_test.py`；评分：`python3 scripts/analyze_pillar_bag.py log/navigation_e2e/pillar-rear-axle-20261117-2`，失败返回码 1。录包在该运行目录 `capture/bag`，轨迹图 `pillar-trajectory.png` 中红色为真值轨迹、蓝色为 Nav2 路径、紫色为柱子、橙框为 SDF 花坛。报告和图同步 Windows，bag 留 WSL，实机进程未动。

### 迁移前历史基准：WSL 原生 + GPU 渲染

`log/navigation_e2e/native-gpu-render-web-2/bag` 为完整 MCAP（137.5 MiB，80.578 仿真秒），原 `ndt_omp` 的 `analysis.json` 为 `passed: true`。网页粗初始 `(-1.639,-0.433,0.201 rad)`，约 1.70 m / 11.5° 偏差，1.522 仿真秒后 healthy；直行目标 `(4.706,0.077,0)`、转弯目标 `(6.877,-4.854,-π/2)` 均成功。真值终点误差为 0.1185 m / 0.0080 rad、0.2079 m / 0.1157 rad；耗时 11.653 / 15.646 仿真秒。NDT RMS 0.1059 m，TF P95 0.1608 m，无 lost 或途中异常停车。实际巡航中位 0.4394 m/s；CPU NDT 耗时中位 86.8 ms、P95 178.2 ms、最大 1433.0 ms（含初始化）。它不能代替 Core 迁移验收，也不是严格性能对照或 CUDA NDT 的加速结果。

首次原生录制 `native-gpu-render-web` 为错误初始输入诊断，不作为通过记录。CUDA NDT 仍受官方二进制 CUDA 209 阻塞；当前使用 NVIDIA 图形渲染 + Core CPU 定位。
