# 接手入口（联网轻量包）

项目源于 2026-11-15 的联网交接快照，接手后的修复和验收状态见下文。先读本文件，再读 `README.md`、`HANDOVER.md`；HANDOVER 中的旧设备路径仅作历史参考。源码和配置可正常修改；不包含 Git 历史或离线 Docker 镜像。

## 本机开发入口

实际源码、构建及仿真目录已固定为 WSL Ubuntu-24.04 的 `~/nav-car-sim`，即 `/home/setsuna/nav-car-sim`。Windows 工作镜像位于 `C:\Users\13775\source\repos\nav-car-sim`，说明文档及源码已同步；它不是运行目录。Windows 直接访问实际项目使用 `\\wsl.localhost\Ubuntu-24.04\home\setsuna\nav-car-sim`。

后续 agent 应在 WSL 实际目录继续开发；构建和 bag 留在 Linux 文件系统，不复制到 Windows 工作镜像。Windows `sync-from-wsl.cmd` 或 WSL `python3 scripts/sync_windows_workspace.py` 可以再次同步已校验的源码和说明，遇到 Windows 本地修改会拒绝覆盖，不做双向自动合并。详细命令见 README 的「本机固定开发目录」。原 Windows 与 WSL 的临时解包目录已迁移并清理，不再使用带日期的目录作为开发入口。

## 当前实车部署（2026-11-24）

CV15S 工控机已部署 Ubuntu 24.04 / ROS Jazzy，桌面「轮椅控制台」进入启动台。当前会话范围为手推定位，可选 GNSS。现场 bag 和雷达抓包留工控机，手推和磁标定摘要见传感器文档。 [实车入口](README.md#实车当前状态) · [最新交接](HANDOVER.md#实车交接2026-11-24) · [传感器文档](SENSORS.md)

## 三模块仿真验收（2026-11-18）

当时在 `~/nav-car-sim` 通过三模块仿真网页验收，测试使用隔离域 66 / partition `nav-car-workflow` 和 Fast DDS SHM。页面按标定、建图、导航运行，自动关联标定、地图和原点并独立录包。

科研仿真 E2E 已经实际网页操作并严格评分通过：
- 标定 `log/workflow_runs/20261117-233431-calibration-c27c3f/`：空图手推 11 m，锁定 24 个关键帧后完成 24 点标定、version 3 左右等效曲线；无开环反馈，最大车体速度/横摆率误差 0.04010 m/s / 0.00604 rad/s。
- 建图 `log/workflow_runs/20261117-234627-mapping-250b61/`：加载同次曲线，网页动力学手操 52.644 m、无运动学旁路，保存 `map.pcd/pgm/yaml`。花坛完整边界覆盖、内部不误标 free，起点与环路各侧保守膨胀后的连通性通过；范围为中心花坛环路和南侧接近路，不是整校园。
- 导航 `log/workflow_runs/20261118-002429-navigation-911b3c/`：选择该新图及关联标定，粗初始偏差 1.154 m / 11.31°，18.372 仿真秒对齐；两个网页单目标均独立 UUID 状态 4，Nav2 自主西侧绕花坛，无绕障中间点。真值终点误差 0.1998 / 0.2492 m、航向 0.08388 / 0.12920 rad；NDT RMS 0.01630 m、TF P95 0.02822 m，最小车体间距 0.3942 m，无 lost 或异常停顿。

三阶段分别有 `calibration_analysis.json`、`mapping_analysis.json`、`navigation_analysis.json`，均为 true。真值仅旁观录 bag 和离线评分，普通工作流不生成真值。导航完整 bag 已实际读取动作终态，录包参数包含 `--include-hidden-topics`；第一次遗漏隐藏状态的录制严格 false，保留诊断但不作为通过。标准 Release 构建 7 包通过，完整 bag 留 WSL，源码、地图、报告和说明同步 Windows。 [详细指标与复核命令](README.md#工作流网页开发入口)

不把仿真等效轮速当作编码器或实际左右硬件参数，转向滑移、响应时间、动态障碍和长期稳定性未完整标定/验收。CUDA NDT 仍不可用，GPU 用于渲染；实机进程和配置未动。以下较早记录保留为历史诊断，不能替代上面新成果链。

## 仿真开发配置（WSL 原生）

开发电脑使用 Windows 11，WSL Ubuntu 24.04 原生运行 ROS Jazzy、Gazebo Harmonic、NDT 和 Nav2。Windows 串口桥及厂家 SDK 保留供历史联调复现。独立的 Ubuntu 实物工控机见上面的实车部署说明。

```bash
cd ~/nav-car-sim
./setup-native.sh
./run-transfer.sh nav --map log/mapping_runs/visual-final-20261116/campus
```

安装脚本需要联网访问 Ubuntu、ROS 软件源和 sudo 权限，校验已有 Open Robotics 公钥，安装原生依赖并进行 Release 编译。后续修改使用 `./vehicle build --executor sequential`。`./vehicle` 默认原生，`./run-transfer.sh` 固定原生并读取 `transfer-runtime` 的渲染选择。CPU/GPU 渲染与 NDT 计算后端是两件事。

最新 WSL 原生 7 个项目 ROS 包已完成标准 Release 编译，新增 `nav_car_localization`。上游传感器同名包由独立 COLCON_IGNORE/专用构建隔离，不混入主工作区。GPU 渲染已确认使用 D3D12 NVIDIA RTX 3050 Ti；`transfer-runtime` 默认为 `gpu`，CPU 回退命令见 README。当前定位使用 Core CPU NDT，而非 CUDA。

本工程只在 WSL 内构建与运行，不要求 Windows CUDA Toolkit/cuDNN 或 Windows C++ 编译器。Windows 已通过 NVIDIA 正式卸载器移除 CUDA 12.8/13.1、cuDNN 9.20 和对应系统/用户环境变量、PATH；注册表无剩余 CUDA 组件，显卡驱动 591.86 正常保留，无需重启，未安装额外 Windows 编译工具。Windows 清理记录与环境备份在镜像 `log/gpu_probe/windows-clean-20261117/`，维护脚本为 `scripts/clean_windows_cuda.ps1`。WSL 已通过 apt 卸载错误安装的 Linux NVIDIA 580 驱动、535/CUDA 12 残留和不用于导航的 cuDNN 13.2 混装组件，保留 CUDA Toolkit 13.1；默认 shell 不再依赖 LD_LIBRARY_PATH，设备查询和 CUDA 核函数正常，已移除项目临时驱动路径绕行。ZED SDK 与 ROS 未删除。

NVIDIA 官方 `cuPCL/cuNDT` x86 依赖提交为 `edafe2ae16a5a40b888a89d727b5bb3ec5b02054`，MIT 许可证保留。其内嵌 SM 72 PTX 可通过本机 Driver API 成功 JIT，不能简单归因为缺少 SM 86 SASS。但清理后的完整官方样例仍报 CUDA 209 `no kernel image is available`，日志 `log/gpu_probe/official-20261117-004922/result.log`；具体内核注册/启动问题待查。当前已迁移到 Autoware Core multigrid CPU NDT + 延迟 EKF，CUDA NDT 尚未接通，建图保留原 `ndt_omp`。

旧 Docker 配置与 `setup-transfer.sh` 只作历史可选复现，显式 `./vehicle --docker` 才使用容器；不能混用原生与 Docker 构建缓存。原生验收后已清理旧 Docker 构建缓存，地图与 bag 保留。

项目运行在 Linux 文件系统。Windows 浏览器访问 `http://127.0.0.1:8080`；图形窗口使用 WSLg 的 X11 / XWayland。无桌面可运行：

```bash
NAV_CAR_HEADLESS=1 ./run-transfer.sh localize
# 另一个终端
./run-transfer.sh web
```

网页为 `http://<主机IP>:8080`，rosbridge 为 9090，无认证、无加密，仅限可信局域网。定位需在网页设置粗初始位姿；进入 healthy 前不要执行导航。

## 内容与注意事项

保留完整 `src/`、第三方 `ndt_omp` 源码与许可证、Docker 配置、脚本、Web、所有地图（含 PCD）、默认标定，以及 HANDOVER 引用的建图/标定历史资料。未搬运旧 `build/install`、其他日志、缓存、`.git` 或 `.env`；必须在新目录重编译。原仓库没有提交，源码是 untracked，不要执行 `git clean`。

`ndt_omp` 原 checkout HEAD：`5495fd9214945afcb4b35d5a1da385e405c52bf9`，无需再次 clone。`/workspace` 是容器内稳定挂载路径；HANDOVER 提到的原设备 `/home/wujing/autoware/` 仅为外部参考，不参与构建。

默认 `calibration/drive.json` 匹配当前低速仿真电机。`log/calibration_test/drive.json` 为历史高速电机曲线，不可替换默认曲线或直接用于实机。

## Core 迁移状态（2026-11-17，尚未全部验收）

上游固定提交 `9799c6da7cdf4cb0bd9d9766e62acb406fd2f73c`，在 `src/third_party/autoware_core` 保留源码和许可证。定位使用 Core CPU multigrid NDT 与 TPE；EKF 复用官方延迟滤波/状态模型，使用本项目二维 ROS 适配器，不是完整 Autoware 节点。建图仍使用原 koide3 算法。默认参数、TF 所有权及静态源开关见 README 第 6 节。

- 仿真定位有标定文件时默认开启 NDT / IMU / GNSS / 标定开环速度。EKF 不订阅 joint 真值；开环速度只从 duty、抱闸/悬空状态及标定曲线推算。源开关在启动时配置，没有动态切换。
- 标定模式强制禁用开环，实际验证显式传入 true 也不启动节点或订阅它。开环正反转、制动、悬空停止发布和过期输入停止发布已用真实 ROS 调用检查。当前模型左右共用曲线及 0.20 s 经验响应，不是完整动态标定。
- `core-migration-4` 与 `core-migration-5` 联合评分 `passed: true`：粗偏差约 1.77 m / 11.5°，26.879 仿真秒后 healthy；默认 TPE 200 粒子墙钟 45.159 秒。两目标成功，真值误差 0.0574 m / 0.0546 rad、0.1834 m / 0.1286 rad；NDT RMS 0.1045 m、EKF RMS 0.1123 m、TF P95 0.1648 m。无 lost 或异常停车，有短暂 degraded。录制间有 22.555 仿真秒间隙，不代表间隙已验证。
- 日常 Core 配准中位 37.0 ms / P95 70.8 ms，不包含初始化，也不是严格同负载性能对照。实际巡航仍约 0.4394 m/s，较 0.35 m/s 指令高 25.5%；默认标定未覆盖，实机需重新标定。
- 最新标准 Release 构建通过全部 7 包，Python/YAML/XML 语法通过。正式时钟/IMU 桥接自启动已验证，临时独立桥接已撤掉。修正 Gazebo 世界专用 clock 与经纬度单位 GNSS 噪声。
- **仍有回归失败**：同时运行建图与导航时，`core-ekf-regression-20261117.json` 的建图 RMS 2.656 m / 最大 8.218 m；`core-migration-clean-6/analysis.json` 的导航 TF P95 0.300 m 超过 0.25 m，虽直行到达也不算通过。独占 Gazebo 再跑 `core-ekf-isolated-20261117.json` 仍失败，RMS 11.730 m / 最大 16.301 m，因此不能仅归因于两套 Gazebo。根因尚未确认。纯 LiDAR 对照 `core-pure-lidar-20261117.json` 已通过 214.909 m / 1327 样本 / 无缺失，RMS 0.2021 m / 最大 0.3996 m；但它关闭整个 odom/EKF且启动/渲染条件不完全相同，需要进一步同条件检查预测和 TF 时间接线，不能直接认定 EKF 数学有错。失败地图只供诊断，不用于导航，不覆盖已有高质量地图。

迁移源码已按 54 项独立校验同步到 Windows，不覆盖并行硬件工作的文件。bag、运行日志与新的诊断地图留在 WSL。不能把下面迁移前的历史通过记录当作当前建图或所有导航场景已验收。

## 无 NDT 短程传感器检查（2026-11-17）

已录制 `log/ekf_truth/axis-check-20261117-2/bag`，33.279 仿真秒 / 71687 消息；复现脚本 `scripts/ekf_axis_capture.py`、测试启动 `scripts/ekf_axis_test.launch.py`、离线检查 `scripts/analyze_ekf_axes.py`。使用隔离 ROS_DOMAIN_ID=46 / GZ_PARTITION=nav-car-ekf-axis-test，不动并行实机进程。真实 PWM 轨迹包含静止、前进、倒退、制动及左右转，未启动 NDT/Nav2；真值仅注入一次测试初始位姿，之后只评分。诊断的 ndt.accepted=1 对应这个 remap 初始化输入。

检查确认 IMU z 横摆率左正右负、rad/s，前进/倒车 vx 正负及 m/s 未反。IMU wz RMS 误差 0.00854 rad/s，局部 EKF 航向 RMS 0.00452 rad；GNSS 34 帧有效，转 map 后位置 RMS 2.721 m；全局 EKF 位置 RMS 0.610 m / 最大 1.004 m、航向 RMS 0.02265 rad。这不是高精定位或导航验收。

该历史录制发现加速度标定反号、旧曲线幅值偏差和车体中心/后轴参考点不一致；对应修复及新结果如下，旧录制不代表修复后状态。

## 后轴坐标、标定与建图复验（2026-11-17）

- `base_footprint` 为后轴中点的地面投影；`base_link` 水平同点、高 0.13 m。几何和质心 x=+0.15，IMU/LiDAR/GNSS 保持实际车体安装位置、水平外参 +0.15 m；GNSS 使用独立 gnss_link 和杆臂补偿。footprint、自车过滤及运动学旁路同步更新，不改变尺寸和物理参数。
- 加速度符号改为 +1；标定直接使用 NDT 位姿的测量时间，不再读融合 TF。发现并修复标定节点没有 use_sim_time 导致墙钟/仿真时间混用的问题。正常手推建图→锁图→默认 24 点标定已完成，未使用真值或开环反馈。`calibration/drive.json` 已换成 `log/calibration_runs/rear-axle-20261117-4/drive.json`，旧默认保存为该目录 previous-default-drive.json，录包在 capture/bag。
- 新无 NDT 短程测试 `log/ekf_truth/rear-axle-20261117/analysis.json`：前进真值/开环 +0.42915/+0.41801，倒车 -0.42915/-0.42379 m/s；后轴转向 vy RMS 约 0.00007 m/s。局部 EKF 位置 RMS 0.1027 m、航向 RMS 0.00390 rad；全局位置 RMS 0.1146 m / 最大 0.2700 m。只有一次真值初始化，其余只评分；实际转向约 0.06 m/s 纵向滑移未被开环模型完整描述。
- 新完整建图 `log/mapping_runs/rear-axle-20261117.json` 已 passed: true，13 段、217.632 m、1316 样本、0 缺失，位置 RMS 0.21687 m / 最大 0.39384 m，最大航向 0.01543 rad。启用 Core 局部 EKF/IMU，仍用原 koide3 NDT 建图；标准 4 m/s 运动学旁路，不是 PWM/Nav2 验收，也不证明此前所有失败只有一个根因。图为同名目录 campus.pcd/pgm/yaml，180749 点、栅格 1009×1196；预览 map-preview.png，bag 为 capture/bag。原默认和旧高质量地图不覆盖。
- 新导航启动方式：`./vehicle nav --map log/mapping_runs/rear-axle-20261117/campus`；本轮未重验网页初始位姿与导航、实机配置或长期稳定性。构建 7 包与语法检查通过。源码、说明和新图同步到 Windows，bag 留 WSL；不覆盖另一会话硬件文件。

## 最新中心花坛绕行：动作成功，总评分仍未通过（2026-11-17）

用户澄清目标是世界 `(24,20)`、半径 2.70 m 的中心花坛/喷泉池体。`log/navigation_e2e/center-rear-axle-20261117-2/center_analysis.json`：粗初始化约 0.81 m / 11.5° 偏差，15.891 仿真秒 healthy。南侧 `(24,16)` 出发，地图目标 `(18,0,0)` 与返回 `(10,0,π)`，不提供绕障中间点；两目标均状态 4，西侧绕行，10.793 / 10.499 m、33.989 / 35.267 仿真秒。车体与池体最小间距 0.3487 / 0.3481 m，终点误差 0.2560 / 0.3667 m、航向 0.1095 / 0.1324 rad，无 lost、无异常停顿、真值无录制间隙。

总评分 false 的唯一未满足数值门限为 TF P95 0.252845 m > 0.25 m，未放宽阈值；NDT RMS 0.1941 m / 最大 0.2407 m，TF 最大 0.2692 m。巡航中位 0.35975 m/s，约比 0.35 指令高 2.8%。首轮 center-rear-axle-20261117-1 在行驶 1.34 m 后因 follow_path 确认超时返回 6，同配置复跑两目标成功，不声称此偶发问题已修复。

复现入口 `scripts/navigation_pillar_test.py OUTPUT --scenario center`，隔离 ROS_DOMAIN_ID=50 / GZ_PARTITION=nav-car-center-test；评分 `scripts/analyze_center_bag.py OUTPUT`，严格失败返回 1。输入通过初始位姿和网页目标的 ROS 后端，未测试网页点击；真值只评分，使用真实 PWM、新地图和新默认标定，未改避障参数。图为 center-trajectory.png，bag 为 capture/bag；说明、脚本和报告同步 Windows，bag 留 WSL，实机未动。

交互入口 `scripts/run_center_play.py`：需 ROS_DOMAIN_ID=50 / GZ_PARTITION=nav-car-center-play，默认网页 `http://127.0.0.1:8081/?rosbridge_port=9092`。独立 WebSocket 9092 不占用实机的 9091；网页连接端口通过 rosbridge_port 查询参数选择，默认 9090 行为不变。脚本只启动仿真和导航，不自动发目标或初始位姿；本轮已另外发粗初始并验证 NDT healthy / Nav2 ACTIVE，可交互设置目标。运行日志与 PID 留在 log/center_play/日期时间/，停止脚本只清理自身进程。

## 独立绕柱验收未通过（2026-11-17）

`log/navigation_e2e/pillar-rear-axle-20261117-2/pillar_analysis.json` 为 false。使用新地图、新默认标定、真实 PWM 链路、Core NDT/EKF；粗输入约 0.81 m / 11.5° 偏差，4.464 仿真秒 healthy，NDT 位置 RMS 0.06686 m / 最大 0.09268 m、TF P95 0.07009 m / 最大 0.10863 m，无 lost。图书馆左柱绕行目标未完成，仅前进约 0.40 m 后长停约 90.85 仿真秒，返回目标没有执行。

已核实首条 Nav2 路径 15 个中心点进入 world `[4.7,6.9]×[15.9,16.7]` 的低矮花坛，近距激光检测到实体，FootprintApproach 阻断速度；另有一次 scan_nav 超时。地图花坛抽样 588 格中 516 格为 free，当前 mark_grid 只取 base_link 高度 0.20–1.40 m、二维射线清空，低矮障碍投影仍需修复。建图定位精度通过不代表导航地图障碍完整；没有降低门限、关闭碰撞监控或改图伪造通过。

测试入口 `scripts/navigation_pillar_test.py`，需 ROS_DOMAIN_ID=49 / GZ_PARTITION=nav-car-pillar-test；显式等待 Nav2 ACTIVE，避免首轮提前提交被拒绝。使用 `/initialpose` 与 `/web/goal_pose` 真实后端链路，未测试实际网页点击。独立真值只评分。bag 在运行目录 capture/bag；报告、场景与 pillar-trajectory.png 已同步 Windows。实机进程、配置及已有地图未改。

## 接手与迁移前历史状态

打包时同一份源码已在原设备全新解包目录重新编译，六个 ROS 包成功。接手后已在 Windows 的 WSL Ubuntu 24.04 / Docker Desktop 环境联网构建镜像并重新编译六包，验证过激光/IMU和网页接口；这些不等于实机验收。

2026-11-16 最终 GUI 自动建图复验正常退出（返回码 0）：完整 13 段、214.858 m、1378 个有效样本、10 次缺失，位置 RMS 0.164 m、最大 0.310 m、最大航向误差 0.01496 rad，报告 `passed: true`。结果位于 `log/mapping_runs/visual-final-20261116.json` 和同名目录下的 `campus.*`，小车可见截图为 `car-visible.png`。PCD 含 176347 点，0.75 m 网格中有 7006 格满足至少 6 点；原默认地图与历史数据校验保持一致。本次使用 4 m/s 运动学旁路，仅验证自动建图，不是 PWM 电机或 Nav2 导航验收。

**初始化坐标和地图问题已确认并完成线上复验**：建图首帧定义地图原点，Gazebo 出生位姿 `(24,6,1.5708)` 对应地图位姿 `(0,0,0)`，不能把世界坐标直接发给 `/initialpose`。默认 `maps/campus.pcd` 只有 2423 点，在当前 0.75 m NDT 网格中没有满足至少 6 点的格子，无法有效配准。本次使用 `log/mapping_runs/visual-final-20261116/campus`，未覆盖默认地图或标定，也未降低配准评分、高度、航向门限。

**网页导航 E2E 已通过当前两段路线**：最终 bag 为 `log/navigation_e2e/accepted-web/bag`（MCAP，281.3 MiB，156.368 仿真秒），评分为同目录上一级的 `analysis.json`，`passed: true`。网页粗初始输入 `(-0.470,-0.433,0.201 rad)`，约 0.64 m / 11.5° 偏差，1.080 仿真秒后 healthy。直行目标 `(5.875,0.077,0)` 和转弯目标 `(8.046,-4.854,-π/2)` 均由网页提交，动作状态均为 4；真实终点误差分别为 0.0471 m / 0.0178 rad、0.1834 m / 0.1138 rad，耗时 14.979 / 15.816 仿真秒。NDT 真值位置 RMS 0.1079 m、最大 0.1386 m；因果最近 TF 的 P95 0.1820 m、最大 0.2976 m；无配准拒绝、无健康话题或诊断中的 lost、无距终点 0.8 m 外的非主动转向停车。独立 Gazebo 真值仅评分，不输入定位或导航。

已修复扫描间隔达到 0.5 秒时关闭预测、修正限突然退回 0.20 m 导致连续拒绝的问题；预测仍最多 0.5 秒。定位配准源体素为 0.20 m、队列保留最新一帧、默认 4 线程，增加逐帧质量/耗时诊断和健康发布。网页单目标改由 `/web/goal_pose` → NavigateToPose，显示剩余距离及成功/失败/取消；终点容差收紧至 0.25 m / 0.15 rad。网页速度是约一秒 NDT 位移估计，低于 0.03 m/s 显示为零，不是轮速。最终实际巡航中位 0.439 m/s，指令 0.35 m/s：前馈仍有约 25% 速度偏差，本轮未重做电机标定。配准耗时中位 105.8 ms、P95 219.7 ms，仍不是严格实时保证。

复现录制和评分命令见 README 的「网页导航 E2E 与 bag 评分」。保留 `baseline-web-1`、`baseline-turn`、`tuned-web-1` 等诊断 bag；没有初始输入、录制中途结束或目标未完成的 bag 不作为完整验收通过。六包 Release 构建、Python/JavaScript 语法检查已通过。

**仍需关注**：精确容差第一次复测时 Nav2 的 planner_server 在收到目标前报 `malloc(): corrupted top size` 并退出，原因尚未确认；正常重启后的两次运行未复现。故障片段在 `log/navigation-planner-failure.log`，对应失败录制在 `log/navigation_e2e/final-precise-web`。不将其声称为已修复；当前通过只覆盖这两段无动态障碍路线，不代表长期稳定性、任意目标、自动恢复、运动去畸变或实机验收。

**WSL GUI 显示修复**：本机 GUI 先启动时未显示后来动态生成的小车，跟随请求虽返回成功但目标为空。改为服务端先运行、模型创建成功后再启动 GUI；独立连接与修改后的自动建图启动均已截图确认小车可见。物理出生坐标和车辆尺寸未改。自动建图可用 README 第 7 节的 GUI 和独立输出环境变量，已有地图和标定保持不变。

**方案 B 原生复验**：六包 Release 编译成功，NVIDIA 图形渲染下通过网页粗初始化与直行/转弯导航。完整 bag 为 `log/navigation_e2e/native-gpu-render-web-2/bag`（137.5 MiB，80.578 仿真秒），`analysis.json` 的 `passed: true`。粗偏差约 1.70 m / 11.5°，1.522 仿真秒对齐；两目标均状态 4，真实终点误差 0.1185 m / 0.0080 rad、0.2079 m / 0.1157 rad。NDT RMS 0.1059 m、TF P95 0.1608 m，无 lost 或途中异常停车。CPU 配准中位 86.8 ms、P95 178.2 ms，最大 1433.0 ms（含初始化），不等于实时保证或 CUDA 加速。首次录制 `native-gpu-render-web` 为错误初始输入诊断，不作为验收。当前可运行的是 GPU 渲染 + CPU 定位，CUDA NDT 尚未接通。
