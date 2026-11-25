# 实机传感器：特性、配置与操作

更新于 2026-11-24。当前实车在 Ubuntu 24.04 工控机上接入一台镭神 C16、两台镭神 N10、一台 WHEELTEC H30 及可选的 WHEELTEC G60。

实车启动台和手推会话入口见 [README.md](README.md#实车当前状态)。本页记录接线、外参、定位实测及设备操作。

## Ubuntu 工控机接线

工控机 CV15S 的 USB 设备映射记录在 `src/nav_car_bringup/config/cv15s_hardware.json`，按稳定的 `/dev/serial/by-id/` 路径直读。序列号 `5A6C086726` 和 `5A6C086194` 的 N10 分别为 `/scan_left` 和 `/scan_right`。C16 用 `enp0s31f6` 专用网口，主机地址 `192.168.1.102/32`。外参见第 3 节。工控机使用 ROS 域 44 和本机回环，工作台 HTTP 8080、rosbridge 9090。

## 1. Windows + WSL 联调接线与通信

| 设备 | 本机接入 | Windows 转发 | WSL 官驱 | 对外主要话题 |
| --- | --- | --- | --- | --- |
| C16 三维雷达 | 有线以太网，设备 `192.168.1.200` | UDP 直接接收，不走串口桥 | Lslidar `C16_V4.0` 分支 | `/lidar_16/points` |
| N10 二维雷达 | USB 串口 `COM3`，230400、8N1 | `127.0.0.1:17003` → socat PTY | Lslidar `N10_V1.0` 分支 | `/scan_left/vendor` → `/scan_left` |
| H30 姿态传感器 | USB 串口 `COM4`，460800、8N1 | `127.0.0.1:17004` → socat PTY | WHEELTEC 配套 Yesense ROS 2 SDK | `/imu/data/vendor` → `/imu/data`；`/h30/sensor_10axis` |
| G60 GNSS | USB 串口 `COM5`，9600、8N1 | `127.0.0.1:17005` → socat PTY | WHEELTEC 配套 `nmea_navsat_driver` | `/gnss/fix/vendor` → `/gnss/fix` |

这套历史联调接线只使用一台 N10，话题为 `/scan_left`。

- Windows 保持 USB 设备所有权；不使用 USBIP，也不要求 Windows 原生 ROS 节点。串口桥只转发字节，协议解析和标定参数应用交给官驱/设备。
- `scripts/win_sensor_bridge.ps1` 使用 PowerShell 加载 C# 双向桥，三路 TCP 只绑定回环地址。每路只服务一个客户端；厂商上位机、ROS 官驱和临时配置程序不能同时占用同一设备。
- WSL 当前为 `networkingMode=Mirrored`、`hostAddressLoopback=true`。ROS 节点之间使用 Fast DDS 官方 SHM 传输，不是自行实现共享内存协议。
- 实机固定使用 `ROS_DOMAIN_ID=44`、`rmw_fastrtps_cpp`；`src/nav_car_bringup/config/real_sensors_dds.xml` 配置 **32 MiB SHM、512 队列、禁用内置网络传输**。本配置面向同一 WSL 主机，不是跨机器 DDS 配置。
- 实机网页 HTTP `127.0.0.1:8080`、WebSocket `127.0.0.1:9091`；页面为 `/sensors.html`，只读、不控制底盘。不要混用仿真主页面的默认 9090 或中心场景的 8081/9092。

### 有线网卡

本机有线 Realtek 网卡实测链路 **100 Mbps**。当前网卡地址为 `192.168.1.102/32`，并有直达 `192.168.1.200/32` 的有线接口路由（NextHop `0.0.0.0`）。WLAN 同时在 `192.168.1.0/24`，因此这里使用精确主机路由避免雷达流量误走 WLAN。不要把当前 `/32` 配置误记成已设置 `/24`。

C16 当前目标主机为 `192.168.1.102`，MSOP 点云 UDP **2368**，DIFOP 设备/配置 UDP **2369**；官驱控制发往设备 UDP 2368。保留对应 Windows/WSL 防火墙许可。更换电脑或网卡时，必须同时核对设备目标 IP、电脑 IP、路由、防火墙和驱动端口；不要只根据 ping 判断点云链路。

## 2. 我们会用到的能力及当前配置

### C16：三维建图、NDT 重定位及障碍切片

- 16 线、水平 360°；当前扫描约 **10 Hz**，驱动水平角分辨率 `0.18°`。系列支持 5/10/20 Hz，但本机没有为节能而修改正常扫描频率。
- 官驱输出 `x/y/z/intensity/ring/time`，本次实测约 3.1 万点/帧。DIFOP 用于版本/型号识别及适用的角度修正；必须保留 DIFOP 接收，不能只透传 MSOP。
- `real_c16.yaml`：`min_range=0.15 m`、`max_range=200 m`、`coordinate_opt=true`、`publish_scan=false`、`use_time_service=false`。过滤上限不是本机保证测距范围。
- 三维点云作为 NDT 建图/定位的主输入；用于避障时还需正确外参、自车过滤、地面/高度处理和近距覆盖，不能把 16 线当成无盲区障碍传感器。
- 系列手册列出不同垂直视场和距离型号；本机应以实物、DIFOP 和官驱解析为准，不手工统一覆盖通道角度。出厂角度/距离校准不替代安装外参标定。
- PPS/设备授时属于可用接口，但目前没有与 G60/H30 建立同步接线。存在 `time` 字段不代表已经验证逐点绝对时间或开启运动去畸变。

### N10：近距二维扫描与独立防撞输入

- 单线 TOF、水平 360°、约 **10 Hz**；串口帧 58 字节，16 个距离/强度样本，距离原始单位 **mm**，角度单位 `0.01°`。
- `real_n10.yaml`：型号 `N10`、串口接口、`min_range=0.05 m`、`max_range=25 m`、关闭 GPS 时间与 compensation。黑色/低反射、强光、遮挡和安装俯仰会降低实际可用范围；25 m 只是当前过滤上限。
- 官驱原始 `/scan_left/vendor` 和 `/scan_right/vendor` 保留。适配节点修正 `angle_increment=(angle_max-angle_min)/(N-1)`，**不缩放距离**；逐点采样顺序/时间未验证，`time_increment=0`。
- 两台雷达显示尺寸不同应先核对物理测距、角度、坐标系、外参和扫描平面，不能为“视觉对齐”擅自乘距离系数。
- 每台 N10 各提供一条二维扫描平面。装车后受轮椅、座椅和乘员腿脚遮挡，覆盖范围取决于实际安装位置和高度。

### H30：角速度、姿态与磁参考航向

**已直接回读设备，并开启 AHRS 与磁场输出：**

| 项目 | 当前值 | 操作结果 |
| --- | --- | --- |
| 算法模式 | AHRS，模式码 `0x01` | 原 VRU `0x02` → AHRS |
| 输出掩码 | `0x00F8` | 原 `0x00D8` OR `0x0020`，保留原有字段、增加磁场 |
| 频率 | 200 Hz，码 `0x09` | 未改变 |
| 波特率 | 460800，码 `0x04` | 未改变；以回读为准，不采用手册中的 406800 笔误 |
| 保存 | 写入 Flash 成功、回读一致 | 尚未断电复测持久化 |

当前有效 TLV 为加速度 `0x10`、角速度 `0x20`、磁归一化值 `0x30`、磁场原始值 `0x31`、欧拉角 `0x40`、四元数 `0x41`。采样时间戳字段尚未开启；标准 ROS 消息使用主机时间。

- 设备包含三轴加速度计、陀螺仪、磁力计；手册典型量程为 ±16 g、±2000°/s、±49 Gauss。标称磁航向精度约 1°，不是当前安装状态的实测精度。
- 厂商定义载体 FLU、地理 ENU。H30 已确认 +X 朝向车头，安装偏航取 0。接入 GNSS 时已应用 WMM2025 磁偏角。车体磁场偏差仍待整车标定和方向复核。
- `/imu/data` 为标准 `sensor_msgs/Imu`：加速度 m/s²、角速度 rad/s、归一化四元数；该消息**没有磁场字段**。磁场现在在官驱自定义 `/h30/sensor_10axis` 的 `mag_raw`、`mag_norm`，尚未增加标准 `sensor_msgs/MagneticField` 话题。
- 协议 `mag_raw` 单位 mGauss；转换到 tesla 为 `value * 1e-7`。`mag_norm` 按协议是无量纲，不能当 tesla 使用。本次其数值并不接近单位向量，不能据此声称磁校准有效；后续校准需重新验证。
- 官驱同时提供带 `vru/ahrs` 名称的自定义话题，**话题名称不能证明设备工作模式**；须回读设备模式。
- 手推会话的 Core EKF 使用 H30 的横摆角速度 `wz`，不积分加速度位移。AHRS 航向用于建立本地地图与地理方位的关系。详见 [GNSS、磁航向与地图对齐](#gnss磁航向与地图对齐)。

### G60：粗地理位置、定位门控与后续全局约束

- 单天线 GNSS、NMEA0183；当前 **1 Hz、9600**。手册标称位置精度 `<2.5 m`，适合提供 NDT 粗位置或全局低权重约束，不是 RTK 或厘米级定位，也不是误差硬上限。
- `real_g60.yaml`：`useRMC=false`，主要以 GGA 发布 NavSatFix；标准高度由官驱使用海拔与大地水准面差合成椭球高度。
- 官驱另提供 `/gnss/velocity`、`/gnss/heading`、`/gnss/time_reference`。有接口不等于设备当前有相应句子；单天线运动方向不是静止车辆航向，尤其慢速时不能替代磁力计或双天线定向。
- 2026-11-23 室外实测已取得有效定位，室内旧联调曾为 `NO_FIX`。适配器将无效经纬高设为不可用，不填零坐标。
- 天线须连接并放在室外空旷、远离遮挡的位置。室内长时间 NO_FIX 不首先归咎于驱动；手册冷启动时间是在适宜条件下的指标。
- 出厂交付串口为 9600；该版本手册特别说明 **恢复出厂设置后可能变成 115200**。不要随意恢复出厂或切换未确认支持的 CASIC 命令。
- 当前保持 1 Hz，PPS 和设备间时间同步未接线。GNSS 位置观测已在室外手推会话中验证。

## 3. 驱动来源与配置位置

四个设备均使用厂商驱动/配套 SDK，不是自行逆向的替代驱动。已按授权做了内存安全、缓冲、时间戳保留和退出适配；**“官方驱动”不表示源码零修改**。

- C16：`src/third_party/lslidar_c16`，上游提交 `c73152cd373f7ce42475401cc4dd14f7c3b38b91`。
- N10：`src/third_party/lslidar_n10`，上游提交 `bef9d813d108c4dde2523b9d20f76e4936016ee0`。
- H30：`src/third_party/yesense_h30`，WHEELTEC 资料包 `yesense_ros2.zip`、`serial_ros2.zip`。
- G60：`src/third_party/wheeltec_g60`，WHEELTEC ROS 2 资料包 `wheeltec-gps-ros2-20260427.zip`。
- 来源、哈希、许可证和源码修改记录：`scripts/official_lidars.json`、`scripts/official_sensors.json`。
- 官驱隔离构建：`scripts/build_official_lidars.sh`、`scripts/build_official_sensors.sh`；缓存位于 `.cache/official_lidars/{c16,n10}`、`.cache/official_sensors/{h30,g60}`。两个雷达包同名，不能把两套 install 不加区分地堆进同一环境。
- 项目适配：`scripts/real_sensors_node.py`；网页/RViz 可视化：`scripts/sensor_view_node.py`。前者负责消息校验和转发，不自行做 GNSS 投影或传感器融合。

实车外参在 `src/nav_car_bringup/config/real_sensors.yaml`。两台 N10 用 C16 走廊墙面校正偏航及横向位置。C16 的水平位置沿用模型，高度与角度按转正后的走廊数据标定。坐标相对于离地 0.13 m 的 `base_link`，xyz 单位 m，rpy 单位 rad。

| frame | xyz | rpy |
| --- | --- | --- |
| `lidar_16_link` | `[-0.163677, 0, 1.31846]` | `[0.0085521, 0.0005236, -0.0106465]` |
| `scan_left_link` | `[0.566922, 0.247, 0.412229]` | `[0, 0, 1.4730579]` |
| `scan_right_link` | `[0.566922, -0.272, 0.412229]` | `[0, 0, -1.6755161]` |
| `imu_link` | `[-0.16, 0.16, 1.23]` | `[0, 0, 0]` |
| `gnss_link` | `[-0.16, -0.17, 1.24]` | `[0, 0, 0]` |

C16 转正后光心离地约 1.448 m，偏航约 −0.61°，横滚约 +0.49°，俯仰约 +0.03°。偏航以车身与走廊对齐为前提。N10 左右偏航约 +84.4°、−96.0°，转正后复核墙面点的中位偏差约 1.5 cm。N10 前后位置和高度暂沿用模型，光心离地约 0.542 m，待实测高度。横滚和俯仰暂取 0。IMU 与 GNSS 的位置按照片估在后横梁左端及右端，H30 的 +X 朝前已现场确认。

### 自车回波截断

`lidar_self_crop` 用一个盒子覆盖轮椅、坐姿乘员及腿脚。以后轴中心为 X/Y 原点，向后 0.32 m、向前 0.86 m、左右各 0.34 m，离地 −0.03～1.60 m。座高来自当前轮椅模型，上缘参考成人坐高并留有余量。三路过滤结果各在原话题名后加 `/self_filtered`，可在 RViz 与原始数据对照。盒内 C16 点被剔除，N10 对应距离标为 `NaN`，保留扫描角度与索引。腿脚造成的遮挡需要其他雷达提供观测。

## 4. 启动、检查与使用

工控机使用桌面「轮椅控制台」。在工控机终端检查 ROS 数据时，从项目根目录加载 ROS 和项目环境，并用 `NAV_CAR_DESKTOP_SERVICE=1 source scripts/real_sensors_env.sh` 匹配服务发现配置。第 4.1 至 4.3 节为 Windows + WSL 的独立接入检查流程。

### 4.1 启动 Windows 串口桥

先上电、接好网线/USB，在独立 Windows PowerShell 终端执行并保持运行：

```powershell
cd C:\Users\13775\source\repos\nav-car-sim
powershell.exe -NoProfile -File .\scripts\win_sensor_bridge.ps1
```

COM 号变化时使用 `-N10Port COMx -ImuPort COMy -GnssPort COMz`，先在设备管理器确认设备身份。串口桥日志应显示三路端口和连接；不要重复启动。如果设备已经在设备管理器正常出现，无需反复安装 USB 驱动；缺少串口时才按实际 USB 芯片安装资料包中的驱动。

Windows Python 检查/维护统一用 `uv run --no-project python ...`；本地标准库脚本可加 `--offline`，不要混用 WSL Python 打开 Windows COM。

### 4.2 启动官驱与只读可视化

在 WSL Ubuntu-24.04 中：

```bash
cd /home/setsuna/nav-car-sim
export ROS_DOMAIN_ID=44 PYTHONNOUSERSITE=1
bash scripts/run_real_sensors.sh
# 无界面：bash scripts/run_real_sensors.sh rviz:=false web:=false
```

启动后打开 `http://127.0.0.1:8080/sensors.html`，完整三维点云看 RViz。如果上次执行了软件停机，还需按第 6 节发恢复命令；单纯重启驱动不保证恢复设备。

脚本使用进程锁；任何官驱或适配器退出都会触发整套实机 launch 关闭。不要通过删除锁、PTY 或杀单个驱动绕过占用检查。

### 4.3 检查接入

另一个 WSL 终端：

```bash
cd /home/setsuna/nav-car-sim
export ROS_DOMAIN_ID=44 PYTHONNOUSERSITE=1
source /opt/ros/jazzy/setup.bash
source install/setup.bash
source scripts/real_sensors_env.sh
python3 scripts/check_real_sensors.py --seconds 10
```

检查器验证四路持续数据、唯一发布者、时间戳、TF、官驱与转发一致性、网页数据及转发异常。它允许 NO_FIX，因此“检查通过”不等于 GNSS 定位有效。停机状态下不能把四路缺流当作运行验收通过。

查看磁场时额外加载 H30 消息：

```bash
source .cache/official_sensors/h30/install/local_setup.bash
ros2 topic echo /h30/sensor_10axis --once
```

正常接入参考：C16/N10 约 10 Hz、H30 约 200 Hz、G60 约 1 Hz。网页断流/NO_FIX 提示应保留；厂商未提供的异常计数显示为未知，不能将其当成零。

## 5. 配置、标定及融合前置条件

### H30 模式和输出配置

用资料包中的 Windows **YIS Manager** 时，先停止原驱动并释放 H30 串口，再将 H30 接到运行上位机的电脑，选择实际 COM 号和 460800 波特率。读取当前设置，选择 AHRS、保留加速度/角速度/欧拉角/四元数并开启磁场，保持 200 Hz。改动后读回、验证数据，再保存。最后关闭上位机并恢复原传感器接线和驱动。

协议维护参考（非连续批量盲写指令）：

| 操作 | 字节（十六进制） |
| --- | --- |
| 查询算法模式 | `59 53 4D 08 00 02 57 4E` |
| 查询输出掩码 | `59 53 04 00 00 04 0C` |
| AHRS 写 RAM | `59 53 4D 11 00 02 01 61 CA` |
| 当前 `0x00F8` 输出写 RAM | `59 53 04 11 00 F8 00 0D 48` |
| AHRS 写 Flash | `59 53 4D 12 00 02 01 62 CE` |
| 当前 `0x00F8` 输出写 Flash | `59 53 04 12 00 F8 00 0E 4C` |

输出掩码必须先查询，再 OR 磁场 bit5；如果以后增加了时间戳等字段，不能继续盲写固定 `0x00F8`。请求 descriptor 为 `(payload长度<<3)|操作码`（查询 0、RAM 1、Flash 2），载荷长度与校验必须匹配。RAM 验证失败先停止，按原值恢复；写 Flash 前必须验证模式/掩码回读、原 IMU 字段、连续非零磁场与四元数有效性。不对失败指令无限重试。Flash 接受确认不能替代断电持久化检查。

### H30 磁校准与零偏

工控机工作台的「标定 → IMU 标定」可直接采集 H30 的静止角速度和原始磁场。启用「对齐真北」时，开始前及应用前都对准同一真北方向。确认应用后暂停 H30 官驱，用当时的静止角速度均值增量写入陀螺零偏，回读并复测静止角速度，再写入和回读二维磁标定参数。两项均直写 Flash，结束时恢复官驱。前后采样与写入结果在 `log/imu_calibration/`。同目录 `active.json` 中的真北参考由共用定位模块读取。有有效 GNSS 时保留标定地点的磁偏角，以便异地换算。无定位时保存当前地点的真北参考。

所有工作台会话自动录制 MCAP。实车会话共用 H30 原始与归一化磁场、驱动和适配层的 IMU/GNSS 消息、传感器状态、手柄接管、底盘指令与回执、诊断以及工作台事件。启动定位的会话还保留 NDT、EKF 和相关点云。H30 写入时的驱动暂停和恢复有专门事件，可与断流区分。结束会话会关闭并保存 bag。

#### IMU 与 GNSS 诊断录包

仅连接传感器、没有开会话时，可在工控机单独跑一次探针。需要检查静止零偏时先停稳一段，需要检查方向时再转圈或沿直线移动。按 Ctrl+C 结束录包。

```bash
cd ~/nav-car-sim
source /opt/ros/jazzy/setup.bash
source .cache/official_sensors/h30/install/local_setup.bash
NAV_CAR_DESKTOP_SERVICE=1 source scripts/real_sensors_env.sh
python3 scripts/sensor_probe.py record log/sensor-probe-$(date +%Y%m%d-%H%M%S)
python3 scripts/sensor_probe.py summarize "log/imu_calibration/<会话目录>"
```

`summarize` 可接收会话目录或 MCAP bag 目录。摘要显示各级出数速率、最长采样间隔、驱动和适配层在共同录制区间的时间戳匹配、H30 磁场模值、GNSS 有效定位数和设备报告的水平精度，以及 EKF 观测计数。bag 有连续健康的 NDT 位姿时，还计算陀螺仪积分与 AHRS 在 1 秒内的转角差，以及 GNSS 与 NDT 的约 10 秒位移趋势。GNSS 对照需要地理对齐事件。NDT 使用里程计预测，此处用它检查趋势，绝对精度仍需独立参考。独立探针不录点云，既有定位会话的点云配置保持原样。

以下是使用厂商上位机的操作流程。

1. 固定最终安装位置和接线，检查电机、磁铁、大电流线与 IMU 距离；选择室外相对均匀磁场，远离铁桌、建筑钢筋及其他外部干扰源。厂家建议远离外部干扰源约 3 m。
2. 按上述流程用 YIS Manager 连接设备，打开“工具 → 重置与校准/校准 → 磁力计”。菜单措辞随版本略有区别。
3. 当前轮椅用 **2D**，保持整车安装状态，在平地缓慢手推旋转满 360°。厂家另提供覆盖多姿态的 3D 流程。
4. 按 `Start → Finish → Write to YIS` 完成厂商流程，检查设备应答、重启持久化及航向，再恢复 ROS。
5. 用已知真北或正东方向复核，再用其他已知方向检查残差。当前先补偿固定装车磁场。 [雷达启停 A/B](#63-工控机三雷达启停与-h30-实测2026-11-23)

#### 整车平面拟合进度

2026-11-23 在装车状态下手推水平转动约 351°，采到 4060 个原始磁场样本。软件用磁场 X/Y 拟合椭圆，水平偏置约 `[-15.05, -2.91] µT`，修正后归一化模值 P05/P50/P95 为 0.980/0.998/1.016。陀螺仪只用于估计转动覆盖和检查短时相对角度。

车头对准现场标记的正东时，转动结束的 H30 真北参考方位约 70.8°，离线拟合后约 85.1°。正东由现场报告，尚无独立测向基准。这次未向 H30 写入磁标定参数。下一轮保持安装位置，水平转满一圈，保存已知方向的静止样本。椭圆修正后用该方向确定剩余航向偏移，再用其他已知方向检查。地理磁偏角由 WMM2025 单独处理。 [样本摘要](log/field_runs/20261123-h30-gnss/h30-planar-summary.json)

#### H30 二维磁校准写入帧

2026-11-23 核对了资料包中的 YIS Manager V2.8.7（EXE SHA-256 `56f064c1e13ce21b7a1c6cb0f43025ef3d40b9c2dba1c99f55c260249d8244cc`）。`slotWriteCalib2D`（RVA `0x1A0C0`）将二维拟合结果组装成一帧 57 字节的串口命令。使用离线串口替身截获原程序生成的字节，独立编码与其逐字节一致。

| 字节 | 内容 |
| --- | --- |
| 0–1 | 帧头 `59 53` |
| 2–4 | `05 92 01`，校准参数类 `0x05`，描述符 `0x0192 = (50 << 3) \| 2`，操作码为写 Flash |
| 5–6 | `07 30`，参数号 `0x07` 和参数区长度 `0x30`（48 字节） |
| 7–54 | 按行排列的 3×3 矩阵 `R`，接三轴加性偏置 `X0`。各值乘以 `1e6` 后朝零截断为有符号小端 `int32` |
| 55–56 | 双累加校验。从字节 2 到 54，依次执行 `ck1 = (ck1 + byte) & 0xff`、`ck2 = (ck2 + ck1) & 0xff`，输出 `ck1 ck2` |

官方二维拟合读取原始磁场 TLV `0x31` 的 X/Y，按协议将整数乘 `0.001` 转为 mGauss。拟合函数（RVA `0xAF50`）固定二次曲线的 `x²` 系数为 1，通过最小二乘求解 `x² + b·xy + c·y² + d·x + e·y + f = 0`，再求椭圆中心 `center`、半轴长度 `a1,a2` 和主轴角 `θ`。在列向量约定下，官方工具组装的是 `R = diag(1/a1, 1/a2) @ Rot(θ)`、`X0 = -R @ center`，其中 `θ` 从 X 轴沿逆时针量到第一主轴，`Rot(θ)` 为逆时针旋转。二维结果中 `R` 的第三行、第三列和 `X0.z` 为零。独立实现用现场数据和三组合成数据复现了官方写入帧。

用现场 `h30-planar.npz` 中与整圈 IMU 记录时间对齐的 4060 个样本离线验证。用列向量公式 `R @ m_raw_mGauss + X0` 回放官方参数，平面模值 P05/P50/P95 约为 0.944/0.999/1.070。用同一个拟合椭圆，先以 `Rot(-θ)` 对齐主轴再缩放，结果为 0.983/1.000/1.018。差异在上位机参数的离线计算中复现，设备内部实际如何解释矩阵仍需实测。官方组帧函数生成的验证样本为下列 57 字节。

```text
59 53 05 92 01 07 30 d6 0a 00 00 0d fe ff ff 00 00 00 00 a1 01 00 00
0c 09 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 44 3a 06 00
4d e7 01 00 00 00 00 00 28 02
```

原版写入函数根据 `QIODevice::write()` 的返回值走成功提示分支。2026-11-24 用当前装车的 4421 个转圈样本离线生成官方帧，在 H30 实机收到 `00` 应答，48 字节回读与发送值完全一致。设备输出的归一化磁场 `0x30` 与用写入参数对原始读数 `0x31` 计算的 `R @ m_raw_mGauss + X0` 一致。此次整圈回放的归一化平面模值 P05/P50/P95 为 0.969/0.999/1.030。尚未断电复验或用多个已知朝向核对绝对航向。

#### H30 陀螺零偏增量写入

YIS Manager 的 `slotWriteGyro`（RVA `0x210C0`）分别取静止输出的 XYZ 均值，乘 `1e6` 并朝零截断，再发送 `59 53 05 72 00 03 0C`、三个有符号小端 `int32` 和双累加校验。固件 `YIS106-AQMI V01.02.03` 实测按 **当前存储值 + 本次发送增量** 更新零偏。回读使用 `05` 类和 `03` 子类型。恢复时先回读当前值，再发送 `原值 - 当前值`。

实物复核先用先前的 603 个静止样本重放官方帧，确认增量逐轴相加，再用新采的静止残差修正。Z 轴静止均值从 2.016°/s 降到 −0.003°/s。之前的 `0x71` 测试发送零增量，设备正常应答并保持原值。两项实测的前后传感数据、写入帧、应答和回读保存在工控机 `log/imu_calibration/20261124-035256-imu-7b1ce1/h30-wire-flash-verify/`。

### GNSS、磁航向与地图对齐

启动台可以选择是否接入 GNSS。以下为已确认的正式建图和导航流程。保存地图时将记录是否有地理参考，并在有参考时保存 WGS84 原点及其与地图坐标的关系。

| 场景 | 流程 |
| --- | --- |
| 有 GNSS 建图 | 用有效 GNSS 位置和经修正的车头航向建立绝对地理参考。点云在相对于 WGS84 原点的 ENU 米制坐标中累积，保存地理参考。 |
| 无 GNSS 建图 | 以出发处的车体位姿为本地原点，保存本地地图。 |
| 有 GNSS 导航，地图有地理参考 | 用 GNSS 粗位置和车头真北参考航向自动生成初始位姿，由 NDT 点云匹配确认。 |
| 其他导航组合 | 手动在地图上给出初始位置和方向。仅靠 GNSS 无法把没有地理参考的本地地图对齐到地球坐标。 |

G60 提供有效 WGS84 位置。按经纬度和日期用 [WMM2025](https://www.ncei.noaa.gov/products/world-magnetic-model) 离线计算磁偏角，东偏为正。H30 在 ROS ENU 约定下的真北参考偏航为磁参考偏航减磁偏角，再按 IMU 安装姿态换算为车头方向。结合 GNSS 天线杆臂把位置换算到车体参考点。同场地可以复用已算出的磁偏角，地图朝向以 NDT 匹配确认。

共用定位层在收到第一组有效 GNSS 定位和本地位姿后，计算真北与本地地图朝向的关系，并用天线杆臂把 GNSS 位置换算至车体。本地里程计继续以出发位置和方向为原点。真北方位以正北为 0°、顺时针为正，在本地位姿旁显示。此换算由 `scripts/geo_reference.py` 提供。

油门标定会话目前用手推检查定位。自车过滤后的 C16 点云用于 NDT 建立临时地图，Core EKF 按 50 Hz 预测，融合 NDT 平面位姿与 H30 横摆角速度。轮速、开环油门反馈和加速度位移积分均未接入。接入 GNSS 后，有效定位通过位置门控才参与融合，搜星期间继续使用 NDT 与 IMU。会话保留定位和传感记录，退出时释放临时地图。正式地理建图和导航自动初始化仍待接入实车工作台。

2026-11-23 室外三段手推记录分别收到 281、193、544 条 GNSS 消息，其中 26、193、544 条有效。诊断确认 GNSS 位置更新已被 EKF 接受，WMM2025 磁偏角约 −3.31°。首段出现过失定位，后两段初始化后未记录到降级或丢失。现场没有独立位置真值，现有记录用于检查数据链和定位状态。 [三段会话摘要](log/field_runs/20261123-h30-gnss/field-odom-summary.json) · [工控机原始 bag 校验](log/field_runs/20261123-h30-gnss/field-bag-sha256.txt)

## 6. 雷达节能停机与恢复

**停止驱动、关网页或拔网线不等于停止雷达电机/激光。** 下列命令通过官方控制路径执行软件停机；控制电子仍有供电，不声称整机零功耗。需要彻底断电时使用实际供电开关或拔除对应电源/USB，不能靠禁用网卡代替。

操作前确认车辆停稳、没有依赖雷达的实际驾驶任务。实机和仿真域隔离，不停止其他仿真进程。

### 6.1 发送软件关停命令

保持实机官驱运行，在当前主机从项目根目录加载 C16 的消息环境。使用工控机工作台时，最后一行改为 `NAV_CAR_DESKTOP_SERVICE=1 source scripts/real_sensors_env.sh`：

```bash
cd ~/nav-car-sim
export ROS_DOMAIN_ID=44 PYTHONNOUSERSITE=1
source /opt/ros/jazzy/setup.bash
source install/setup.bash
source .cache/official_lidars/c16/install/local_setup.bash
source scripts/real_sensors_env.sh

# C16：关闭激光/测量输出；该命令本身不会停转
ros2 service call /lslidar_control lslidar_msgs/srv/LslidarControl '{laser_control: 0}'
# 确认 result:true，再等待至少一个新的 DIFOP（通常留 2 秒）
# C16：发送电机停转指令
ros2 service call /motor_control lslidar_msgs/srv/MotorControl '{motor_control: 0}'
# N10：分别发送左右电机停转指令，单台联调只发第一条
ros2 topic pub --once /lslidar_order std_msgs/msg/Int8 '{data: 0}'
ros2 topic pub --once /n10_right/lslidar_order std_msgs/msg/Int8 '{data: 0}'
```

C16 每次设置以最近 DIFOP 为基准，连续设置之间需等新设备包。`result:true` 表示官驱完成发送。N10 官驱收到 0 后也会停止数据读取，设备是否停流须看原始串口。

只做雷达启停对照时保持官驱和 H30 运行。若同时结束 Windows + WSL 联调，可在核验后 Ctrl+C 退出联合 launch。工控机可在启动台断开传感器。

验证应包含：C16 原始 MSOP 停止、DIFOP 仍在线以及能够回读的当前版本停转状态；N10 串口数据停流，必要时现场确认转子停转。配置命令字节不能未经核对就当作 DIFOP 中的独立状态反馈，C16 的激光关闭仍需有效状态反馈或现场确认。若任一步失败，报告实际状态，不重复盲发或改 IP/频率来掩盖失败；需要完全省电时由供电开关切断电源。功耗下降的瓦数需要电流/功率测量，不从停流推算。

### 6.2 恢复

确保官驱运行，加载同一控制环境。C16 官驱能取得设备包时可用下列服务：

```bash
# 先让 C16 电机恢复，再启用测量；命令间等新 DIFOP
ros2 service call /motor_control lslidar_msgs/srv/MotorControl '{motor_control: 1}'
# 等新 DIFOP
ros2 service call /lslidar_control lslidar_msgs/srv/LslidarControl '{laser_control: 1}'
ros2 topic pub --once /lslidar_order std_msgs/msg/Int8 '{data: 1}'
ros2 topic pub --once /n10_right/lslidar_order std_msgs/msg/Int8 '{data: 1}'
```

完全停流后，C16 官驱可能因等待 MSOP 而无法刷新可供控制使用的 DIFOP，两个服务会返回 false。2026-11-23 从专用网口取到一条新的有效 DIFOP，按官驱格式仅修改配置头、启转和启测字段，发送一次组合恢复包。工控机现场脚本在 `~/navcar-lidar-calibration/ab-test/restore_c16.py`，测试时主机为 `192.168.1.102`，目标为 `192.168.1.200:2368/UDP`。恢复后检查三路实时点云/扫描。软件停机跨断电的行为待测。

### 6.3 工控机三雷达启停与 H30 实测（2026-11-23）

车体静止，全程保持 H30 采样。第一轮仅发 C16 电机停转命令。ROS 点云归零，DIFOP 电机字段为 `0x01`，但 16 秒内仍收到 13265 个原始 MSOP 包，包内方位角累计约 159 圈。两台 N10 的原始串口数据均停止。 [仅电机指令对照](log/field_runs/20261123-lidar-h30-ab/motor-only-summary.json)

第二轮先关 C16 测量，等新 DIFOP 后再发 C16 停转和两台 N10 停转命令。稳定后的 16 秒内，C16 无 MSOP，16 个 DIFOP 的电机字段均为 `0x01`，双 N10 串口均无入站扫描字节。H30 原始磁场均值向量只变化 **0.062 µT**，AHRS 偏航均值变化 **+0.030°**，陀螺仪 Z 轴标准差从 **0.121 降至 0.045°/s**。

双 N10 通过话题恢复，C16 按第 6.2 节通过组合包恢复。随后约 12 秒收到 C16 点云 58 帧、左右 N10 各 120 帧。本次对比保留了装车结构和设备供电，使用设备回读及原始数据流确认命令结果，未独立测量转子转速。静止启停对航向的影响很小，当前按固定装车偏差做平面标定。具体干扰来源仍未分离。原始 UDP、USB 和 H30 记录留在工控机 `~/navcar-lidar-calibration/ab-test/` 下的 `run-WxuD2zec`、`c16-VjqxRnba`。 [完整启停报告](log/field_runs/20261123-lidar-h30-ab/all-lidar-summary.json)

### 6.4 Windows + WSL 初次停机核验（2026-11-17）

- C16 官方关闭激光、停转服务均返回 `result:true`。停止驱动后用 Windows 原始 UDP 观察 8 秒，MSOP **0 包**，有效 DIFOP **8 包**，第 41 字节为 `0x01`。该次确认测量数据停流与停转标志，转子、激光硬件和功耗状态未独立测量。
- **N10 软件停机未通过硬件核验。** `/lslidar_order` 已向唯一 N10 官驱订阅者发布 0，ROS 停流，但驱动退出后 Windows 原始串口在 8 秒内仍收到 **130907 字节、2257 个校验通过的扫描帧**。因此不把 ROS 停流记为 N10 节能成功。官驱仅检查串口发送返回值是否小于 0，不严格确认 188 字节全部写入；这是控制路径风险，尚未确认其为本次失败根因，未盲改官驱或重复发送。
- 当时 Windows 转发路径未验证 N10 软件停流。完全断电需要切断实际电源，包括独立 5 V 和仍供电的 USB 连接。
- 已停止这套实机 ROS、RViz、网页、PTY 和 Windows 串口桥；H30/G60 的设备配置保持不变，未关闭其他域的仿真。恢复需要重新启动 Windows 桥和实机 launch，并按第 6.2 节核对雷达状态。
- 退出时 `sensor_view_node.py` 在 SIGINT 后出现 RuntimeError，进程已退出，其余官驱和 RViz 也已结束。属于退出阶段待修事项，本次没有修改代码，不能将本次退出描述为全部节点零异常。

### 6.5 Windows 直连停机核验（2026-11-17）

- C16 已在停流状态下，临时启动官驱调用 `motor_control:0` 返回 false，错误为 `Can not get dev packet`。源码确认 `difopPoll()` 在设置 `is_get_difop_` 前调用 `determineLidarType()`，后者等待 MSOP；在已有停流状态下不能正常提供这一控制服务。未为恢复控制而重新开启电机/激光，临时官驱已正常退出。
- 随后以新的有效 DIFOP 为基准，按官驱 `setPacketHeader()`、`motorControl(0)`、`powerOn(0)` 相同格式，从 Windows 一次发送组合关闭包：第 41 字节 `0x01`（电机 disable）、第 50 字节 `0xAA`（激光 disable）。只改配置头和关闭字段，保留 IP、扫描频率及其他配置，未修改官驱源码。
- 组合指令后观察 6 秒，MSOP 0 包、DIFOP 6 包，第 41 字节仍为 1，第 50 字节仍为 0。该次确认组合指令已发送、停转标志和测量停流。
- N10 不再经过 ROS/TCP/PTY，直接由 Windows COM3/230400 写出一条厂商 188 字节停转指令，发送队列已清空。命令前 2 秒收到 567 个有效帧，转速字段约 10 Hz；命令后 5 秒仍收到 1413 个有效帧，转速字段固定约 6.24 Hz、起始角仅 30 个不同值。该字段可能是停转后保留值，不能据此认定物理转子仍以 6.24 Hz 旋转。
- 随后仅做只读采样，3 秒的 849 个有效帧内容均不同，不能解释为完全相同的帧缓存重复。数据流仍存在，物理转子状态和激光关闭仍未确认；没有反复重发，也没有猜测不存在的 N10 独立激光关闭 opcode。
- 若要求两台的电机、激光都确定 disable，仍需现场切断对应供电：C16 的实际电源、N10 的 USB/独立 5 V 电源。停止 Windows 设备驱动不等于切断 USB 5 V。H30/G60 配置未动，串口已释放，未保留任何临时驱动或转发进程。

## 7. 已验证范围与原始资料

2026-11-23 工控机实测确认 C16、双 N10、H30 同时流出数据，G60 室外有效定位参与手推会话。待验证项包括 N10 实际光心高度、整车磁标定写入与多方向复核、具有独立参考的里程计精度、正式地理建图和实车导航。2026-11-17 Windows + WSL 联调另验证了话题、TF、转发一致性和网页数据，当时 G60 为 `NO_FIX`。

本机资料在 `C:\Users\13775\Downloads`，不随仓库重新分发厂家 PDF：

- `镭神智能C16系列小型化机械式16线激光雷达使用说明书V2.6.pdf`：数据、设备/配置包、通道角度与时间。
- `N10系列激光雷达附送资料/N10系列雷达客户资料V5.0_20240822/4.产品手册/N10/`：`N10数据输出协议V1.1.pdf` 第 3.1 节启停、`N10规格书v1.1-20250326.pdf`。
- `WHEELTEC H30惯导产品资料/WHEELTEC_H30惯导产品资料_20250515/1.用户手册/`：H30 用户手册、YIS 通讯协议、YIS Manager 说明、YIS 系列磁场校准手册。
- `WHEELTEC G60模块附送资料/WHEELTEC G60模块用户资料/1.用户手册/`：G60 用户手册 20261028、G60 NMEA 协议规范、GnssToolKit3 说明；该包协议说明标注不支持 CASIC，不盲用其他模块的恢复/配置命令。
- C16 官驱 `src/third_party/lslidar_c16/README_en.md` 的 power/motor control 段落，以及 N10 官驱 `lslidar_driver/src/lslidar_driver.cc::lidar_order` 是本仓库软件启停的依据。
