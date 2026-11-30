# 轮椅底盘固件与串口控制（ESP32）

[base_controller.c](main/base_controller.c) 基于 ESP-IDF 实现双轮独立方向/制动/PWM 驱动、物理急停跳线监控、NVS 左右轮配平存储与 UART0 串口通信；ROS 2 侧由 [real_base.py](../../src/autowheel_control/autowheel_control/real_base.py)（在实车部署时由 `autowheel-base.service` 常驻运行）通过 USB 串口（或可选 TCP 串口桥）与之通信。

---

## 1. 硬件接线与引脚映射

每个驱动轮使用 2 个 GPIO 控制方向与制动，1 个 LEDC 通道输出 20 kHz PWM 占空比：

| D50A 驱动器 CN1 / 外部回路 | ESP32 GPIO | 说明 |
| --- | --- | --- |
| 左轮 M1（外排）`P1 / A1 / B1` | `GPIO32 / GPIO33 / GPIO25` | `P1` 为 PWM（`LEDC_CHANNEL_0`），`A1/B1` 为方向/制动 |
| 右轮 M2（内排）`P2 / A2 / B2` | `GPIO26 / GPIO27 / GPIO13` | `P2` 为 PWM（`LEDC_CHANNEL_1`），`A2/B2` 为方向/制动 |
| 外排 CN1 第 1 针 `V` / 第 5 针 `G` | `3V3 / GND` | CN1 `V` 为隔离输入侧供电，须与逻辑电平 3.3 V 一致；内排第 6 和 X 针留空 |
| 物理急停跳线 | `GPIO19 ↔ GND` | 启用内部上拉；正常短接 GND，断开即触发急停 |
| 状态指示灯 | `GPIO2` | 板载 LED：手柄接管常亮；跳线急停开路以 200 ms 半周期闪烁 |
| UART0 TX / RX | `GPIO1 / GPIO3` | 115200 8N1，与上位机 USB-UART 通信 |

> **安全与接线注意**：
> - 电机主电源接驱动器 `P+` / `P−`；更换线束前务必先断开电机主电源，并确认无旧版将 `GPIO32` 接地的线束（当前 `GPIO32` 为左轮 PWM）。
> - 驱动器输入端下拉，保证 ESP32 复位时 `A/B` 双低抱闸。固件定义正向为 `A` 高 `B` 低、反向为 `A` 低 `B` 高；整车左右极性可通过 ROS 参数 `left_sign` / `right_sign`（`+1` / `-1`）适配。
> - 双低抱闸、双高滑行，两种模式下均拉低 PWM；**换向（正转 ↔ 反转）前强制抱闸等待 40 ms**（`REVERSE_PAUSE_US=40000`）。默认 PWM 频率为 `20000 Hz`，可在 `idf.py menuconfig` → **Wheelchair base controller**（[Kconfig.projbuild](main/Kconfig.projbuild)）中调整。

---

## 2. 固件构建与烧录

### 构建固件（Ubuntu / WSL2 ESP-IDF 环境）

```bash
cd /path/to/autowheel-nav/firmware/base_controller
source /path/to/esp-idf/export.sh
idf.py build
idf.py merge-bin
```

同时确保 ROS 2 控制包已编译：

```bash
cd /path/to/autowheel-nav
source /opt/ros/jazzy/setup.bash
colcon build --packages-select autowheel_control --cmake-args -DCMAKE_BUILD_TYPE=Release
```

### 烧录到 ESP32

烧录前先停止占用对应串口的服务（如在实车主机上执行 `sudo systemctl stop autowheel-base.service`）：

- **Linux（直接在车载主机或本机串口烧录）**：
  ```bash
  idf.py -p /dev/ttyUSB0 flash
  ```
- **Windows（使用 `esptool` 烧录合并镜像 `build/merged-binary.bin`，将 `COMx` 替换为实际端口）**：
  ```powershell
  uv tool run --from "esptool>=4.8,<5" esptool --chip esp32 --port COMx --before default_reset --after hard_reset write_flash 0x0 path\to\merged-binary.bin
  ```
  若自动复位进入下载模式失败（返回 `Wrong boot mode`），可按住开发板 `BOOT` 键、短按 `EN/RST` 后松开 `BOOT`，并将 `--before default_reset` 改为 `--before no_reset` 重试。

烧录完成后，如使用常驻服务别忘了恢复：`sudo systemctl start autowheel-base.service`。

---

## 3. ROS 2 独立调试

在已配置 `scripts/real_sensors_env.sh` 的环境中，可脱离工作台单独启动底盘节点调试（默认限幅 `max_duty=0.25`，支持本地串口或 TCP 串口桥）：

```bash
cd /path/to/autowheel-nav
source /opt/ros/jazzy/setup.bash
source install/setup.bash
AUTOWHEEL_DESKTOP_SERVICE=1 source scripts/real_sensors_env.sh

# 方式 A：直连本地串口（推荐）
ros2 run autowheel_control real_base --ros-args -p serial_port:=/dev/serial/by-id/<esp32_uart>

# 方式 B：通过外部 TCP 串口桥连接
ros2 run autowheel_control real_base --ros-args -p host:=127.0.0.1 -p port:=17006
```

调试要点：
- **急停与状态话题**：`/vehicle/base_connected` 表示串口握手状态；`/vehicle/motor_state` 报告 `DISCONNECTED`、`ESTOP_OPEN`（跳线开路）、`BRAKE`、`COAST`、`DRIVE` 或 `MIXED`；`/vehicle/stop_latched` 与服务 `/vehicle/stop`（`std_srvs/srv/SetBool`）用于在 ROS 侧软件锁存/解除急停。
- **开环占空比测试**：架空驱动轮后可向 `/pwm`（`geometry_msgs/Twist`：`linear.x` 为直行占空比、`angular.z` 为差速占空比）发送小幅测试指令；`/cmd_vel` 速度接口依赖校准后的 `track_m` 与 `calibration_file` 前馈曲线，`/duty/left` 与 `/duty/right` 实时回传 ESP32 实际施加的归一化占空比。

---

## 4. 串口通信协议

串口参数为 **115200 8N1**，ROS 端约每 20 ms 发送一帧，同一时刻最多等待一帧回执（超时 300 ms；ESP32 上电或超过 **150 ms** 未收到有效帧时自动进入滑行/停转保护）。

- **帧格式**：
  - 上行命令：`C,<seq>,<mode>,<left>,<right>*<CRC16>\n`
  - 下行回执：`S,<seq>,<mode>,<left>,<right>*<CRC16>\n`
  - `<seq>` 为 0–65535 无符号整数；`<CRC16>` 为 `*` 前全部字节的 **CRC-16/CCITT-FALSE**（4 位大写十六进制）。
- **命令模式 `<mode>`**（命令字母为小写 `b/c/d/u` 时点亮 `GPIO2` 状态灯，用于手柄接管提示）：
  - `B`（Brake）：双轮抱闸，`left=0, right=0`
  - `C`（Coast）：双轮滑行，`left=0, right=0`
  - `D`（Drive）：带 NVS 配平系数的占空比驱动，`left/right ∈ [-1000, +1000]`
  - `U`（Untrimmed Drive）：绕过 NVS 配平的原始占空比驱动（用于油门/配平标定），`left/right ∈ [-1000, +1000]`
  - `T`（Write Trim）：将左右轮千分比配平写入 ESP32 NVS 并回执，`left/right ∈ [500, 1500]`
  - `Q`（Query Trim）：查询当前 NVS 存储的左右轮配平值，`left=0, right=0`
- **回执模式 `<mode>`**：
  - `B / C / D / U`：当前实际输出模式及经换向延时/限幅后的实际占空比（换向等待期间占空比可能为 `0`）
  - `E`：物理急停跳线（`GPIO19`）处于开路状态，双轮强制抱闸，回执 `0,0`
  - `T`：返回当前生效的左右轮 NVS 配平千分比（`[500, 1500]`）
