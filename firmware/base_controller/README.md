# 轮椅底盘串口控制

每个轮子用两个 GPIO 控制方向和制动，一个 LEDC 输出调速。Windows 通过 COM 与 TCP 双向桥接，ROS 2 底盘节点在 WSL 运行。

| D50A 的 CN1 或停机回路 | ESP32 针脚 |
| --- | --- |
| 左轮 M1（外排）`P1 / A1 / B1` | `P32 / P33 / P25` |
| 右轮 M2（内排）`P2 / A2 / B2` | `P26 / P27 / P13` |
| 外排 CN1 第 1 针 `V` | 右排第 1 针 3V3 |
| 外排 CN1 第 5 针 `G` | 右排第 14 针 GND |
| 停机跳线 | 左排第 8 针 P19 ↔ 相邻的第 7 针 GND |
| UART0 TX / RX | `1 / 3` |

CN1 的 `V` 给隔离输入侧供电，须与 `P/A/B` 的逻辑高电平一致。本车使用 3.3 V，CN1 只接外排第 1 和第 5 针供电，内排第 6 和 X 针留空。ESP32 的左右排按针尖朝上、USB 朝下时区分，排内位置从上往下数。驱动器的电机主电源接 `P+` 和 `P−`。更换旧线束时，先断开电机主电源并移走原来接地的 `P32` 停机线，因为 `P32` 现在是左轮 PWM。

驱动器输入端下拉，保证 ESP32 复位时 A/B 双低。固件的正向为 A 高 B 低，反向为 A 低 B 高。D50A 将 A 高 B 低标为反转，整车前进方向按实际电机接线及左右极性核对。独立的 PWM 脚输出占空比。双低抱闸、双高滑行，这两种模式都把 PWM 拉低。切换方向前至少抱闸 40 ms。默认 PWM 为 20 kHz，在 `idf.py menuconfig` 的 **Wheelchair base controller** 中可调。使用板载 USB-UART 时核对 USB 供电与驱动板 MCU 电源的隔离方式。

GPIO19 启用内部上拉。正常运行时用一根短跳线将 P19 与相邻 GND 接通，拔掉跳线时 GPIO 中断直接把两轮 A/B 拉低并锁存，PWM 随后归零。上电时跳线开路也会锁存。重新插回后，用 `/vehicle/stop` 的 `SetBool false` 解除，ESP32 确认后接受新的驱动命令。状态话题 `/vehicle/motor_state` 对应 `ESTOP_OPEN` 和 `ESTOP_LATCHED`。

## 构建和烧录

在 WSL 构建原版 ESP32 固件和 ROS 2 控制包。

```bash
cd ~/nav-car-sim/firmware/base_controller
source ~/esp/v5.5.1/esp-idf/export.sh
idf.py build
idf.py merge-bin
cd ~/nav-car-sim
source /opt/ros/jazzy/setup.bash
colcon build --packages-select nav_car_control
```

先退出占用 COM 口的实车环境。对支持自动复位的 USB 串口桥，从 Windows 运行 esptool。它通过 DTR/RTS 进入 ESP32 ROM 下载模式，写入并验证合并镜像后重启。下例把 `COM6` 和镜像路径换成实际值。

```powershell
$image = '\\wsl.localhost\Ubuntu-24.04\home\setsuna\nav-car-sim\firmware\base_controller\build\merged-binary.bin'
uv tool run --from 'esptool>=4.8,<5' esptool --chip esp32 --port COM6 --before default_reset --after hard_reset write_flash 0x0 $image
```

如果返回 `Wrong boot mode`，按住 BOOT，点按 EN/RST，再松开 BOOT。重试上面的命令时将 `--before default_reset` 改为 `--before no_reset`。 [Espressif ROM 下载模式](https://docs.espressif.com/projects/esptool/en/release-v4/esp32/advanced-topics/boot-mode-selection.html)

## QEMU 联调

在 WSL 的 ESP-IDF 环境安装 Espressif QEMU。Ubuntu 还需要安装系统依赖。 [Espressif QEMU 指南](https://docs.espressif.com/projects/esp-idf/en/v5.5/esp32/api-guides/tools/qemu.html)

```bash
sudo apt-get install -y libgcrypt20 libglib2.0-0t64 libpixman-1-0 libsdl2-2.0-0 libslirp0
source ~/esp/v5.5.1/esp-idf/export.sh
python "$IDF_PATH/tools/idf_tools.py" install qemu-xtensa
```

在启动台选择「硬件 → ESP32 QEMU → 启动并连接 QEMU」。工作台编译普通固件，在当前环境的日志目录中生成一份 SPI Flash 镜像，运行 QEMU，随后让 /real_base 连接其 UART0 的 WSL 回环地址 127.0.0.1:17007。状态面板在校验通过并收到 ESP32 回执后显示「已握手」。ESP-IDF 路径可通过 NAV_CAR_ESP_IDF 指定。

勾选「连接实物传感器」可同时启动三维雷达、N10、H30 和 G60。在 QEMU 模式下可查看实物传感器状态，车体运动、标定、建图和导航仍需实体底盘。验证 GPIO 电平、PWM 波形和物理急停跳线请使用开发板。

## 实物联调

在启动台的「硬件」区选择「USB 串口」、ESP32 的 COM 口和实物传感器，再点「连接实车」。已有 TCP 桥时可在同一入口填写实际地址。手动联调也可在 Windows PowerShell 启动底盘桥。将 COM7 换成实际端口。

```powershell
powershell.exe -NoProfile -File .\scripts\win_base_bridge.ps1 -Port COM7
```

在已有 Windows 回环连通的 WSL 环境中启动底盘节点。使用实机 ROS 域，避免仿真和底盘使用同一组控制话题。

```bash
cd ~/nav-car-sim
source /opt/ros/jazzy/setup.bash
source install/setup.bash
source scripts/real_sensors_env.sh
ros2 run nav_car_control real_base
```

底盘默认锁存抱闸。看到 `/vehicle/base_connected` 为 true 后，可用 `/vehicle/stop` 的 `SetBool false` 解除锁存。架空初测可发布 `/pwm`，使用 `linear.x` 和 `angular.z` 分别表示直行占空比和差速占空比。默认限幅 `max_duty=0.25`，左右极性用 `left_sign`、`right_sign` 配置。速度接口 `/cmd_vel` 需要实车的 `calibration_file` 和实测 `track_m`。节点复用项目的前馈曲线，`/duty/left`、`/duty/right` 报告 ESP32 回执的占空比。断线重连后须重新解除锁存。

## 串口帧

串口为 115200 8N1，ROS 端每 20 ms 尝试发送一帧，同一时间最多等待一条回执。格式为 ASCII `C,seq,mode,left,right*CRC\n`，回执以 `S` 开头。序号为无符号 16 位整数，占空比范围为 ±1000，CRC 为星号前字节的 CRC-16/CCITT-FALSE，编码为 4 位十六进制。模式 `B` 为制动，`C` 为滑行，`D` 为驱动，`R` 为解除跳线急停锁存。ESP32 在启动或 150 ms 收不到有效命令后回到双低，常规握手使用 `B` 帧。握手前收到驱动或滑行请求，回执模式为 `L`。跳线开路回执为 `E`，插回但仍锁存为 `H`，插回后收到 `R` 才解除并回执 `B`。回执里的占空比表示实际选择的输出，换向等待期间可能为零。
