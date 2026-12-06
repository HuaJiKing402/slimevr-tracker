# slimevr-tracker

掌控板 3.0（ESP32-S3 + QMI8658C）的**原生 WiFi SlimeVR 追踪器**固件。
板子直接向 SlimeVR Server 说标准 UDP 协议，无线独立工作，**不需要 PC 桥接**。

```
QMI8658C --I2C(1MHz)--> Mahony 融合(Z-up, 500Hz) --Z-up 直出--> WiFi UDP 6969(100Hz)--> SlimeVR Server
```

## 为什么是自研固件

官方 SlimeVR 固件的 `SensorTypeID` 只支持 MPU/BNO/BMI/ICM/LSM 系列，**没有 QMI8658**。
本工程自行实现 SlimeVR 协议（布局对照 SlimeVR-Tracker-ESP 源码，经 Server v21.1.0 实测验证），
握手时借用 ICM45686 的 ID（同为软融合 6 轴），Server 按普通旋转追踪器对待。

## 硬件

| 项 | 值 |
| --- | --- |
| 主控 | ESP32-S3（QFN56 v0.2），16 MB flash |
| IMU | QMI8658C，I2C 0x6B，SCL=GPIO43 / SDA=GPIO44，总线 1 MHz |
| 量程 | 加速度 ±8 g，陀螺 ±2048 dps，ODR 940 Hz（6DOF 同档），片内低通 |
| 采样/融合 | 500 Hz（2x 过采样） |
| 发送 | 100 Hz 旋转 + 1 Hz 心跳/传感器信息 |
| 控制台 | 原生 USB（USB-Serial-JTAG），GPIO43/44 被 I2C 占用故不用 UART0 |

姿态约定：内部融合世界系 **Z 朝上**（经典 Mahony 约定，与旧项目一致），四元数 `[x,y,z,w]`
表示机体→世界旋转；**上线直出 Z-up**（`quat()`），不做坐标系转换，协议字节不变。
`quat_y_up()`（左乘 R_x(-90°)，等价旧桥接 `QUAT_Z_TO_Y`）保留作参考，当前未使用。
注意：Server 按 Y-up 解释数据，直出 Z-up 时骨架会带固定 90° 俯仰差，需佩戴校准吸收。
佩戴方向不做任何假设，由 Server 的 mounting reset 对齐；yaw 由 Server 的 yaw reset 对齐。

## 编译 / 烧录

依赖：espup 0.19（Xtensa Rust 1.97）、ESP-IDF v5.5（`~/.espressif`）、esptool（Python310\Scripts）。
crates 走 rsproxy.cn 镜像，IDF 工具走 dl.espressif.cn。

```powershell
$env:IDF_GITHUB_ASSETS='dl.espressif.cn/github_assets'
$env:LIBCLANG_PATH='C:\Users\Admin\.rustup\toolchains\esp\xtensa-esp32-elf-clang\esp-clang\bin\libclang.dll'
$env:PATH='C:\Users\Admin\.rustup\toolchains\esp\xtensa-esp-elf\bin;C:\Users\Admin\.cargo\bin;C:\Users\Admin\AppData\Local\Programs\Python\Python310;C:\Users\Admin\AppData\Local\Programs\Python\Python310\Scripts;' + $env:PATH
cd F:\Codes\builtin\slimevr-tracker
cargo build --release
```

构建产物在短路径 `F:/bt`（esp-idf-sys 的 Windows out_dir 88 字符限制）。
**注意**：`.cargo/config.toml` 里 `ESP_IDF_SDKCONFIG_DEFAULTS` 与 `sdkconfig.defaults`
里的分区表路径都是绝对路径，换机器/改目录要一起改，否则分区表会静默退回 1 MB 默认表。

烧录（esptool；bootloader.bin / partition-table.bin 直接在 release 根目录）：

```powershell
$r = "F:\bt\xtensa-esp32s3-espidf\release"
# ELF → app 镜像
esptool --chip esp32s3 elf2image -o F:\bt\app.bin -fm dio -ff 80m -fs 16MB "$r\slimevr-tracker"
# 首次全量烧（S3 bootloader 在 0x0）；之后只改固件可只烧 0x10000
esptool --port COM9 --chip esp32s3 --baud 921600 write-flash `
  0x0 "$r\bootloader.bin" 0x8000 "$r\partition-table.bin" 0x10000 F:\bt\app.bin
```

烧录前确保 COM9 空闲（先停掉占口的 provision.py / Server）。

## 配网

固件启动后若 NVS 无 WiFi 凭据，进入配网模式。用配套工具（密码不进聊天记录）：

```powershell
python tools\provision.py          # 交互式：输入 SSID/密码，板子保存后自动连接
python tools\provision.py --monitor  # 只看日志
python tools\provision.py --cmd "status"
```

串口命令（115200，`\n` 结尾）：

| 命令 | 作用 |
| --- | --- |
| `wifi <SSID> <密码>` | 保存凭据（密码可含空格）；配网阶段立即生效，运行阶段重启生效 |
| `server <IP>` / `server auto` | 固定 Server 地址 / 恢复广播发现（立即生效） |
| `pos <名称\|编号>` | 佩戴位置提示：waist=5 chest=4 hip=6 left_foot=11 等（立即生效） |
| `status` | 打印连接状态、MAC、四元数、零偏 |
| `diag` | 采 500 样本打印陀螺/加计每轴均值与标准差、模长统计（排查传感器数据） |
| `reboot` | 重启 |

## Server 端配置

1. 启动日志会打印 WiFi MAC，把它加入
   `%APPDATA%\dev.slimevr.SlimeVR\vrconfig.yml` 的 `knownDevices`
   （v21 起未知 MAC 只进 GUI 的"未知设备"列表，不回握手包）。
2. Server 与板子须在同一局域网。板子默认向 `255.255.255.255:6969` 广播发现，
   握手成功后锁定 Server 地址；也可用 `server <IP>` 固定。
3. GUI 里给追踪器分配身体部位，做 mounting reset / yaw reset。

## 已知事项

- **DTR/RTS 复位是 USB-Serial-JTAG 硬件行为，固件无法禁用。**
  SlimeVR Server 会自动打开串口并拉低 DTR 把板子按住复位。
  正常 VR 使用：板子电池供电、不插 USB，无此问题。
  插 USB 调试时：运行 `python tools\provision.py --monitor` 占住端口即可阻止 Server 抢口。
- WiFi 已关省电（`CONFIG_ESP_WIFI_PS_NONE` + 运行时 `esp_wifi_set_ps`），避免持续 UDP 断流。
- 6 轴融合 yaw 无绝对参考，长时间会漂；用 Server 的 yaw reset 纠正。
  板载 MMC5603NJ 磁力计（0x30）未接入，后续可做 200 Hz yaw 修正。
- 静止校准：上电放稳，用**块内方差**判静止（与零偏大小无关），连续 0.5 s 静止后
  取均值定零偏 + 重力定倾角；15 s 超时兜底（均值零偏 + 当前姿态）。
- 在线零偏：静止判据（残差 <2.5 dps 且 |a|≈1g）下以 20 s 时间常数缓慢跟踪。

## 关键实现要点（调试教训）

1. **QMI8658 初始化必须"先关后开"**：`CTRL7(0x08)=0x00` → 20 ms → 配 `CTRL1/2/3/5`
   → 20 ms → `CTRL7=0x03` → 50 ms。QMI8658 是独立芯片，ESP32 复位不会复位它；
   上一份固件可能已使能传感器，在使能状态下改量程/ODR 会锁死陀螺输出（读到 garbage）。
2. **CTRL1 必须写 0x60（含 bit6 地址自动递增）**，不是 0x20。少了 bit6，从 0x35
   突发读 12 字节会反复读同一寄存器，表现为**三轴读数完全相同**。配合小端解析。
3. **Mahony 重力参考是 R^T·e_z（旋转矩阵第三行），不是 R·e_z（第三列）**。
   q 表示机体→世界，要把世界 up 转进机体系与实测重力比较；写反会让姿态收敛到
   错误平衡点（静止 tilt 卡在 ~11°）。Z-up 下 `v=[2(xz-wy), 2(yz+wx), 1-2(x²+y²)]`。
   上线四元数 = `s·[x-w, y+z, z-y, w+x]`（s=√0.5，即左乘 R_x(-90°)）。
4. **100 Hz 发送按迭代驱动**（500 Hz 主循环每 5 次发一次），不要再叠加"距上次 ≥10 ms"
   时间门控——两者会因循环抖动互相打架，把速率压到 70~90 Hz。
5. 陀螺偶发刷新毛刺（diag 见过瞬时 16 dps），方差判静止 + 在线零偏可吸收。

## 实测验证（2026-12-07，Server v21.1.0）

| 指标 | 数值 |
| --- | --- |
| 采样率 | 500/s 稳定 |
| 旋转发送 | 100/s |
| I2C 读错误 | 0 |
| 静止 tilt | 0.0~0.2° |
| 陀螺零偏 | (1.74, 0.61, 0.17) dps（在线收敛） |
| 合加速度 | 1.002 g |
| Server | `Sensor 0 ... status: 1`，`mag NOT_SUPPORTED`，持续收旋转 |

## 文件

- `src/main.rs`：启动流程 + 500 Hz 主循环 + 串口命令
- `src/imu.rs`：QMI8658 驱动
- `src/fusion.rs`：Mahony（Z-up 直出）+ 零偏跟踪
- `src/protocol.rs`：SlimeVR 包编解码
- `src/tracker.rs`：UDP 发现/握手/发送状态机
- `src/wifi.rs`：STA 连接与重连
- `src/config.rs`：NVS 配置
- `src/console.rs`：USB 串口命令输入
- `tools/provision.py`：配网 / 监视 / 占口保护