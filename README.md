# slimevr-tracker

掌控板系列（ESP32-S3 / ESP32 + QMI8658C）的**原生 WiFi SlimeVR 追踪器**固件。
板子直接向 SlimeVR Server 说标准 UDP 协议，无线独立工作，**不需要 PC 桥接**。

```
QMI8658C --I2C--> Mahony 融合(Z-up, 500Hz) --Z-up 直出--> WiFi UDP 6969(100Hz)--> SlimeVR Server
```

## 仓库结构

两块板子共用同一套核心，差异只在板级初始化：

```
slimevr-tracker/
├── common/                  公共库 slimevr-core
│   └── src/
│       ├── imu.rs           QMI8658C 驱动（两板同一颗，0x6B/0x6A 自适应）
│       ├── fusion.rs        Mahony（Z-up 直出）+ 零偏跟踪
│       ├── protocol.rs      SlimeVR 包编解码
│       ├── tracker.rs       UDP 发现 / 握手 / 发送状态机
│       ├── wifi.rs          STA 连接与重连
│       ├── config.rs        NVS 配置（支持编译期注入 WiFi 凭据）
│       ├── console.rs       串口命令行封装（字节源由板级实现）
│       └── app.rs           静止校准、500 Hz 主循环、命令、状态日志、诊断
├── boards/
│   ├── esp32s3/             掌控板 3.0（ESP32-S3）
│   │   ├── src/main.rs      引脚 / I2C 1 MHz / 无命令行 / 启动流程
│   │   ├── .cargo/config.toml   target=xtensa-esp32s3-espidf, target-dir=F:/bt
│   │   ├── sdkconfig.defaults   16MB flash、USB-JTAG 控制台
│   │   └── partitions.csv       4MB factory
│   └── esp32/               掌控板 2.0（ESP32-D0WDQ6）
│       ├── src/main.rs      引脚 / I2C 400 kHz / 启动流程
│       ├── src/console.rs   UART0 字节源（CH9102 转 USB）
│       ├── src/led.rs       WS2812 关灯（RMT driver_ng，GPIO17）
│       ├── src/beep.rs      蜂鸣器（LEDC 2.7kHz，GPIO16）
│       ├── .cargo/config.toml   target=xtensa-esp32-espidf, target-dir=F:/bt32
│       ├── sdkconfig.defaults   8MB flash、UART0 控制台
│       └── partitions.csv       3MB factory
├── tools/provision.py       配网 / 监视 / 占口保护
└── Cargo.toml               workspace
```

## 硬件对照

| 项 | 掌控板 3.0（ESP32-S3） | 掌控板 2.0（ESP32） |
| --- | --- | --- |
| flash | 16 MB | 8 MB |
| IMU | QMI8658C @0x6B，SCL=GPIO43 / SDA=GPIO44，1 MHz | QMI8658C @0x6B，SCL=GPIO22 / SDA=GPIO23，400 kHz |
| 量程 | 加速度 ±8 g，陀螺 ±2048 dps，ODR 940 Hz，片内低通 | 同左 |
| 采样/融合 | 500 Hz（2x 过采样） | 同左 |
| 发送 | 100 Hz 旋转 + 1 Hz 心跳/传感器信息 | 同左 |
| 控制台 | USB-Serial-JTAG（驱动会 ISR 风暴，**命令行停用**，只输出日志） | UART0（CH9102 转 USB），命令可用 |
| 板载外设 | — | P7=GPIO17 WS2812 ×3（上电关灯）、P6=GPIO16 无源蜂鸣器 |
| 禁用引脚 | — | P8=GPIO26、P9=GPIO25 外接功放，固件不使用 |

姿态约定：内部融合世界系 **Z 朝上**（经典 Mahony 约定，与旧项目一致），四元数 `[x,y,z,w]`
表示机体→世界旋转；**上线直出 Z-up**（`quat()`），不做坐标系转换，协议字节不变。
`quat_y_up()`（左乘 R_x(-90°)，等价旧桥接 `QUAT_Z_TO_Y`）保留作参考，当前未使用。
注意：Server 按 Y-up 解释数据，直出 Z-up 时骨架会带固定 90° 俯仰差，需佩戴校准吸收。
佩戴方向不做任何假设，由 Server 的 mounting reset 对齐；yaw 由 Server 的 yaw reset 对齐。

## 编译 / 烧录

依赖：espup 0.19（Xtensa Rust 1.97）、ESP-IDF v5.5（`~/.espressif`）、esptool（Python310\Scripts）。
crates 走 rsproxy.cn 镜像，IDF 工具走 dl.espressif.cn。

公共环境变量（每个新 shell 必设；`IDF_PATH` 让 esp-idf-sys 用本地 IDF，避免构建时访问 GitHub）：

```powershell
$env:IDF_GITHUB_ASSETS='dl.espressif.cn/github_assets'
$env:LIBCLANG_PATH='C:\Users\Admin\.rustup\toolchains\esp\xtensa-esp32-elf-clang\esp-clang\bin\libclang.dll'
$env:IDF_PATH='C:\Users\Admin\.espressif\esp-idf\v5.5'
$env:PATH='C:\Users\Admin\.rustup\toolchains\esp\xtensa-esp-elf\bin;C:\Users\Admin\.cargo\bin;C:\Users\Admin\AppData\Local\Programs\Python\Python310;C:\Users\Admin\AppData\Local\Programs\Python\Python310\Scripts;' + $env:PATH
```

**必须进入对应板子目录编译**（`.cargo/config.toml` 在各自目录里，决定 target / MCU / target-dir / sdkconfig）：

```powershell
# 掌控板 3.0（ESP32-S3）
cd boards\esp32s3; cargo build --release      # 产物 F:\bt\xtensa-esp32s3-espidf\release\

# 掌控板 2.0（ESP32）
cd boards\esp32;   cargo build --release      # 产物 F:\bt32\xtensa-esp32-espidf\release\
```

3.0 无串口命令行，WiFi 凭据用环境变量在编译时注入（NVS 里有值仍然优先）：

```powershell
$env:SLIMEVR_WIFI_SSID='<ssid>'; $env:SLIMEVR_WIFI_PASS='<password>'; cargo build --release
```

**注意**：`.cargo/config.toml` 里 `ESP_IDF_SDKCONFIG_DEFAULTS` 与 `sdkconfig.defaults`
里的分区表路径都是绝对路径，换机器/改目录要一起改，否则分区表会静默退回 1 MB 默认表。

烧录（esptool；bootloader.bin / partition-table.bin 在 release 根目录）：

```powershell
# 掌控板 3.0（bootloader 在 0x0，16MB DIO）
$r = "F:\bt\xtensa-esp32s3-espidf\release"
esptool --chip esp32s3 elf2image -o F:\bt\app.bin -fm dio -ff 80m -fs 16MB "$r\slimevr-tracker"
esptool --port COMx --chip esp32s3 --baud 921600 write-flash `
  0x0 "$r\bootloader.bin" 0x8000 "$r\partition-table.bin" 0x10000 F:\bt\app.bin

# 掌控板 2.0（bootloader 在 0x1000，8MB DIO）
$r = "F:\bt32\xtensa-esp32-espidf\release"
esptool --chip esp32 elf2image -o F:\bt32\app.bin -fm dio -ff 80m -fs 8MB "$r\slimevr-tracker"
esptool --port COMx --chip esp32 --baud 921600 write-flash `
  0x1000 "$r\bootloader.bin" 0x8000 "$r\partition-table.bin" 0x10000 F:\bt32\app.bin
```

之后只改固件时可只烧 `0x10000` 的 app。烧录前确保串口空闲（先停掉占口的 provision.py / Server）。

## 配网

- **掌控板 2.0**：NVS 无凭据时进入配网模式，可用 `tools/provision.py` 或串口命令。
- **掌控板 3.0**：命令行停用，只能编译期注入 `SLIMEVR_WIFI_SSID` / `SLIMEVR_WIFI_PASS`。

```powershell
python tools\provision.py          # 交互式：输入 SSID/密码，板子保存后自动连接（2.0 用）
python tools\provision.py --monitor  # 只看日志
python tools\provision.py --cmd "status"
```

串口命令（2.0，115200，`\n` 结尾）：

| 命令 | 作用 |
| --- | --- |
| `wifi <SSID> <密码>` | 保存凭据（密码可含空格）；配网阶段立即生效，运行阶段重启生效 |
| `server <IP>` / `server auto` | 固定 Server 地址 / 恢复广播发现（立即生效） |
| `pos <名称\|编号>` | 佩戴位置提示：waist=5 chest=4 hip=6 left_foot=11 等（立即生效） |
| `status` | 打印连接状态、MAC、四元数、零偏 |
| `diag` | 采 500 样本打印陀螺/加计每轴均值与标准差、模长统计（排查传感器数据） |
| `beep [ms]` | 蜂鸣器响 ms 毫秒（默认 300，仅 2.0） |
| `reboot` | 重启 |

## Server 端配置

1. 启动日志会打印 WiFi MAC，把它加入
   `%APPDATA%\dev.slimevr.SlimeVR\vrconfig.yml` 的 `knownDevices`
   （v21 起未知 MAC 只进 GUI 的"未知设备"列表，不回握手包）。
2. Server 与板子须在同一局域网。板子默认向 `255.255.255.255:6969` 广播发现，
   握手成功后锁定 Server 地址；也可用 `server <IP>` 固定。
3. GUI 里给追踪器分配身体部位，做 mounting reset / yaw reset。

## 已知事项

- **3.0 的 USB-Serial-JTAG 驱动会引发 ISR 风暴**（`usb_serial_jtag_isr_handler_default` 反复进入，
  CPU0 卡在中断里，NVS 初始化推进不下去 → `Interrupt wdt timeout on CPU0` 无限重启），
  所以 3.0 不安装该驱动、不提供命令行；日志仍走默认控制台输出。
- **DTR/RTS 复位是 USB-Serial-JTAG 硬件行为，固件无法禁用。**
  SlimeVR Server 会自动打开串口并拉低 DTR 把板子按住复位。
  正常 VR 使用：板子电池供电、不插 USB，无此问题。
- WiFi 已关省电（`CONFIG_ESP_WIFI_PS_NONE` + 运行时 `esp_wifi_set_ps`），避免持续 UDP 断流。
- 6 轴融合 yaw 无绝对参考，长时间会漂；用 Server 的 yaw reset 纠正。
  板载 MMC5603NJ 磁力计（0x30）未接入，后续可做 200 Hz yaw 修正。
- 静止校准：上电放稳，用**块内方差**判静止（与零偏大小无关），连续 0.5 s 静止后
  取均值定零偏 + 重力定倾角；15 s 超时兜底（均值零偏 + 当前姿态）。
- 在线零偏：静止判据（残差 <2.5 dps 且 |a|≈1g）下以 20 s 时间常数缓慢跟踪。

## 关键实现要点（调试教训）

1. **QMI8658 初始化必须"先关后开"**：`CTRL7(0x08)=0x00` → 20 ms → 配 `CTRL1/2/3/5`
   → 20 ms → `CTRL7=0x03` → 50 ms。QMI8658 是独立芯片，MCU 复位不会复位它；
   上一份固件可能已使能传感器，在使能状态下改量程/ODR 会锁死陀螺输出（读到 garbage）。
2. **CTRL1 必须写 0x60（含 bit6 地址自动递增）**，不是 0x20。少了 bit6，从 0x35
   突发读 12 字节会反复读同一寄存器，表现为**三轴读数完全相同**。配合小端解析。
3. **Mahony 重力参考是 R^T·e_z（旋转矩阵第三行），不是 R·e_z（第三列）**。
   q 表示机体→世界，要把世界 up 转进机体系与实测重力比较；写反会让姿态收敛到
   错误平衡点（静止 tilt 卡在 ~11°）。Z-up 下 `v=[2(xz-wy), 2(yz+wx), 1-2(x²+y²)]`。
4. **100 Hz 发送按迭代驱动**（500 Hz 主循环每 5 次发一次），不要再叠加"距上次 ≥10 ms"
   时间门控——两者会因循环抖动互相打架，把速率压到 70~90 Hz。
5. 陀螺偶发刷新毛刺（diag 见过瞬时 16 dps），方差判静止 + 在线零偏可吸收。
6. **2.0 关灯用 RMT driver_ng**（40 MHz 分辨率，bit0=16/34 tick、bit1=32/18 tick，发 9 字节全 0）：
   legacy RMT 在 IDF 5.5 默认会 `abort`；GPU/CPU 主频不定（160 MHz）时 bit-bang 会算错时序把灯刷白。
   ESP32 上 `rmt_transmit_config_t.loop_count` 只能为 0。
7. **2.0 的 I2C 引脚固定，不做自动扫描**：P8/P9 外接功放、P6/P7 是蜂鸣器和灯，
   盲扫会把脉冲打进功放和灯珠。

## 文件

- `common/src/`：公共核心（见上）
- `boards/esp32s3/src/main.rs`：掌控板 3.0 板级初始化
- `boards/esp32/src/`：掌控板 2.0 板级初始化 + LED / 蜂鸣器 / UART0 控制台
- `tools/provision.py`：配网 / 监视 / 占口保护