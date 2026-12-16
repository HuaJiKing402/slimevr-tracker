//! slimevr-tracker：掌控板 3.0（ESP32-S3 + QMI8658C）原生 WiFi SlimeVR 追踪器。
//!
//! 数据链路：QMI8658 --I2C--> Mahony(Z-up) --直出 Z-up--> UDP 6969 --> SlimeVR Server
//! 单主循环：500 Hz 采样/融合，100 Hz 发送旋转（见 `slimevr_core::app`）。
//! 无 PC 桥接、无 USB 数据依赖；正常使用时电池供电即可。
//!
//! 本文件只保留掌控板 3.0 的板级部分：引脚 / I2C 速率 / 串口 / 启动流程。
//! 公共逻辑（IMU 驱动、融合、协议、网络、主循环、命令）在 `common/`。

use std::time::Duration;

use esp_idf_hal::i2c::{I2cConfig, I2cDriver};
use esp_idf_hal::peripherals::Peripherals;
use esp_idf_hal::units::Hertz;
use esp_idf_svc::eventloop::EspSystemEventLoop;
use esp_idf_svc::log::EspLogger;
use esp_idf_svc::nvs::{EspDefaultNvsPartition, EspNvs};

use slimevr_core::{app, config, console, fusion, imu, wifi};

/// 掌控板 3.0：SDA=GPIO44、SCL=GPIO43（P20/P19），总线 1 MHz。
const I2C_HZ: u32 = 1_000_000;
/// QMI8658C 默认地址（驱动内部会在 0x6B/0x6A 间自动确认）。
const IMU_ADDR: u8 = 0x6B;

fn main() {
    esp_idf_svc::sys::link_patches();
    EspLogger::initialize_default();
    log::info!("=== slimevr-tracker 1.0 (掌控板 3.0 / ESP32-S3 + QMI8658C) ===");

    let peripherals = Peripherals::take().unwrap();
    // 本板 USB-Serial-JTAG 驱动会引发 ISR 风暴，命令行停用，只输出日志
    log::info!("控制台: USB-JTAG 驱动不安装（避免 ISR 风暴），仅输出日志");
    let mut console = console::Console::new(console::NoInput);

    let nvs_part = EspDefaultNvsPartition::take().unwrap();
    let nvs = EspNvs::new(nvs_part.clone(), "cfg", true).unwrap();
    let mut cfg = config::load(&nvs);
    let sysloop = EspSystemEventLoop::take().unwrap();

    // ---- IMU 初始化（失败重试）----
    let i2c = I2cDriver::new(
        peripherals.i2c0,
        peripherals.pins.gpio44, // SDA
        peripherals.pins.gpio43, // SCL
        &I2cConfig::new().baudrate(Hertz(I2C_HZ)),
    )
    .unwrap();
    let mut imu = imu::Qmi8658::new(i2c, IMU_ADDR);
    loop {
        match imu.init() {
            Ok(()) => {
                log::info!(
                    "QMI8658C 就绪 @0x{:02X}: ±8g / ±2048dps / ODR 940Hz",
                    imu.addr()
                );
                break;
            }
            Err(e) => {
                log::warn!("IMU 初始化失败: {e}，1s 后重试");
                app::idle_wait(&mut console, &nvs, &mut cfg, Duration::from_secs(1));
            }
        }
    }

    // ---- 配网（NVS 无凭据时取编译期注入的默认值）----
    while cfg.ssid.is_empty() {
        log::info!("未配置 WiFi。构建时用环境变量 SLIMEVR_WIFI_SSID / SLIMEVR_WIFI_PASS 注入后重新烧录");
        app::idle_wait(&mut console, &nvs, &mut cfg, Duration::from_millis(500));
    }

    // ---- WiFi 连接（失败重试）----
    let mut wifi = wifi::create(
        peripherals.modem,
        sysloop,
        nvs_part.clone(),
        &cfg.ssid,
        &cfg.pass,
    )
    .expect("WiFi 初始化失败");
    let local_ip = loop {
        match wifi::bring_up(&mut wifi) {
            Ok(ip) => break ip,
            Err(e) => {
                log::warn!("{e}，3s 后重试");
                app::idle_wait(&mut console, &nvs, &mut cfg, Duration::from_secs(3));
            }
        }
    };
    let mac = wifi::sta_mac();
    log::info!(
        "WiFi MAC {:02X}:{:02X}:{:02X}:{:02X}:{:02X}:{:02X} — 加入 Server 的 knownDevices",
        mac[0],
        mac[1],
        mac[2],
        mac[3],
        mac[4],
        mac[5]
    );

    // ---- 静止校准 + 主循环 ----
    let mut fusion = fusion::Mahony::new();
    let last_acc = app::calibrate(&mut imu, &mut fusion, &mut console, &nvs, &mut cfg, local_ip);
    let mut board = app::NoBoardHooks;
    app::run(
        &mut imu,
        &mut fusion,
        &mut cfg,
        &nvs,
        &mut console,
        &mut wifi,
        local_ip,
        last_acc,
        &mut board,
    );
}