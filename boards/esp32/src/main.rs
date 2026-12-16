//! slimevr-tracker：掌控板 2.0（ESP32-D0WDQ6 + QMI8658C）原生 WiFi SlimeVR 追踪器。
//!
//! 数据链路：QMI8658 --I2C--> Mahony(Z-up) --直出 Z-up--> UDP 6969 --> SlimeVR Server
//! 单主循环：500 Hz 采样/融合，100 Hz 发送旋转（见 `slimevr_core::app`）。
//! 无 PC 桥接、无 USB 数据依赖；正常使用时电池供电即可。
//!
//! 本文件只保留掌控板 2.0 的板级部分：引脚 / I2C 速率 / 串口 / LED / 蜂鸣器 / 启动流程。
//! 公共逻辑（IMU 驱动、融合、协议、网络、主循环、命令）在 `common/`。

mod beep;
mod console;
mod led;

use std::time::Duration;

use esp_idf_hal::i2c::{I2cConfig, I2cDriver};
use esp_idf_hal::peripherals::Peripherals;
use esp_idf_hal::units::Hertz;
use esp_idf_svc::eventloop::EspSystemEventLoop;
use esp_idf_svc::log::EspLogger;
use esp_idf_svc::nvs::{EspDefaultNvsPartition, EspNvs};

use slimevr_core::console::Console;
use slimevr_core::{app, config, fusion, imu, wifi};

/// 掌控板 2.0 硬件固定：P20=SDA=GPIO23、P19=SCL=GPIO22；QMI8658C @0x6B。
/// P8/P9(26/25) 外接功放、P6/P7(16/17) 是蜂鸣器和 RGB，不做 I2C 扫描。
const I2C_SDA: u8 = 23;
const I2C_SCL: u8 = 22;
const I2C_HZ: u32 = 400_000;
const IMU_ADDR: u8 = 0x6B;

/// 板级钩子：蜂鸣器到期关断 + `beep [ms]` 命令。
struct Esp32Hooks;

impl app::BoardHooks for Esp32Hooks {
    fn tick(&mut self) {
        beep::tick();
    }

    fn handle_command(&mut self, line: &str) -> bool {
        if line == "beep" || line.starts_with("beep ") {
            let ms = line[5..].trim().parse::<u32>().unwrap_or(300);
            beep::beep(ms);
            log::info!("蜂鸣器: 响 {ms}ms");
            true
        } else {
            false
        }
    }
}

fn main() {
    esp_idf_svc::sys::link_patches();
    EspLogger::initialize_default();
    log::info!("=== slimevr-tracker 1.0 (掌控板 2.0 / ESP32 + QMI8658C) ===");

    let peripherals = Peripherals::take().unwrap();
    let mut console = Console::new(console::init());

    let nvs_part = EspDefaultNvsPartition::take().unwrap();
    let nvs = EspNvs::new(nvs_part.clone(), "cfg", true).unwrap();
    let mut cfg = config::load(&nvs);
    let sysloop = EspSystemEventLoop::take().unwrap();

    // ---- 板级外设：关灯（WS2812 在 GPIO17）+ 蜂鸣器（GPIO16）----
    if let Err(e) = led::leds_off() {
        log::warn!("关灯失败: {e}");
    }
    if let Err(e) = beep::init() {
        log::warn!("蜂鸣器初始化失败: {e}");
    }

    // ---- I2C / IMU 初始化（固定引脚，失败重试，期间响应串口命令）----
    log::info!("使用 I2C: SDA=GPIO{I2C_SDA}, SCL=GPIO{I2C_SCL}, QMI8658C @0x{IMU_ADDR:02X}");
    let sda_pin = unsafe { esp_idf_hal::gpio::AnyIOPin::steal(I2C_SDA) };
    let scl_pin = unsafe { esp_idf_hal::gpio::AnyIOPin::steal(I2C_SCL) };
    let i2c = I2cDriver::new(
        peripherals.i2c0,
        sda_pin,
        scl_pin,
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

    // ---- 配网（NVS 无凭据时等待串口命令；也可用编译期环境变量注入默认值）----
    while cfg.ssid.is_empty() {
        log::info!("未配置 WiFi。串口发送: wifi <SSID> <密码>（或用 tools/provision.py）");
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
    let mut board = Esp32Hooks;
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