//! slimevr-tracker：掌控板 3.0（ESP32-S3 + QMI8658C）原生 WiFi SlimeVR 追踪器。
//!
//! 数据链路：QMI8658 --I2C--> Mahony(Z-up) --转Y-up--> UDP 6969 --> SlimeVR Server
//! 单主循环：500 Hz 采样/融合，100 Hz 发送旋转，非阻塞处理网络与串口命令。
//! 无 PC 桥接、无 USB 数据依赖；正常使用时电池供电即可。

mod config;
mod console;
mod fusion;
mod imu;
mod protocol;
mod tracker;
mod wifi;

use std::time::{Duration, Instant};

use esp_idf_hal::i2c::{I2cConfig, I2cDriver};
use esp_idf_hal::peripherals::Peripherals;
use esp_idf_hal::units::Hertz;
use esp_idf_svc::eventloop::EspSystemEventLoop;
use esp_idf_svc::log::EspLogger;
use esp_idf_svc::nvs::{EspDefaultNvsPartition, EspNvs, NvsDefault};

const SAMPLE_PERIOD: Duration = Duration::from_micros(2000); // 500 Hz
const SEND_EVERY: u32 = 5; // 每 5 个样本发一次旋转 → 100 Hz
const CALM_BLOCK: u32 = 50; // 0.1 s 一块
const CALM_BLOCKS: u32 = 5; // 连续 5 块静止 = 0.5 s 完成校准
const CALM_STD_DPS: f32 = 1.0; // 块内陀螺每轴标准差阈值（判静止用方差，与零偏大小无关）

enum CmdAction {
    None,
    Reboot,
}

fn main() {
    esp_idf_svc::sys::link_patches();
    EspLogger::initialize_default();
    log::info!("=== slimevr-tracker 1.0 (ESP32-S3 + QMI8658C) ===");

    let peripherals = Peripherals::take().unwrap();
    console::init();
    let mut console = console::Console::new();

    let nvs_part = EspDefaultNvsPartition::take().unwrap();
    let nvs = EspNvs::new(nvs_part.clone(), "cfg", true).unwrap();
    let mut cfg = config::load(&nvs);
    let sysloop = EspSystemEventLoop::take().unwrap();

    // ---- IMU 初始化（失败重试，期间响应串口命令）----
    let i2c = I2cDriver::new(
        peripherals.i2c0,
        peripherals.pins.gpio44, // SDA
        peripherals.pins.gpio43, // SCL
        &I2cConfig::new().baudrate(Hertz(1_000_000)),
    )
    .unwrap();
    let mut imu = imu::Qmi8658::new(i2c);
    loop {
        match imu.init() {
            Ok(()) => {
                log::info!("QMI8658 就绪: ±8g / ±2048dps / ODR 1kHz");
                break;
            }
            Err(e) => {
                log::warn!("IMU 初始化失败: {e}，1s 后重试");
                idle_wait(&mut console, &nvs, &mut cfg, Duration::from_secs(1));
            }
        }
    }

    // ---- 配网（NVS 无凭据时等待串口命令）----
    while cfg.ssid.is_empty() {
        log::info!("未配置 WiFi。串口发送: wifi <SSID> <密码>（或用 tools/provision.py）");
        idle_wait(&mut console, &nvs, &mut cfg, Duration::from_millis(500));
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
                idle_wait(&mut console, &nvs, &mut cfg, Duration::from_secs(3));
            }
        }
    };
    let mac = wifi::sta_mac();
    log::info!(
        "WiFi MAC {:02X}:{:02X}:{:02X}:{:02X}:{:02X}:{:02X} — 加入 Server 的 knownDevices",
        mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]
    );

    // ---- 静止校准：用方差判静止（与零偏无关），均值定零偏 + 重力定初始倾角 ----
    let mut fusion = fusion::Mahony::new();
    log::info!("静止校准：请把板子放稳约 1 秒");
    let mut calm_blocks = 0u32;
    let mut gsum = [0f32; 3];
    let mut asum = [0f32; 3];
    let mut total = 0u32;
    let mut bn = 0u32;
    let mut bs = [0f32; 3];
    let mut bs2 = [0f32; 3];
    let mut ba = [0f32; 3];
    let mut last_acc = [0f32; 3];
    let mut g_all = [0f32; 3];
    let mut n_all = 0u32;
    let t0 = Instant::now();
    loop {
        if let Ok(s) = imu.read() {
            last_acc = s.acc_g;
            for i in 0..3 {
                bs[i] += s.gyro_dps[i];
                bs2[i] += s.gyro_dps[i] * s.gyro_dps[i];
                ba[i] += s.acc_g[i];
                g_all[i] += s.gyro_dps[i];
            }
            bn += 1;
            n_all += 1;
            if bn >= CALM_BLOCK {
                let n = bn as f32;
                let mut calm = true;
                for i in 0..3 {
                    let m = bs[i] / n;
                    let std = (bs2[i] / n - m * m).max(0.0).sqrt();
                    if std > CALM_STD_DPS {
                        calm = false;
                    }
                }
                if calm {
                    calm_blocks += 1;
                    for i in 0..3 {
                        gsum[i] += bs[i];
                        asum[i] += ba[i];
                    }
                    total += bn;
                    if calm_blocks >= CALM_BLOCKS {
                        let tn = total as f32;
                        fusion.bias_dps = [gsum[0] / tn, gsum[1] / tn, gsum[2] / tn];
                        fusion.init_from_acc([asum[0] / tn, asum[1] / tn, asum[2] / tn]);
                        log::info!(
                            "校准完成: bias({:.2},{:.2},{:.2})dps",
                            fusion.bias_dps[0], fusion.bias_dps[1], fusion.bias_dps[2]
                        );
                        break;
                    }
                } else {
                    calm_blocks = 0;
                    gsum = [0.0; 3];
                    asum = [0.0; 3];
                    total = 0;
                }
                bn = 0;
                bs = [0.0; 3];
                bs2 = [0.0; 3];
                ba = [0.0; 3];
            }
        }
        if let Some(line) = console.poll() {
            if line == "status" {
                log_status(&cfg, &fusion, None, local_ip, t0.elapsed());
            } else if matches!(handle_cmd(&line, &nvs, &mut cfg), CmdAction::Reboot) {
                reboot();
            }
        }
        if t0.elapsed() > Duration::from_secs(15) {
            log::warn!("校准超时（板子一直在动？），用均值零偏 + 当前姿态初始化");
            if n_all > 0 {
                let na = n_all as f32;
                fusion.bias_dps = [g_all[0] / na, g_all[1] / na, g_all[2] / na];
            }
            fusion.init_from_acc(last_acc);
            break;
        }
        std::thread::sleep(Duration::from_millis(2));
    }

    // ---- 主循环 ----
    let mut tracker = tracker::Tracker::new(cfg.server).unwrap();
    let mut iter: u32 = 0;
    let mut samples = 0u32;
    let mut errs = 0u32;
    let mut last_us = unsafe { esp_idf_svc::sys::esp_timer_get_time() };
    let mut next = Instant::now();
    let mut last_stat = Instant::now();
    let mut last_wifi_check = Instant::now();
    let boot = Instant::now();

    loop {
        next += SAMPLE_PERIOD;
        let now = Instant::now();
        if next > now {
            std::thread::sleep(next - now);
        } else {
            next = now; // 落后太多直接对齐
        }

        let now_us = unsafe { esp_idf_svc::sys::esp_timer_get_time() };
        let dt = (now_us - last_us) as f32 / 1e6;
        last_us = now_us;

        match imu.read() {
            Ok(s) => {
                fusion.update(s.gyro_dps, s.acc_g, dt);
                fusion.track_bias(s.gyro_dps, s.acc_g, dt);
                last_acc = s.acc_g;
                samples += 1;
            }
            Err(_) => errs += 1,
        }

        iter = iter.wrapping_add(1);
        tracker.poll_rx();
        tracker.tick(fusion.quat(), cfg.position, iter % SEND_EVERY == 0);

        if let Some(line) = console.poll() {
            if line == "status" {
                log_status(&cfg, &fusion, Some(&tracker), local_ip, boot.elapsed());
            } else if line == "diag" {
                diag(&mut imu);
            } else if matches!(handle_cmd(&line, &nvs, &mut cfg), CmdAction::Reboot) {
                reboot();
            }
            tracker.set_static_server(cfg.server);
        }

        if last_wifi_check.elapsed() >= Duration::from_secs(5) {
            wifi::ensure_connected(&mut wifi);
            last_wifi_check = Instant::now();
        }

        if last_stat.elapsed() >= Duration::from_secs(1) {
            log::info!(
                "samples/s {} rot/s {} errs {} {} tilt {:.1}deg bias({:.2},{:.2},{:.2})",
                samples,
                tracker.rot_sent,
                errs,
                if tracker.connected() { "connected" } else { "searching" },
                fusion.tilt_deg(last_acc),
                fusion.bias_dps[0],
                fusion.bias_dps[1],
                fusion.bias_dps[2]
            );
            samples = 0;
            tracker.rot_sent = 0;
            errs = 0;
            last_stat = Instant::now();
        }
    }
}

/// 等待一段时间，期间保持串口命令响应。
fn idle_wait(
    console: &mut console::Console,
    nvs: &EspNvs<NvsDefault>,
    cfg: &mut config::Config,
    dur: Duration,
) {
    let t = Instant::now();
    while t.elapsed() < dur {
        if let Some(line) = console.poll() {
            if matches!(handle_cmd(&line, nvs, cfg), CmdAction::Reboot) {
                reboot();
            }
        }
        std::thread::sleep(Duration::from_millis(20));
    }
}

fn handle_cmd(line: &str, nvs: &EspNvs<NvsDefault>, cfg: &mut config::Config) -> CmdAction {
    let mut parts = line.splitn(2, ' ');
    let cmd = parts.next().unwrap_or("");
    let rest = parts.next().unwrap_or("");
    match cmd {
        "wifi" => {
            // wifi <ssid> <pass>（密码可含空格）
            let mut sp = rest.splitn(2, ' ');
            let ssid = sp.next().unwrap_or("").trim();
            let pass = sp.next().unwrap_or("");
            if ssid.is_empty() {
                log::warn!("用法: wifi <SSID> <密码>");
                return CmdAction::None;
            }
            match config::save_wifi(nvs, ssid, pass) {
                Ok(()) => {
                    cfg.ssid = ssid.to_string();
                    cfg.pass = pass.to_string();
                    log::info!("WiFi 凭据已保存: ssid={ssid}");
                }
                Err(e) => log::warn!("保存失败: {e}"),
            }
        }
        "server" => {
            let ip = if rest.trim().is_empty() || rest.trim() == "auto" {
                None
            } else {
                match rest.trim().parse() {
                    Ok(ip) => Some(ip),
                    Err(_) => {
                        log::warn!("无法解析 IP: {rest}");
                        return CmdAction::None;
                    }
                }
            };
            match config::save_server(nvs, ip) {
                Ok(()) => {
                    cfg.server = ip;
                    log::info!("Server 地址已更新: {ip:?}（None=广播发现）");
                }
                Err(e) => log::warn!("保存失败: {e}"),
            }
        }
        "pos" => {
            let pos = rest
                .trim()
                .parse::<u8>()
                .ok()
                .or_else(|| config::position_by_name(rest.trim()));
            match pos {
                Some(p) => match config::save_position(nvs, p) {
                    Ok(()) => {
                        cfg.position = p;
                        log::info!("佩戴位置已更新: {p}");
                    }
                    Err(e) => log::warn!("保存失败: {e}"),
                },
                None => log::warn!("未知位置: {rest}（可用 waist/chest/hip/left_foot 等）"),
            }
        }
        "reboot" => return CmdAction::Reboot,
        "help" => {
            log::info!("命令: wifi <SSID> <密码> | server <IP|auto> | pos <名称|编号> | status | reboot");
        }
        _ => log::warn!("未知命令: {line}（发送 help 查看）"),
    }
    CmdAction::None
}

fn log_status(
    cfg: &config::Config,
    fusion: &fusion::Mahony,
    tracker: Option<&tracker::Tracker>,
    local_ip: std::net::Ipv4Addr,
    uptime: Duration,
) {
    let mac = wifi::sta_mac();
    let q = fusion.quat(); // 直出内部 Z-up 四元数（不做 Y-up 转换）
    log::info!(
        "status: ssid={} pos={} server={:?} local={} mac={:02X}:{:02X}:{:02X}:{:02X}:{:02X}:{:02X} uptime={}s",
        cfg.ssid, cfg.position, cfg.server, local_ip,
        mac[0], mac[1], mac[2], mac[3], mac[4], mac[5],
        uptime.as_secs()
    );
    log::info!(
        "  connected={} server_ip={:?} q=({:.3},{:.3},{:.3},{:.3}) bias=({:.2},{:.2},{:.2})",
        tracker.map(|t| t.connected()).unwrap_or(false),
        tracker.and_then(|t| t.server_ip()),
        q[0], q[1], q[2], q[3],
        fusion.bias_dps[0], fusion.bias_dps[1], fusion.bias_dps[2]
    );
}

fn reboot() -> ! {
    log::info!("重启...");
    std::thread::sleep(Duration::from_millis(300));
    unsafe { esp_idf_sys::esp_restart() }
}

/// 诊断：采 500 个样本，打印陀螺/加计每轴均值与标准差、模长统计。
fn diag(imu: &mut imu::Qmi8658) {
    let n = 500u32;
    let mut gs = [0f32; 3];
    let mut g2 = [0f32; 3];
    let mut as_ = [0f32; 3];
    let mut a2 = [0f32; 3];
    let mut gnorm_sum = 0f32;
    let mut gnorm_min = f32::MAX;
    let mut gnorm_max = 0f32;
    let mut anorm_sum = 0f32;
    let mut cnt = 0u32;
    for _ in 0..n {
        if let Ok(s) = imu.read() {
            for i in 0..3 {
                gs[i] += s.gyro_dps[i];
                g2[i] += s.gyro_dps[i] * s.gyro_dps[i];
                as_[i] += s.acc_g[i];
                a2[i] += s.acc_g[i] * s.acc_g[i];
            }
            let gn = fusion::norm3(s.gyro_dps);
            gnorm_sum += gn;
            gnorm_min = gnorm_min.min(gn);
            gnorm_max = gnorm_max.max(gn);
            anorm_sum += fusion::norm3(s.acc_g);
            cnt += 1;
        }
        std::thread::sleep(Duration::from_millis(2));
    }
    if cnt == 0 {
        log::warn!("diag: 无样本");
        return;
    }
    let c = cnt as f32;
    for i in 0..3 {
        let gm = gs[i] / c;
        let gm_std = (g2[i] / c - gm * gm).max(0.0).sqrt();
        let am = as_[i] / c;
        let am_std = (a2[i] / c - am * am).max(0.0).sqrt();
        log::info!(
            "diag axis{i}: gyro mean {gm:.2} std {gm_std:.2} dps | acc mean {am:.3} std {am_std:.3} g"
        );
    }
    log::info!(
        "diag norm: gyro mean {:.2} min {:.2} max {:.2} dps | acc mean {:.3} g (n={cnt})",
        gnorm_sum / c,
        gnorm_min,
        gnorm_max,
        anorm_sum / c
    );
}