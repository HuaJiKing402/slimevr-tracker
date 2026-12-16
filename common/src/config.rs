//! NVS 持久化配置：WiFi 凭据、Server 地址、佩戴位置。

use std::net::Ipv4Addr;

use esp_idf_svc::nvs::{EspNvs, NvsDefault};

pub const POS_WAIST: u8 = 5;

pub struct Config {
    pub ssid: String,
    pub pass: String,
    pub server: Option<Ipv4Addr>,
    pub position: u8,
}

/// 编译期默认凭据：构建时用环境变量注入，不落源码。NVS 里有值仍然优先。
///   $env:SLIMEVR_WIFI_SSID="..."; $env:SLIMEVR_WIFI_PASS="..."; cargo build --release
/// 掌控板 3.0 的串口命令行已停用，只能靠这条路径配网；掌控板 2.0 两种方式都行。
fn default_ssid() -> &'static str {
    option_env!("SLIMEVR_WIFI_SSID").unwrap_or("")
}

fn default_pass() -> &'static str {
    option_env!("SLIMEVR_WIFI_PASS").unwrap_or("")
}

pub fn load(nvs: &EspNvs<NvsDefault>) -> Config {
    let mut buf = [0u8; 128];
    let ssid = {
        match nvs.get_str("ssid", &mut buf).ok().flatten() {
            Some(s) if !s.is_empty() => s.to_string(),
            _ => default_ssid().to_string(),
        }
    };
    let pass = {
        match nvs.get_str("pass", &mut buf).ok().flatten() {
            Some(s) if !s.is_empty() => s.to_string(),
            _ => default_pass().to_string(),
        }
    };
    let server = nvs
        .get_str("server", &mut buf)
        .ok()
        .flatten()
        .and_then(|s| s.parse().ok());
    let position = nvs.get_u8("pos").ok().flatten().unwrap_or(POS_WAIST);
    Config {
        ssid,
        pass,
        server,
        position,
    }
}

pub fn save_wifi(nvs: &EspNvs<NvsDefault>, ssid: &str, pass: &str) -> Result<(), String> {
    // set_* 内部自动 commit
    nvs.set_str("ssid", ssid).map_err(|e| format!("{e}"))?;
    nvs.set_str("pass", pass).map_err(|e| format!("{e}"))
}

pub fn save_server(nvs: &EspNvs<NvsDefault>, ip: Option<Ipv4Addr>) -> Result<(), String> {
    match ip {
        Some(ip) => nvs.set_str("server", &ip.to_string()).map_err(|e| format!("{e}"))?,
        None => {
            let _ = nvs.remove("server");
        }
    }
    Ok(())
}

pub fn save_position(nvs: &EspNvs<NvsDefault>, pos: u8) -> Result<(), String> {
    nvs.set_u8("pos", pos).map_err(|e| format!("{e}"))
}

/// 佩戴位置名 → SensorPosition 编号（与 SlimeVR 协议一致）。
pub fn position_by_name(name: &str) -> Option<u8> {
    Some(match name {
        "head" => 1,
        "neck" => 2,
        "upper_chest" => 3,
        "chest" => 4,
        "waist" => 5,
        "hip" => 6,
        "left_upper_leg" => 7,
        "right_upper_leg" => 8,
        "left_lower_leg" => 9,
        "right_lower_leg" => 10,
        "left_foot" => 11,
        "right_foot" => 12,
        "left_upper_arm" => 15,
        "right_upper_arm" => 16,
        "left_hand" => 17,
        "right_hand" => 18,
        _ => return None,
    })
}