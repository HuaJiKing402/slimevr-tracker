//! WiFi STA：创建、联网、断线重连、MAC 读取。

use std::net::Ipv4Addr;
use std::sync::OnceLock;

use esp_idf_hal::modem::Modem;
use esp_idf_svc::eventloop::EspSystemEventLoop;
use esp_idf_svc::nvs::EspDefaultNvsPartition;
use esp_idf_svc::wifi::{AuthMethod, BlockingWifi, ClientConfiguration, Configuration, EspWifi};

pub type Wifi = BlockingWifi<EspWifi<'static>>;

/// 创建驱动并写入 STA 配置（不联网）。
pub fn create(
    modem: Modem<'static>,
    sysloop: EspSystemEventLoop,
    nvs: EspDefaultNvsPartition,
    ssid: &str,
    pass: &str,
) -> Result<Wifi, String> {
    let wifi = EspWifi::new(modem, sysloop.clone(), Some(nvs))
        .map_err(|e| format!("WiFi 初始化失败: {e}"))?;
    let mut wifi = BlockingWifi::wrap(wifi, sysloop).map_err(|e| format!("WiFi wrap 失败: {e}"))?;
    let auth = if pass.is_empty() {
        AuthMethod::None
    } else {
        AuthMethod::WPA2Personal
    };
    let cfg = Configuration::Client(ClientConfiguration {
        ssid: ssid.try_into().map_err(|_| "SSID 超过 32 字节")?,
        password: pass.try_into().map_err(|_| "密码超过 64 字节")?,
        auth_method: auth,
        ..Default::default()
    });
    wifi.set_configuration(&cfg)
        .map_err(|e| format!("WiFi 配置失败: {e}"))?;
    Ok(wifi)
}

/// 启动并连接，拿到 IP。失败可重试（同一实例）。
pub fn bring_up(wifi: &mut Wifi) -> Result<Ipv4Addr, String> {
    let _ = wifi.stop();
    wifi.start().map_err(|e| format!("WiFi 启动失败: {e}"))?;
    wifi.connect().map_err(|e| format!("WiFi 连接失败: {e}"))?;
    wifi.wait_netif_up()
        .map_err(|e| format!("等待 IP 失败: {e}"))?;
    // 关省电：持续 UDP 发包时省电模式会造成秒级断流
    unsafe {
        esp_idf_sys::esp_wifi_set_ps(esp_idf_sys::wifi_ps_type_t_WIFI_PS_NONE);
    }
    let ip = wifi
        .wifi()
        .sta_netif()
        .get_ip_info()
        .map_err(|e| format!("获取 IP 失败: {e}"))?;
    log::info!("WiFi 已连接: ip={} gw={}", ip.ip, ip.subnet.gateway);
    Ok(ip.ip)
}

/// 主循环低频调用；IDF 自身也会自动重连，这里做兜底。
pub fn ensure_connected(wifi: &mut Wifi) {
    match wifi.is_connected() {
        Ok(true) => {}
        _ => {
            log::warn!("WiFi 断开，尝试重连");
            let _ = wifi.connect();
        }
    }
}

/// WiFi STA MAC（Server 的 knownDevices 用它识别设备）。
pub fn sta_mac() -> [u8; 6] {
    static MAC: OnceLock<[u8; 6]> = OnceLock::new();
    *MAC.get_or_init(|| {
        let mut mac = [0u8; 6];
        unsafe {
            esp_idf_sys::esp_wifi_get_mac(
                esp_idf_sys::wifi_interface_t_WIFI_IF_STA,
                mac.as_mut_ptr(),
            );
        }
        mac
    })
}