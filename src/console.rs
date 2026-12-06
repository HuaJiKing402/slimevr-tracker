//! USB-Serial-JTAG 命令行输入。
//!
//! 安装官方驱动后非阻塞轮询 RX（ticks=0）；控制台 TX（日志）仍走
//! IDF 默认通道，两者互不干扰。不依赖 VFS/stdin，行为确定。
//!
//! 注意：DTR/RTS 复位是 USB-Serial-JTAG 的硬件行为，固件无法禁用。
//! SlimeVR Server 会自动抢串口并把板子按住复位——用 tools/provision.py
//! 占住端口即可阻止（正常 VR 使用时板子走电池、不插 USB，无此问题）。

use esp_idf_sys::{
    usb_serial_jtag_driver_config_t, usb_serial_jtag_driver_install, usb_serial_jtag_read_bytes,
};

pub fn init() {
    let mut cfg = usb_serial_jtag_driver_config_t {
        tx_buffer_size: 512,
        rx_buffer_size: 512,
    };
    let err = unsafe { usb_serial_jtag_driver_install(&mut cfg) };
    if err != 0 {
        log::warn!("USB 串口驱动安装失败: {err}（命令行不可用，日志仍可用）");
    }
}

pub struct Console {
    line: Vec<u8>,
}

impl Console {
    pub fn new() -> Self {
        Self { line: Vec::new() }
    }

    /// 非阻塞读取；收到完整一行（\n 或 \r）时返回。
    pub fn poll(&mut self) -> Option<String> {
        let mut buf = [0u8; 64];
        let n = unsafe {
            usb_serial_jtag_read_bytes(buf.as_mut_ptr() as *mut core::ffi::c_void, buf.len() as u32, 0)
        };
        if n <= 0 {
            return None;
        }
        for &b in &buf[..n as usize] {
            if b == b'\n' || b == b'\r' {
                if !self.line.is_empty() {
                    let s = String::from_utf8_lossy(&self.line).trim().to_string();
                    self.line.clear();
                    if !s.is_empty() {
                        return Some(s);
                    }
                }
            } else {
                self.line.push(b);
                if self.line.len() > 256 {
                    self.line.clear();
                }
            }
        }
        None
    }
}