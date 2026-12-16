//! 掌控板 2.0 串口命令行字节源：UART0（GPIO1/3 经板载 CH9102 转 USB）。
//!
//! IDF 默认控制台不安装 UART 驱动（用 ROM 直写），因此这里显式安装 UART0
//! 驱动以便 `uart_read_bytes` 可用。日志输出仍走控制台，二者可共存。
//! 行组装逻辑在公共的 `slimevr_core::console::Console`。

use esp_idf_sys::{uart_driver_install, uart_port_t_UART_NUM_0, uart_read_bytes};
use slimevr_core::console::ConsoleIo;

pub struct Uart0;

/// 安装 UART0 驱动并返回字节源。
pub fn init() -> Uart0 {
    let err = unsafe {
        uart_driver_install(
            uart_port_t_UART_NUM_0,
            1024,
            0,
            0,
            core::ptr::null_mut(),
            0,
        )
    };
    if err != 0 {
        log::warn!("UART0 驱动安装失败: {err}（命令行不可用，日志仍可用）");
    }
    Uart0
}

impl ConsoleIo for Uart0 {
    fn read_bytes(&mut self, buf: &mut [u8]) -> usize {
        let n = unsafe {
            uart_read_bytes(
                uart_port_t_UART_NUM_0,
                buf.as_mut_ptr() as *mut core::ffi::c_void,
                buf.len() as u32,
                0,
            )
        };
        if n <= 0 {
            0
        } else {
            n as usize
        }
    }
}