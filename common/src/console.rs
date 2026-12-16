//! 串口命令行的公共封装：原始字节 → 一行命令。
//!
//! 各板自行实现 `ConsoleIo` 提供原始字节：
//! - 掌控板 2.0（ESP32）：UART0，经板载 CH9102 转 USB（见 `boards/esp32/src/console.rs`）
//! - 掌控板 3.0（ESP32-S3）：`usb_serial_jtag_driver_install` 会引发 ISR 风暴
//!   （`usb_serial_jtag_isr_handler_default` 反复进入，CPU0 卡在中断里，
//!   最终 `Interrupt wdt timeout on CPU0` 无限重启），故用 `NoInput` 停用命令行，
//!   只保留日志输出（走 IDF 默认控制台通道，不依赖驱动）。

/// 板级串口字节源：非阻塞读取。
pub trait ConsoleIo {
    /// 读到的字节数，0 表示暂无数据。
    fn read_bytes(&mut self, buf: &mut [u8]) -> usize;
}

/// 命令行停用（只输出日志，收不到命令）。
pub struct NoInput;

impl ConsoleIo for NoInput {
    fn read_bytes(&mut self, _buf: &mut [u8]) -> usize {
        0
    }
}

pub struct Console {
    io: Box<dyn ConsoleIo>,
    line: Vec<u8>,
}

impl Console {
    pub fn new(io: impl ConsoleIo + 'static) -> Self {
        Self {
            io: Box::new(io),
            line: Vec::new(),
        }
    }

    /// 非阻塞读取；收到完整一行（\n 或 \r）时返回。
    pub fn poll(&mut self) -> Option<String> {
        let mut buf = [0u8; 64];
        let n = self.io.read_bytes(&mut buf);
        if n == 0 {
            return None;
        }
        for &b in &buf[..n] {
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