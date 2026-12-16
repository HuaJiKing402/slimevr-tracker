//! slimevr-core：掌控板系列（ESP32 / ESP32-S3）共用的 SlimeVR 追踪器核心。
//!
//! 这里放两块板子完全一致的部分：
//! - `imu`      QMI8658C 驱动（两板同一颗 IMU）
//! - `fusion`   Mahony 姿态融合（Z-up 直出）
//! - `protocol` SlimeVR UDP 协议编解码
//! - `tracker`  UDP 发现 / 握手 / 发送状态机
//! - `wifi`     STA 连接与重连
//! - `config`   NVS 配置（WiFi 凭据也可由编译期环境变量注入）
//! - `console`  串口命令行封装（字节源由板级实现）
//! - `app`      静止校准、500 Hz 主循环、串口命令、状态日志、诊断
//!
//! 板级差异留在 `boards/esp32s3/src`（掌控板 3.0）和 `boards/esp32/src`（掌控板 2.0）：
//! 引脚、I2C 速率、串口后端、LED / 蜂鸣器。

pub mod app;
pub mod config;
pub mod console;
pub mod fusion;
pub mod imu;
pub mod protocol;
pub mod tracker;
pub mod wifi;