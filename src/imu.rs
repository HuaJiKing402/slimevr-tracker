//! QMI8658C 六轴 IMU 驱动（I2C 地址 0x6B）。
//!
//! 配置：加速度 ±8 g、陀螺 ±2048 dps，ODR 1 kHz，片内低通开启。
//! 主循环以 500 Hz 轮询（2x 过采样），单次 12 字节突发读，约 280 µs。

use esp_idf_hal::i2c::I2cDriver;

const ADDR: u8 = 0x6B;
const REG_WHO_AM_I: u8 = 0x00;
const REG_CTRL1: u8 = 0x02;
const REG_CTRL2: u8 = 0x03;
const REG_CTRL3: u8 = 0x04;
const REG_CTRL5: u8 = 0x06;
const REG_CTRL7: u8 = 0x08;
const REG_DATA: u8 = 0x35; // AX_L .. GZ_H，共 12 字节

const GYRO_LSB_PER_DPS: f32 = 16.0; // ±2048 dps
const ACC_LSB_PER_G: f32 = 4096.0; // ±8 g
const TIMEOUT_MS: u32 = 20;

#[derive(Clone, Copy)]
pub struct Sample {
    pub gyro_dps: [f32; 3],
    pub acc_g: [f32; 3],
}

pub struct Qmi8658 {
    i2c: I2cDriver<'static>,
}

impl Qmi8658 {
    pub fn new(i2c: I2cDriver<'static>) -> Self {
        Self { i2c }
    }

    /// 校验芯片并写入配置。失败可重试（驱动保留在 Self 内）。
    pub fn init(&mut self) -> Result<(), &'static str> {
        let mut id = [0u8; 1];
        let mut ok = false;
        for _ in 0..5 {
            if self
                .i2c
                .write_read(ADDR, &[REG_WHO_AM_I], &mut id, TIMEOUT_MS)
                .is_ok()
                && id[0] == 0x05
            {
                ok = true;
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
        if !ok {
            return Err("WHO_AM_I 校验失败（期望 0x05）");
        }
        // 必须"先关后开"：QMI8658 是独立芯片，ESP32 复位不会复位它，
        // 上一次固件可能已使能传感器。在使能状态下改量程/ODR 会锁死陀螺输出。
        self.write_reg(REG_CTRL7, 0x00)?; // 关闭加速度 + 陀螺
        std::thread::sleep(std::time::Duration::from_millis(20));
        // CTRL1=0x60：bit6 地址自动递增（突发读必需）+ bit5（与旧固件实测一致，
        // 配合小端解析得到正确数据）。少写 bit6 会让 12 字节突发读反复读同一寄存器。
        self.write_reg(REG_CTRL1, 0x60)?;
        self.write_reg(REG_CTRL2, 0x23)?; // aFS=±8g, aODR=0011（6DOF 下 940Hz）
        self.write_reg(REG_CTRL3, 0x73)?; // gFS=±2048dps, gODR=0011（940Hz，与加速度同档）
        self.write_reg(REG_CTRL5, 0x77)?; // 加速度/陀螺低通均开启（mode 3）
        std::thread::sleep(std::time::Duration::from_millis(20));
        self.write_reg(REG_CTRL7, 0x03)?; // 使能加速度 + 陀螺
        std::thread::sleep(std::time::Duration::from_millis(50));
        Ok(())
    }

    fn write_reg(&mut self, reg: u8, val: u8) -> Result<(), &'static str> {
        self.i2c
            .write(ADDR, &[reg, val], TIMEOUT_MS)
            .map_err(|_| "I2C 写失败")
    }

    pub fn read(&mut self) -> Result<Sample, &'static str> {
        let mut b = [0u8; 12];
        self.i2c
            .write_read(ADDR, &[REG_DATA], &mut b, TIMEOUT_MS)
            .map_err(|_| "I2C 读失败")?;
        let r = |i: usize| i16::from_le_bytes([b[i], b[i + 1]]) as f32;
        Ok(Sample {
            acc_g: [
                r(0) / ACC_LSB_PER_G,
                r(2) / ACC_LSB_PER_G,
                r(4) / ACC_LSB_PER_G,
            ],
            gyro_dps: [
                r(6) / GYRO_LSB_PER_DPS,
                r(8) / GYRO_LSB_PER_DPS,
                r(10) / GYRO_LSB_PER_DPS,
            ],
        })
    }
}