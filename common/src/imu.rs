//! QMI8658C 六轴 IMU 驱动（掌控板 2.0 / 3.0 同一颗芯片，I2C 地址 0x6B，兼容 0x6A）。
//!
//! 配置：加速度 ±8 g、陀螺 ±2048 dps，ODR 约 940 Hz，片内低通开启。
//! 主循环以 500 Hz 轮询，单次 12 字节突发读（小端）。
//!
//! 关键坑（实测验证）：
//! - CTRL1 必须写 0x60：bit6 是寄存器地址自动递增，缺了它突发读会反复读同一寄存器。
//! - 必须"先关后开"：QMI8658 是独立芯片，MCU 复位不会复位它，使能状态下改量程会锁死输出。

use esp_idf_hal::i2c::I2cDriver;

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
    addr: u8,
}

impl Qmi8658 {
    /// `addr` 为优先尝试的地址；校验阶段会在 `[addr, 0x6B, 0x6A]` 中自动找应答的芯片。
    pub fn new(i2c: I2cDriver<'static>, addr: u8) -> Self {
        Self { i2c, addr }
    }

    /// 校验芯片（WHO_AM_I = 0x05）并写入配置。失败可重试（驱动保留在 Self 内）。
    pub fn init(&mut self) -> Result<(), &'static str> {
        let mut found = None;
        for _ in 0..5 {
            for candidate in [self.addr, 0x6Bu8, 0x6Au8] {
                let mut id = [0u8; 1];
                if self
                    .i2c
                    .write_read(candidate, &[REG_WHO_AM_I], &mut id, TIMEOUT_MS)
                    .is_ok()
                    && id[0] == 0x05
                {
                    found = Some(candidate);
                    break;
                }
            }
            if found.is_some() {
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
        let addr = found.ok_or("WHO_AM_I 校验失败（期望 0x05）")?;
        self.addr = addr;

        // 必须先关后开：芯片不随 MCU 复位，使能态改配置会锁死陀螺输出
        self.write_reg(REG_CTRL7, 0x00)?; // 关闭加速度 + 陀螺
        std::thread::sleep(std::time::Duration::from_millis(20));
        // CTRL1=0x60：bit6 地址自动递增（突发读必需）+ bit5
        self.write_reg(REG_CTRL1, 0x60)?;
        self.write_reg(REG_CTRL2, 0x23)?; // aFS=±8g, aODR=0011（6DOF 下 940Hz）
        self.write_reg(REG_CTRL3, 0x73)?; // gFS=±2048dps, gODR=0011（940Hz，与加速度同档）
        self.write_reg(REG_CTRL5, 0x77)?; // 加速度/陀螺低通均开启（mode 3）
        std::thread::sleep(std::time::Duration::from_millis(20));
        self.write_reg(REG_CTRL7, 0x03)?; // 使能加速度 + 陀螺
        std::thread::sleep(std::time::Duration::from_millis(50));
        Ok(())
    }

    pub fn addr(&self) -> u8 {
        self.addr
    }

    fn write_reg(&mut self, reg: u8, val: u8) -> Result<(), &'static str> {
        self.i2c
            .write(self.addr, &[reg, val], TIMEOUT_MS)
            .map_err(|_| "I2C 写失败")
    }

    pub fn read(&mut self) -> Result<Sample, &'static str> {
        let mut b = [0u8; 12];
        self.i2c
            .write_read(self.addr, &[REG_DATA], &mut b, TIMEOUT_MS)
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