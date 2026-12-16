//! 板载无源蜂鸣器（掌控板 2.0：P6 = GPIO16）。
//!
//! 无源蜂鸣器不能靠拉高电平发声，必须给方波；这里用 LEDC 产生 2.7kHz、50%
//! 占空比的方波，响指定毫秒后自动静音（非阻塞，靠主循环 tick 关断）。

use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

const GPIO: i32 = 16;
const FREQ_HZ: u32 = 2700;
const DUTY: u32 = 512; // 10 bit 分辨率的一半

static ACTIVE: AtomicBool = AtomicBool::new(false);
/// 到期时刻（esp_timer 微秒的低 32 位；响铃只有几百毫秒，用回绕差值判断足够）
static DEADLINE_US: AtomicU32 = AtomicU32::new(0);

pub fn init() -> Result<(), &'static str> {
    unsafe {
        let mut t: esp_idf_sys::ledc_timer_config_t = core::mem::zeroed();
        t.speed_mode = esp_idf_sys::ledc_mode_t_LEDC_HIGH_SPEED_MODE;
        t.duty_resolution = esp_idf_sys::ledc_timer_bit_t_LEDC_TIMER_10_BIT;
        t.timer_num = esp_idf_sys::ledc_timer_t_LEDC_TIMER_0;
        t.freq_hz = FREQ_HZ;
        // clk_cfg 保持 0（LEDC_AUTO_CLK）
        if esp_idf_sys::ledc_timer_config(&t) != 0 {
            return Err("LEDC timer 配置失败");
        }

        let mut c: esp_idf_sys::ledc_channel_config_t = core::mem::zeroed();
        c.gpio_num = GPIO;
        c.speed_mode = esp_idf_sys::ledc_mode_t_LEDC_HIGH_SPEED_MODE;
        c.channel = esp_idf_sys::ledc_channel_t_LEDC_CHANNEL_0;
        c.intr_type = esp_idf_sys::ledc_intr_type_t_LEDC_INTR_DISABLE;
        c.timer_sel = esp_idf_sys::ledc_timer_t_LEDC_TIMER_0;
        c.duty = 0;
        c.hpoint = 0;
        if esp_idf_sys::ledc_channel_config(&c) != 0 {
            return Err("LEDC channel 配置失败");
        }
    }
    Ok(())
}

fn set_duty(v: u32) {
    unsafe {
        esp_idf_sys::ledc_set_duty(
            esp_idf_sys::ledc_mode_t_LEDC_HIGH_SPEED_MODE,
            esp_idf_sys::ledc_channel_t_LEDC_CHANNEL_0,
            v,
        );
        esp_idf_sys::ledc_update_duty(
            esp_idf_sys::ledc_mode_t_LEDC_HIGH_SPEED_MODE,
            esp_idf_sys::ledc_channel_t_LEDC_CHANNEL_0,
        );
    }
}

/// 响 ms 毫秒。
pub fn beep(ms: u32) {
    set_duty(DUTY);
    let now = unsafe { esp_idf_sys::esp_timer_get_time() } as u32;
    DEADLINE_US.store(now.wrapping_add(ms.wrapping_mul(1000)), Ordering::Relaxed);
    ACTIVE.store(true, Ordering::Relaxed);
}

/// 到期静音，主循环每轮调用。
pub fn tick() {
    if !ACTIVE.load(Ordering::Relaxed) {
        return;
    }
    let now = unsafe { esp_idf_sys::esp_timer_get_time() } as u32;
    let d = DEADLINE_US.load(Ordering::Relaxed);
    // wrapping 差值小于半圈说明已过期
    if now.wrapping_sub(d) < 0x8000_0000 {
        set_duty(0);
        ACTIVE.store(false, Ordering::Relaxed);
    }
}

/// 是否正在响。
#[allow(dead_code)]
pub fn active() -> bool {
    ACTIVE.load(Ordering::Relaxed)
}
