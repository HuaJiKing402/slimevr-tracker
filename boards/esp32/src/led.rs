//! 关掉板载 3 颗 WS2812 RGB 灯珠（掌控板 2.0：P7 = GPIO17）。
//!
//! 用 RMT driver_ng（rmt_new_tx_channel + bytes_encoder）发送，硬件产生波形，
//! 不受 CPU 主频或中断抢占影响。分辨率取 40 MHz（1 tick = 25 ns）：
//!   bit0 = 高 16 tick(0.4us) + 低 34 tick(0.85us)
//!   bit1 = 高 32 tick(0.8us) + 低 18 tick(0.45us)

use core::ffi::c_void;

const PIN: i32 = 17;
const RESOLUTION_HZ: u32 = 40_000_000;

fn sym(d0: u16, l0: u16, d1: u16, l1: u16) -> esp_idf_sys::rmt_symbol_word_t {
    let v = (d0 as u32 & 0x7FFF)
        | ((l0 as u32 & 1) << 15)
        | ((d1 as u32 & 0x7FFF) << 16)
        | ((l1 as u32 & 1) << 31);
    esp_idf_sys::rmt_symbol_word_t { val: v }
}

/// 发 3 颗 × 3 字节全 0，把灯刷黑。
pub fn leds_off() -> Result<(), &'static str> {
    unsafe {
        let mut ch_cfg: esp_idf_sys::rmt_tx_channel_config_t = core::mem::zeroed();
        ch_cfg.gpio_num = PIN;
        ch_cfg.clk_src = esp_idf_sys::soc_periph_rmt_clk_src_t_RMT_CLK_SRC_DEFAULT;
        ch_cfg.resolution_hz = RESOLUTION_HZ;
        ch_cfg.mem_block_symbols = 64;
        ch_cfg.trans_queue_depth = 4;
        ch_cfg.intr_priority = 0;

        let mut chan: esp_idf_sys::rmt_channel_handle_t = core::ptr::null_mut();
        if esp_idf_sys::rmt_new_tx_channel(&ch_cfg, &mut chan) != 0 {
            return Err("rmt_new_tx_channel 失败");
        }

        let mut enc_cfg: esp_idf_sys::rmt_bytes_encoder_config_t = core::mem::zeroed();
        enc_cfg.bit0 = sym(16, 1, 34, 0);
        enc_cfg.bit1 = sym(32, 1, 18, 0);
        enc_cfg.flags.set_msb_first(1);

        let mut encoder: esp_idf_sys::rmt_encoder_handle_t = core::ptr::null_mut();
        if esp_idf_sys::rmt_new_bytes_encoder(&enc_cfg, &mut encoder) != 0 {
            return Err("rmt_new_bytes_encoder 失败");
        }
        if esp_idf_sys::rmt_enable(chan) != 0 {
            return Err("rmt_enable 失败");
        }

        let payload = [0u8; 9]; // 3 灯 × GRB
        let mut tx_cfg: esp_idf_sys::rmt_transmit_config_t = core::mem::zeroed();
        tx_cfg.loop_count = 0; // 0 = 不循环；ESP32 不支持 loop_count > 0
        if esp_idf_sys::rmt_transmit(
            chan,
            encoder,
            payload.as_ptr() as *const c_void,
            payload.len(),
            &tx_cfg,
        ) != 0
        {
            return Err("rmt_transmit 失败");
        }
        esp_idf_sys::rmt_tx_wait_all_done(chan, 1000);
    }
    // 保持低电平 >50us 完成锁存
    std::thread::sleep(std::time::Duration::from_micros(300));
    Ok(())
}
