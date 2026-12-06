//! SlimeVR UDP 协议编解码。
//!
//! 帧格式：`[00 00 00][type:u8][packetNumber:u64 BE][payload]`，浮点一律大端。
//! 布局对照 SlimeVR-Tracker-ESP 源码（packets.h / consts.h），
//! 并经 SlimeVR Server v21.1.0 实测验证。
//!
//! Server 握手回复是特例：单字节 0x03 + "Hey OVR =D 5"，类型在 byte0。

pub const P_HEARTBEAT: u8 = 0;
pub const P_HANDSHAKE: u8 = 3;
pub const P_SENSOR_INFO: u8 = 15;
pub const P_ROTATION: u8 = 17;

// QMI8658 没有官方 SensorTypeID（官方只有 MPU/BNO/BMI/ICM/LSM 系列）。
// 借用 ICM45686（同为软融合 6 轴），Server 按普通旋转追踪器对待，实测接受。
pub const IMU_ID: u8 = 16;
pub const BOARD_CUSTOM: i32 = 4;
pub const MCU_ESP32: i32 = 2;
pub const PROTOCOL_VERSION: i32 = 22;
pub const FIRMWARE_VERSION: &str = "slimevr-tracker-rust-1.0";
pub const TRACKER_NAME: &str = "QMI8658-Tracker";
pub const SENSOR_OK: u8 = 1;
pub const SENSOR_DATATYPE_ROTATION: u8 = 0;
pub const DATA_TYPE_NORMAL: u8 = 1;

/// 顺序写入器：所有多字节字段大端。
struct W<'a> {
    buf: &'a mut [u8],
    pos: usize,
}

impl<'a> W<'a> {
    fn new(buf: &'a mut [u8], ptype: u8, pn: u64) -> Self {
        let mut w = Self { buf, pos: 0 };
        w.bytes(&[0, 0, 0, ptype]);
        w.u64(pn);
        w
    }
    fn bytes(&mut self, b: &[u8]) {
        self.buf[self.pos..self.pos + b.len()].copy_from_slice(b);
        self.pos += b.len();
    }
    fn u8(&mut self, v: u8) {
        self.bytes(&[v]);
    }
    fn u64(&mut self, v: u64) {
        self.bytes(&v.to_be_bytes());
    }
    fn i32(&mut self, v: i32) {
        self.bytes(&v.to_be_bytes());
    }
    fn f32(&mut self, v: f32) {
        self.bytes(&v.to_be_bytes());
    }
    fn short_str(&mut self, s: &str) {
        let b = s.as_bytes();
        self.u8(b.len() as u8);
        self.bytes(b);
    }
    fn done(self) -> usize {
        self.pos
    }
}

/// 握手（发现）包。mac 为 WiFi STA MAC，Server 用它识别设备。
pub fn handshake(buf: &mut [u8], mac: &[u8; 6]) -> usize {
    let mut w = W::new(buf, P_HANDSHAKE, 0);
    w.i32(BOARD_CUSTOM);
    w.i32(IMU_ID as i32);
    w.i32(MCU_ESP32);
    w.i32(0); // imuInfo: address
    w.i32(0); // imuInfo: pin
    w.i32(0); // imuInfo: bus
    w.i32(PROTOCOL_VERSION);
    w.short_str(FIRMWARE_VERSION);
    w.bytes(mac);
    w.u8(0); // trackerType = rotation
    w.short_str(TRACKER_NAME);
    w.short_str("");
    w.short_str("QMI8658C");
    w.short_str("");
    w.short_str("");
    w.done()
}

/// 传感器信息包。position 为佩戴位置提示（Server GUI 可覆盖）。
pub fn sensor_info(buf: &mut [u8], position: u8, tps: f32) -> usize {
    let mut w = W::new(buf, P_SENSOR_INFO, 0);
    w.u8(0); // sensorId
    w.u8(SENSOR_OK);
    w.u8(IMU_ID);
    w.bytes(&0u16.to_be_bytes()); // SensorConfigBits
    w.u8(0); // hasCompletedRestCalibration
    w.u8(position);
    w.u8(SENSOR_DATATYPE_ROTATION);
    w.f32(tps); // 调试 TPS 字段
    w.f32(tps);
    w.done()
}

/// 旋转数据包。q = [x, y, z, w]，世界系 Y 朝上。
pub fn rotation(buf: &mut [u8], q: [f32; 4], pn: u64) -> usize {
    let mut w = W::new(buf, P_ROTATION, pn);
    w.u8(0); // sensorId
    w.u8(DATA_TYPE_NORMAL);
    w.f32(q[0]);
    w.f32(q[1]);
    w.f32(q[2]);
    w.f32(q[3]);
    w.u8(0); // accuracyInfo
    w.done()
}

pub fn heartbeat(buf: &mut [u8], pn: u64) -> usize {
    W::new(buf, P_HEARTBEAT, pn).done()
}

pub enum Rx {
    Handshake,
    Heartbeat,
    PingPong,
    Other,
}

pub fn classify(data: &[u8]) -> Rx {
    if data.len() >= 13 && data[0] == P_HANDSHAKE && &data[1..13] == b"Hey OVR =D 5" {
        return Rx::Handshake;
    }
    if data.len() > 3 {
        return match data[3] {
            1 => Rx::Heartbeat,
            10 => Rx::PingPong,
            _ => Rx::Other,
        };
    }
    Rx::Other
}