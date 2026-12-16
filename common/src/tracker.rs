//! SlimeVR UDP 客户端状态机：
//! 广播发现（1 Hz）→ 握手锁定 Server → 100 Hz 旋转数据 + 心跳/乒乓应答。

use std::net::{IpAddr, Ipv4Addr, SocketAddr, SocketAddrV4, UdpSocket};
use std::time::{Duration, Instant};

use crate::protocol;

const SERVER_PORT: u16 = 6969;
const DISCOVERY_INTERVAL: Duration = Duration::from_secs(1);
const INFO_INTERVAL: Duration = Duration::from_secs(1);

pub struct Tracker {
    sock: UdpSocket,
    server: Option<SocketAddr>,
    static_server: Option<Ipv4Addr>,
    pn: u64,
    last_disc: Instant,
    last_info: Instant,
    pub rot_sent: u32,
}

impl Tracker {
    pub fn new(static_server: Option<Ipv4Addr>) -> std::io::Result<Self> {
        let sock = UdpSocket::bind("0.0.0.0:0")?;
        sock.set_broadcast(true)?;
        sock.set_nonblocking(true)?;
        let now = Instant::now();
        Ok(Self {
            sock,
            server: None,
            static_server,
            pn: 0,
            last_disc: now.checked_sub(DISCOVERY_INTERVAL).unwrap_or(now),
            last_info: now.checked_sub(INFO_INTERVAL).unwrap_or(now),
            rot_sent: 0,
        })
    }

    pub fn connected(&self) -> bool {
        self.server.is_some()
    }

    pub fn server_ip(&self) -> Option<Ipv4Addr> {
        self.server.map(|a| match a.ip() {
            IpAddr::V4(v) => v,
            _ => Ipv4Addr::UNSPECIFIED,
        })
    }

    pub fn set_static_server(&mut self, ip: Option<Ipv4Addr>) {
        self.static_server = ip;
    }

    fn next_pn(&mut self) -> u64 {
        self.pn = self.pn.wrapping_add(1);
        self.pn
    }

    fn send(&self, data: &[u8], dst: SocketAddr) {
        let _ = self.sock.send_to(data, dst);
    }

    /// 非阻塞排空接收队列，处理握手回复 / 心跳 / 乒乓。
    pub fn poll_rx(&mut self) {
        let mut buf = [0u8; 512];
        loop {
            match self.sock.recv_from(&mut buf) {
                Ok((n, addr)) => match protocol::classify(&buf[..n]) {
                    protocol::Rx::Handshake => {
                        if self.server.is_none() {
                            log::info!("Server 握手成功: {addr}");
                        }
                        self.server = Some(addr);
                    }
                    protocol::Rx::Heartbeat => {
                        let mut hb = [0u8; 16];
                        let len = protocol::heartbeat(&mut hb, self.next_pn());
                        self.send(&hb[..len], addr);
                    }
                    protocol::Rx::PingPong => {
                        self.send(&buf[..n], addr);
                    }
                    protocol::Rx::Other => {}
                },
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => break,
                Err(_) => break,
            }
        }
    }

    /// 每个主循环调用；send_rot 为 true 且已连接时按 100 Hz 发旋转。
    pub fn tick(&mut self, q: [f32; 4], position: u8, send_rot: bool) {
        let now = Instant::now();
        let mut buf = [0u8; 256];
        let bcast = SocketAddr::V4(SocketAddrV4::new(Ipv4Addr::BROADCAST, SERVER_PORT));

        if self.server.is_none() && now.duration_since(self.last_disc) >= DISCOVERY_INTERVAL {
            let mac = crate::wifi::sta_mac();
            let len = protocol::handshake(&mut buf, &mac);
            self.send(&buf[..len], bcast);
            if let Some(ip) = self.static_server {
                self.send(&buf[..len], SocketAddr::V4(SocketAddrV4::new(ip, SERVER_PORT)));
            }
            self.last_disc = now;
        }

        if now.duration_since(self.last_info) >= INFO_INTERVAL {
            let len = protocol::sensor_info(&mut buf, position, 100.0);
            let dst = self.server.unwrap_or(bcast);
            self.send(&buf[..len], dst);
            self.last_info = now;
        }

        // 主循环硬定速 500 Hz，send_rot 每 5 次循环为 true → 干净的 100 Hz。
        // 不再叠加时间门控：两者会因循环抖动互相打架导致丢发。
        if send_rot {
            if let Some(dst) = self.server {
                let len = protocol::rotation(&mut buf, q, self.next_pn());
                self.send(&buf[..len], dst);
                self.rot_sent += 1;
            }
        }
    }
}