//! Mahony 互补滤波，内部世界系 **Z 朝上**（经典 Madgwick/Mahony 约定，与旧项目一致）。
//!
//! 四元数顺序 [x, y, z, w]，表示机体→世界的旋转。
//! **上线直出 Z-up**（`quat()`），不做坐标系转换；佩戴/航向由 Server 的 reset 对齐。
//! `quat_y_up()` 保留作参考（等价旧桥接 QUAT_Z_TO_Y），当前未使用。
//! 6 轴融合：加速度修倾角，陀螺积分航向（yaw 由 Server 的 yaw reset 对齐）。

const DEG2RAD: f32 = core::f32::consts::PI / 180.0;
const RAD2DEG: f32 = 180.0 / core::f32::consts::PI;
const KP: f32 = 2.0;
const KI: f32 = 0.02;
const INTEGRAL_LIMIT: f32 = 0.3; // rad/s，防积分饱和
const BIAS_TAU_S: f32 = 20.0; // 在线零偏时间常数

pub struct Mahony {
    q: [f32; 4],
    integral: [f32; 3],
    pub bias_dps: [f32; 3],
}

impl Mahony {
    pub fn new() -> Self {
        Self {
            q: [0.0, 0.0, 0.0, 1.0],
            integral: [0.0; 3],
            bias_dps: [0.0; 3],
        }
    }

    /// 用静止时的重力方向初始化姿态：把机体测得的加速度对齐到世界 +Z。
    pub fn init_from_acc(&mut self, acc: [f32; 3]) {
        self.q = quat_align_to_z(acc);
        self.integral = [0.0; 3];
    }

    /// 上线直出的内部 Z-up 四元数。
    pub fn quat(&self) -> [f32; 4] {
        self.q
    }

    /// （保留参考，当前未使用）SlimeVR Y-up 四元数：q_out = R_x(-90°) ⊗ q。
    /// R_x(-90°) 的 [x,y,z,w] = [-s, 0, 0, s]，s = √0.5，把世界 +Z 转到 +Y。
    /// 展开 Hamilton 乘法得 q_out = s·[x-w, y+z, z-y, w+x]（与旧桥接 QUAT_Z_TO_Y 等价）。
    #[allow(dead_code)]
    pub fn quat_y_up(&self) -> [f32; 4] {
        const S: f32 = core::f32::consts::FRAC_1_SQRT_2;
        let [x, y, z, w] = self.q;
        [S * (x - w), S * (y + z), S * (z - y), S * (w + x)]
    }

    pub fn update(&mut self, gyro_dps: [f32; 3], acc_g: [f32; 3], dt: f32) {
        if dt <= 0.0 || dt > 0.1 {
            return;
        }
        let mut g = [
            (gyro_dps[0] - self.bias_dps[0]) * DEG2RAD,
            (gyro_dps[1] - self.bias_dps[1]) * DEG2RAD,
            (gyro_dps[2] - self.bias_dps[2]) * DEG2RAD,
        ];
        let an = norm3(acc_g);
        // 只在接近 1g 时信任加速度（排除剧烈线加速）
        if an > 0.8 && an < 1.2 {
            let a = [acc_g[0] / an, acc_g[1] / an, acc_g[2] / an];
            let [x, y, z, w] = self.q;
            // 世界 +Z 在机体系中的估计方向 = R^T · e_z（R 的第三行）。
            // 注意是 R^T 不是 R：q 表示机体→世界，要把世界 up 转进机体系与实测重力比较。
            let v = [
                2.0 * (x * z - w * y),
                2.0 * (y * z + w * x),
                1.0 - 2.0 * (x * x + y * y),
            ];
            let e = cross(a, v);
            for i in 0..3 {
                self.integral[i] =
                    (self.integral[i] + KI * e[i] * dt).clamp(-INTEGRAL_LIMIT, INTEGRAL_LIMIT);
                g[i] += KP * e[i] + self.integral[i];
            }
        }
        // 四元数积分：q += 0.5 * q ⊗ (0, g) * dt
        let [x, y, z, w] = self.q;
        let h = 0.5 * dt;
        self.q = [
            x + h * (w * g[0] + y * g[2] - z * g[1]),
            y + h * (w * g[1] + z * g[0] - x * g[2]),
            z + h * (w * g[2] + x * g[1] - y * g[0]),
            w + h * (-x * g[0] - y * g[1] - z * g[2]),
        ];
        let n = norm4(self.q);
        if n > 1e-9 {
            for v in &mut self.q {
                *v /= n;
            }
        }
    }

    /// 静止时缓慢跟踪陀螺零偏。判据：残差小且加速度模长接近 1g。
    pub fn track_bias(&mut self, gyro_dps: [f32; 3], acc_g: [f32; 3], dt: f32) {
        let resid = norm3([
            gyro_dps[0] - self.bias_dps[0],
            gyro_dps[1] - self.bias_dps[1],
            gyro_dps[2] - self.bias_dps[2],
        ]);
        let an = norm3(acc_g);
        if resid < 2.5 && an > 0.9 && an < 1.1 {
            let k = dt / BIAS_TAU_S;
            for i in 0..3 {
                self.bias_dps[i] += (gyro_dps[i] - self.bias_dps[i]) * k;
            }
        }
    }

    /// 姿态把实测重力送到世界 +Z 的夹角（度），静止时应接近 0。
    pub fn tilt_deg(&self, acc_g: [f32; 3]) -> f32 {
        let an = norm3(acc_g);
        if an < 1e-6 {
            return 0.0;
        }
        let a = [acc_g[0] / an, acc_g[1] / an, acc_g[2] / an];
        let [x, y, z, w] = self.q;
        // R · a 的 Z 分量（R 的第三行）
        let rz = 2.0 * (x * z - w * y) * a[0]
            + 2.0 * (y * z + w * x) * a[1]
            + (1.0 - 2.0 * (x * x + y * y)) * a[2];
        rz.clamp(-1.0, 1.0).acos() * RAD2DEG
    }
}

/// 求把向量 a 旋转到 +Z 的四元数（最短弧）。
fn quat_align_to_z(acc: [f32; 3]) -> [f32; 4] {
    let n = norm3(acc);
    if n < 1e-6 {
        return [0.0, 0.0, 0.0, 1.0];
    }
    let a = [acc[0] / n, acc[1] / n, acc[2] / n];
    let dot = a[2]; // a · (0,0,1)
    if dot > 0.9999 {
        return [0.0, 0.0, 0.0, 1.0];
    }
    if dot < -0.9999 {
        return [1.0, 0.0, 0.0, 0.0]; // 绕 X 转 180°
    }
    let axis = cross(a, [0.0, 0.0, 1.0]);
    let s = ((1.0 + dot) * 2.0).sqrt();
    [axis[0] / s, axis[1] / s, axis[2] / s, s * 0.5]
}

pub fn norm3(v: [f32; 3]) -> f32 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
}

fn norm4(v: [f32; 4]) -> f32 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2] + v[3] * v[3]).sqrt()
}

fn cross(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}