//! Sensor and link imperfections of the real robot that the simulator does not
//! have: raw SSL-Vision noise, latency and dropped frames, radio latency, IMU
//! noise and bias, and the IMU accel low-pass filter of `imu_task`. All are off
//! (ideal sensors) by default except the accel filter, which is part of the
//! firmware.

use serde::Deserialize;

#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(default)]
pub struct SensorParams {
    /// Inbound radio latency (ms): every packet from the software is handled
    /// this long after it arrives, plus a uniform random jitter in
    /// [0, `radio_jitter_ms`).
    pub radio_latency_ms: f32,
    pub radio_jitter_ms: f32,
    /// Outbound radio (telemetry) latency (ms): minimum one-way delay of every
    /// packet the robot sends.
    pub telemetry_latency_ms: f32,
    /// Scale of the measured telemetry jitter added on top of
    /// `telemetry_latency_ms` (0 = none, 1 = the real robot's distribution, see
    /// [`TELEMETRY_JITTER_QUANTILES_MS`]). Packets stay in order, so a late
    /// packet holds back the ones behind it, as on the real link.
    pub telemetry_jitter_scale: f32,
    /// Vision latency added on top of the radio latency (ms), plus a uniform
    /// random jitter in [0, `vision_jitter_ms`). The simulator's vision arrives
    /// without the camera and network pipeline delay of the real system.
    pub vision_latency_ms: f32,
    pub vision_jitter_ms: f32,
    /// Probability that a vision measurement is lost.
    pub vision_drop_prob: f32,
    /// Raw vision noise (standard deviation): position (m) and heading (rad).
    pub vision_noise_xy_m: f32,
    pub vision_noise_th_rad: f32,
    /// Gyro white noise (rad/s) and constant bias (rad/s).
    pub gyro_noise_radps: f32,
    pub gyro_bias_radps: f32,
    /// Accelerometer white noise before the firmware low-pass (m/s^2) and
    /// constant bias, robot frame (m/s^2).
    pub accel_noise_mps2: f32,
    pub accel_bias_mps2: [f32; 2],
    /// Apply the firmware's accel low-pass filter (cutoff from the controller's
    /// IMU_ACCEL parameter).
    pub accel_lpf: bool,
    /// Random seed (per robot: the robot id is added).
    pub seed: u64,
}

impl Default for SensorParams {
    fn default() -> Self {
        Self {
            radio_latency_ms: 0.0,
            radio_jitter_ms: 0.0,
            telemetry_latency_ms: 0.0,
            telemetry_jitter_scale: 0.0,
            vision_latency_ms: 0.0,
            vision_jitter_ms: 0.0,
            vision_drop_prob: 0.0,
            vision_noise_xy_m: 0.0,
            vision_noise_th_rad: 0.0,
            gyro_noise_radps: 0.0,
            gyro_bias_radps: 0.0,
            accel_noise_mps2: 0.0,
            accel_bias_mps2: [0.0, 0.0],
            accel_lpf: true,
            seed: 1,
        }
    }
}

/// Real robot 2 telemetry delay above its minimum (ms) at cumulative
/// probabilities 0, 5, 50, 95, 99 and 100 % (TDP capture `latency1`, 60 s, 6000
/// packets: host receive time minus robot tick time, clock offset and drift
/// removed). The tail comes from radio stalls.
pub const TELEMETRY_JITTER_QUANTILES_MS: [(f32, f32); 6] =
    [(0.0, 0.0), (0.05, 0.9), (0.5, 5.7), (0.95, 13.5), (0.99, 45.6), (1.0, 127.0)];

/// Sample the measured telemetry jitter (ms) by inverse-CDF interpolation.
pub fn sample_telemetry_jitter_ms(rng: &mut Rng) -> f32 {
    let u = rng.uniform();
    let q = &TELEMETRY_JITTER_QUANTILES_MS;
    for w in q.windows(2) {
        let ((p0, v0), (p1, v1)) = (w[0], w[1]);
        if u <= p1 {
            return v0 + (v1 - v0) * (u - p0) / (p1 - p0);
        }
    }
    q[q.len() - 1].1
}

/// Small deterministic random source (SplitMix64) with uniform and Gaussian
/// draws; reproducible runs need no external crate.
#[derive(Debug, Clone)]
pub struct Rng {
    state: u64,
    spare: Option<f32>,
}

impl Rng {
    pub fn new(seed: u64) -> Self {
        Self { state: seed ^ 0x9E37_79B9_7F4A_7C15, spare: None }
    }

    fn next_u64(&mut self) -> u64 {
        self.state = self.state.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.state;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    /// Uniform in [0, 1).
    pub fn uniform(&mut self) -> f32 {
        (self.next_u64() >> 40) as f32 / (1u64 << 24) as f32
    }

    /// Standard normal.
    pub fn normal(&mut self) -> f32 {
        if let Some(s) = self.spare.take() {
            return s;
        }
        let u1 = self.uniform().max(1e-7);
        let u2 = self.uniform();
        let r = libm::sqrtf(-2.0 * libm::logf(u1));
        let (s, c) = libm::sincosf(core::f32::consts::TAU * u2);
        self.spare = Some(r * s);
        r * c
    }

    /// Normal with standard deviation `std` (0 draws nothing).
    pub fn gauss(&mut self, std: f32) -> f32 {
        if std > 0.0 { std * self.normal() } else { 0.0 }
    }

    /// Uniform in [0, `max`) (0 draws nothing).
    pub fn jitter(&mut self, max: f32) -> f32 {
        if max > 0.0 { max * self.uniform() } else { 0.0 }
    }
}

/// Narrow-band noise: white noise through a second-order resonator (AR(2)),
/// scaled to unit standard deviation.
#[derive(Debug, Clone, Copy, Default)]
pub struct Resonator {
    a1: f32,
    a2: f32,
    gain: f32,
    x: [f32; 2],
}

impl Resonator {
    pub fn new(center_hz: f32, q: f32, dt: f32) -> Self {
        let w = core::f32::consts::TAU * center_hz * dt;
        let bw = core::f32::consts::TAU * center_hz / q.max(0.1) * dt;
        let r = libm::expf(-0.5 * bw);
        let (a1, a2) = (2.0 * r * libm::cosf(w), -r * r);
        // stationary variance of x[n] = a1 x[n-1] + a2 x[n-2] + e[n], var(e) = 1
        let var = (1.0 - a2) / ((1.0 + a2) * ((1.0 - a2) * (1.0 - a2) - a1 * a1));
        Self { a1, a2, gain: 1.0 / libm::sqrtf(var), x: [0.0; 2] }
    }

    /// Next sample, unit standard deviation in steady state.
    pub fn next(&mut self, rng: &mut Rng) -> f32 {
        let x = self.a1 * self.x[0] + self.a2 * self.x[1] + rng.normal();
        self.x = [x, self.x[0]];
        x * self.gain
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn telemetry_jitter_matches_measured_quantiles() {
        let mut r = Rng::new(3);
        let n = 200_000;
        let mut xs: Vec<f32> = (0..n).map(|_| sample_telemetry_jitter_ms(&mut r)).collect();
        xs.sort_by(|a, b| a.partial_cmp(b).unwrap());
        for &(p, v) in &TELEMETRY_JITTER_QUANTILES_MS[1..5] {
            let got = xs[(p * n as f32) as usize];
            // the tail above p99 is steep (45.6 -> 127 ms over 1 %), so allow more there
            let tol = if p > 0.98 { 0.15 } else { 0.05 };
            assert!((got - v).abs() < tol * v + 0.1, "p{p}: {got} vs {v}");
        }
        assert!(*xs.last().unwrap() <= 127.0);
    }

    #[test]
    fn gaussian_moments() {
        let mut r = Rng::new(7);
        let n = 200_000;
        let xs: Vec<f32> = (0..n).map(|_| r.gauss(2.0)).collect();
        let mean = xs.iter().sum::<f32>() / n as f32;
        let var = xs.iter().map(|x| (x - mean) * (x - mean)).sum::<f32>() / n as f32;
        assert!(mean.abs() < 0.02, "{mean}");
        assert!((var.sqrt() - 2.0).abs() < 0.02, "{}", var.sqrt());
    }

    #[test]
    fn resonator_has_unit_variance() {
        let mut rng = Rng::new(3);
        let mut res = Resonator::new(22.0, 2.0, 1e-3);
        let n = 400_000;
        let xs: Vec<f32> = (0..n).map(|_| res.next(&mut rng)).collect();
        let var = xs.iter().skip(1000).map(|x| x * x).sum::<f32>() / (n - 1000) as f32;
        assert!((var.sqrt() - 1.0).abs() < 0.05, "{}", var.sqrt());
    }
}
