//! Output filters: a 5-sample mean filter and the 4-state (x, y, vx, vy)
//! Kalman filter used by the C tracker.
//!
//! The Kalman implementation deliberately keeps the same process/measurement
//! noise values as the original firmware (`Q = 10`, `R = 4`). Those values were
//! tuned on synthetic frames: Q=0.01 lagged a turning target by 3–4 px, while
//! Q=10 followed it with roughly 2.6 px peak error.

use crate::math::abs_f32;

const FILTER_WINDOW_SIZE: usize = 5;
const KF_PROCESS_NOISE: f32 = 10.0;
const KF_MEASURE_NOISE: f32 = 4.0;
const INITIAL_UNCERTAINTY: f32 = 100.0;

/// Simple moving-average filter.
#[derive(Debug, Clone, Copy)]
pub struct MeanFilter {
    x: [f32; FILTER_WINDOW_SIZE],
    y: [f32; FILTER_WINDOW_SIZE],
    sum_x: f32,
    sum_y: f32,
    head: usize,
    count: usize,
}

impl Default for MeanFilter {
    fn default() -> Self {
        Self::new()
    }
}

impl MeanFilter {
    pub const fn new() -> Self {
        Self {
            x: [0.0; FILTER_WINDOW_SIZE],
            y: [0.0; FILTER_WINDOW_SIZE],
            sum_x: 0.0,
            sum_y: 0.0,
            head: 0,
            count: 0,
        }
    }

    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// Add a measurement and return the mean of the samples seen so far.
    pub fn update(&mut self, x: f32, y: f32) -> (f32, f32) {
        if self.count == FILTER_WINDOW_SIZE {
            self.sum_x -= self.x[self.head];
            self.sum_y -= self.y[self.head];
        } else {
            self.count += 1;
        }
        self.x[self.head] = x;
        self.y[self.head] = y;
        self.sum_x += x;
        self.sum_y += y;
        self.head = (self.head + 1) % FILTER_WINDOW_SIZE;
        (
            self.sum_x / self.count as f32,
            self.sum_y / self.count as f32,
        )
    }
}

type Mat4 = [[f32; 4]; 4];

fn identity() -> Mat4 {
    let mut m = [[0.0f32; 4]; 4];
    for (i, row) in m.iter_mut().enumerate() {
        row[i] = 1.0;
    }
    m
}

fn mat_mul(a: &Mat4, b: &Mat4) -> Mat4 {
    let mut c = [[0.0f32; 4]; 4];
    for i in 0..4 {
        for j in 0..4 {
            c[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j] + a[i][3] * b[3][j];
        }
    }
    c
}

fn mat_add(a: &Mat4, b: &Mat4) -> Mat4 {
    let mut c = [[0.0f32; 4]; 4];
    for i in 0..4 {
        for j in 0..4 {
            c[i][j] = a[i][j] + b[i][j];
        }
    }
    c
}

fn mat_transpose(a: &Mat4) -> Mat4 {
    let mut t = [[0.0f32; 4]; 4];
    for i in 0..4 {
        for j in 0..4 {
            t[i][j] = a[j][i];
        }
    }
    t
}

fn mat_vec_mul(a: &Mat4, v: &[f32; 4]) -> [f32; 4] {
    let mut out = [0.0f32; 4];
    for i in 0..4 {
        out[i] = a[i][0] * v[0] + a[i][1] * v[1] + a[i][2] * v[2] + a[i][3] * v[3];
    }
    out
}

/// Constant-velocity 2D Kalman filter.
#[derive(Debug, Clone, Copy)]
pub struct KalmanFilter {
    x: f32,
    y: f32,
    vx: f32,
    vy: f32,
    covariance: Mat4,
    process_noise: f32,
    measurement_noise: f32,
    initialized: bool,
}

impl Default for KalmanFilter {
    fn default() -> Self {
        Self::new()
    }
}

impl KalmanFilter {
    pub fn new() -> Self {
        Self::with_noise(KF_PROCESS_NOISE, KF_MEASURE_NOISE)
    }

    pub fn with_noise(process_noise: f32, measurement_noise: f32) -> Self {
        let mut filter = Self {
            x: 0.0,
            y: 0.0,
            vx: 0.0,
            vy: 0.0,
            covariance: [[0.0; 4]; 4],
            process_noise,
            measurement_noise,
            initialized: false,
        };
        filter.reset();
        filter
    }

    pub fn reset(&mut self) {
        self.x = 0.0;
        self.y = 0.0;
        self.vx = 0.0;
        self.vy = 0.0;
        self.covariance = identity();
        for row in &mut self.covariance {
            for value in row.iter_mut() {
                *value *= INITIAL_UNCERTAINTY;
            }
        }
        self.initialized = false;
    }

    /// Whether a measurement has been applied (used to gate prediction).
    #[inline]
    pub const fn is_initialized(&self) -> bool {
        self.initialized
    }

    /// Constant-velocity prediction without changing the filter state.
    #[inline]
    pub fn predict(&self, dt: f32) -> (f32, f32) {
        if self.initialized {
            (self.x + self.vx * dt, self.y + self.vy * dt)
        } else {
            (self.x, self.y)
        }
    }

    /// Feed a measurement and return the filtered `(x, y)`.
    ///
    /// `dt` is in seconds; the caller clamps it to the same 0.033..0.5 s range
    /// as the C code.
    pub fn update(&mut self, meas_x: f32, meas_y: f32, dt: f32) -> (f32, f32) {
        if !self.initialized {
            self.x = meas_x;
            self.y = meas_y;
            self.vx = 0.0;
            self.vy = 0.0;
            self.initialized = true;
            return (meas_x, meas_y);
        }

        // F = [1 0 dt 0; 0 1 0 dt; 0 0 1 0; 0 0 0 1]
        let mut f = identity();
        f[0][2] = dt;
        f[1][3] = dt;

        // Predict state: x = F x.
        let predicted_state = mat_vec_mul(&f, &[self.x, self.y, self.vx, self.vy]);

        // Predict covariance: P = F P F^T + Q.
        let ft = mat_transpose(&f);
        let fp = mat_mul(&f, &self.covariance);
        let fpf = mat_mul(&fp, &ft);
        let mut q = [[0.0f32; 4]; 4];
        q[0][0] = self.process_noise;
        q[1][1] = self.process_noise;
        q[2][2] = self.process_noise * 10.0;
        q[3][3] = self.process_noise * 10.0;
        let predicted_covariance = mat_add(&fpf, &q);

        // S = H P H^T + R, where H selects x and y.
        let s00 = predicted_covariance[0][0] + self.measurement_noise;
        let s01 = predicted_covariance[0][1];
        let s10 = predicted_covariance[1][0];
        let s11 = predicted_covariance[1][1] + self.measurement_noise;

        let mut det = s00 * s11 - s01 * s10;
        if abs_f32(det) < 1.0e-10 {
            det = 1.0e-10;
        }
        let inv00 = s11 / det;
        let inv01 = -s01 / det;
        let inv10 = -s10 / det;
        let inv11 = s00 / det;

        // K = P H^T S^-1 (4x2).
        let mut k = [[0.0f32; 2]; 4];
        for i in 0..4 {
            k[i][0] = predicted_covariance[i][0] * inv00 + predicted_covariance[i][1] * inv10;
            k[i][1] = predicted_covariance[i][0] * inv01 + predicted_covariance[i][1] * inv11;
        }

        let innovation_x = meas_x - predicted_state[0];
        let innovation_y = meas_y - predicted_state[1];
        self.x = predicted_state[0] + k[0][0] * innovation_x + k[0][1] * innovation_y;
        self.y = predicted_state[1] + k[1][0] * innovation_x + k[1][1] * innovation_y;
        self.vx = predicted_state[2] + k[2][0] * innovation_x + k[2][1] * innovation_y;
        self.vy = predicted_state[3] + k[3][0] * innovation_x + k[3][1] * innovation_y;

        // P = (I - K H) P_pred.
        let mut ikh = identity();
        for i in 0..4 {
            ikh[i][0] -= k[i][0];
            ikh[i][1] -= k[i][1];
        }
        self.covariance = mat_mul(&ikh, &predicted_covariance);

        (self.x, self.y)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mean_filter_warms_up() {
        let mut filter = MeanFilter::new();
        assert_eq!(filter.update(10.0, 20.0), (10.0, 20.0));
        let (x, y) = filter.update(20.0, 40.0);
        assert!((x - 15.0).abs() < 1e-6);
        assert!((y - 30.0).abs() < 1e-6);
    }

    #[test]
    fn mean_filter_running_sum_matches_window() {
        let mut filter = MeanFilter::new();
        let samples = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0];
        for (index, &value) in samples.iter().enumerate() {
            let (x, y) = filter.update(value, value * 2.0);
            let start = index.saturating_sub(FILTER_WINDOW_SIZE - 1);
            let window = &samples[start..=index];
            let expected = window.iter().sum::<f32>() / window.len() as f32;
            assert!((x - expected).abs() < 1e-6, "sample {index}");
            assert!((y - expected * 2.0).abs() < 1e-6, "sample {index}");
        }
    }

    #[test]
    fn kalman_initializes_to_first_measurement() {
        let mut filter = KalmanFilter::new();
        assert_eq!(filter.update(100.0, 50.0, 0.033), (100.0, 50.0));
    }

    #[test]
    fn kalman_tracks_constant_velocity() {
        let mut filter = KalmanFilter::new();
        let mut last = (0.0, 0.0);
        for step in 0..40 {
            let t = step as f32 * 0.033;
            last = filter.update(100.0 + 50.0 * t, 60.0 + 10.0 * t, 0.033);
        }
        // By the end the filter should be close to the true position.
        assert!((last.0 - (100.0 + 50.0 * 39.0 * 0.033)).abs() < 3.0);
        assert!((last.1 - (60.0 + 10.0 * 39.0 * 0.033)).abs() < 3.0);
    }
}
