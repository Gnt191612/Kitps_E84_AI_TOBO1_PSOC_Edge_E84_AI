//! Pan/tilt PID controller.
//!
//! The ESP32 does not drive the servos; it only reports the control values and
//! the H7 applies them (`GIMBAL_PAN_STEP_MAX / GIMBAL_CTRL_INPUT_MAX = 2° / 400`).
//! Keeping the controller independent from any GPIO makes the tuning testable.

/// Default proportional gain from the original firmware.
pub const DEFAULT_KP: f32 = 2.5;
/// Default integral gain.
pub const DEFAULT_KI: f32 = 0.05;
/// Default derivative gain.
pub const DEFAULT_KD: f32 = 0.5;
/// Desired target X at the centre of the 160-pixel frame (pseudo-mm).
pub const CENTER_X_MM: f32 = 150.0;
/// Desired target Y at the centre of the 120-pixel frame (pseudo-mm).
pub const CENTER_Y_MM: f32 = 112.5;
const CTRL_MAX: f32 = 400.0;
const INTEGRAL_LIMIT: f32 = 200.0;

/// Two-axis PID controller with clamped integral and output.
#[derive(Debug, Clone, Copy)]
pub struct Pid {
    kp: f32,
    ki: f32,
    kd: f32,
    integral_x: f32,
    integral_y: f32,
    prev_error_x: f32,
    prev_error_y: f32,
    output_x: f32,
    output_y: f32,
}

impl Default for Pid {
    fn default() -> Self {
        Self::new()
    }
}

impl Pid {
    pub const fn new() -> Self {
        Self::with_gains(DEFAULT_KP, DEFAULT_KI, DEFAULT_KD)
    }

    pub const fn with_gains(kp: f32, ki: f32, kd: f32) -> Self {
        Self {
            kp,
            ki,
            kd,
            integral_x: 0.0,
            integral_y: 0.0,
            prev_error_x: 0.0,
            prev_error_y: 0.0,
            output_x: 0.0,
            output_y: 0.0,
        }
    }

    /// Clear the integrator, derivative history and outputs, keeping the gains.
    pub fn reset(&mut self) {
        self.integral_x = 0.0;
        self.integral_y = 0.0;
        self.prev_error_x = 0.0;
        self.prev_error_y = 0.0;
        self.output_x = 0.0;
        self.output_y = 0.0;
    }

    /// Update the controller with a target position in pseudo-mm.
    pub fn update(&mut self, target_x_mm: f32, target_y_mm: f32) {
        let error_x = target_x_mm - CENTER_X_MM;
        let error_y = target_y_mm - CENTER_Y_MM;

        self.integral_x = (self.integral_x + error_x).clamp(-INTEGRAL_LIMIT, INTEGRAL_LIMIT);
        self.integral_y = (self.integral_y + error_y).clamp(-INTEGRAL_LIMIT, INTEGRAL_LIMIT);

        let derivative_x = error_x - self.prev_error_x;
        let derivative_y = error_y - self.prev_error_y;

        self.output_x = (self.kp * error_x + self.ki * self.integral_x + self.kd * derivative_x)
            .clamp(-CTRL_MAX, CTRL_MAX);
        self.output_y = (self.kp * error_y + self.ki * self.integral_y + self.kd * derivative_y)
            .clamp(-CTRL_MAX, CTRL_MAX);

        self.prev_error_x = error_x;
        self.prev_error_y = error_y;
    }

    /// Last computed `(pan, tilt)` control values.
    pub const fn output(&self) -> (f32, f32) {
        (self.output_x, self.output_y)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn centred_target_produces_no_output() {
        let mut pid = Pid::new();
        pid.update(CENTER_X_MM, CENTER_Y_MM);
        assert_eq!(pid.output(), (0.0, 0.0));
    }

    #[test]
    fn output_is_clamped() {
        let mut pid = Pid::new();
        for _ in 0..100 {
            pid.update(10_000.0, -10_000.0);
        }
        let (pan, tilt) = pid.output();
        assert!((pan - 400.0).abs() < 1e-6);
        assert!((tilt + 400.0).abs() < 1e-6);
    }

    #[test]
    fn reset_clears_state_but_keeps_gains() {
        let mut pid = Pid::with_gains(1.0, 2.0, 3.0);
        pid.update(160.0, 120.0);
        pid.reset();
        assert_eq!(pid.output(), (0.0, 0.0));
        pid.update(160.0, 120.0);
        assert!((pid.output().0 - (10.0 + 2.0 * 10.0 + 3.0 * 10.0)).abs() < 1e-6);
    }
}
