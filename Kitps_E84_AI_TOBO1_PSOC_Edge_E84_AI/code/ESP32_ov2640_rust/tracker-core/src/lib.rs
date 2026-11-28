//! Platform-independent core for the KIT_PSE84_AI ESP32-S3 camera tracker.
//!
//! This crate contains the parts of the firmware that do not touch hardware:
//!
//! * the `AA 55 ... XOR` frame format and H7 command/result codecs,
//! * RGB565 → grayscale conversion and gradient extraction,
//! * the three-ROI (three high-gradient region) SAD template tracker,
//! * the Kalman / mean output filters and the pan/tilt PID controller.
//!
//! It is `no_std` in firmware builds and builds as a normal host library for
//! tests (`cargo test-host` at the workspace root). Keeping the hardware out of
//! this crate is what makes the tracking algorithm testable on a PC.

#![cfg_attr(not(test), no_std)]

pub mod control;
pub mod filter;
pub mod math;
pub mod protocol;
pub mod tracker;
pub mod vision;

pub use control::Pid;
pub use tracker::{TrackState, Tracker, TrackerOutput};
pub use vision::{IMAGE_HEIGHT, IMAGE_WIDTH, PIXEL_TO_MM, RGB565_FRAME_BYTES};
