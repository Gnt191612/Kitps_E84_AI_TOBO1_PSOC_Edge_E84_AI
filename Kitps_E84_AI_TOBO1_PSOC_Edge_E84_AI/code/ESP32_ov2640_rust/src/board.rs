//! Board pinout and role detection for the GOOUUU ESP32-S3-CAM N16R8.
//!
//! The camera pins are fixed by the carrier board and match both the silkscreen
//! in the project documentation and Espressif's `BOARD_ESP32S3_GOOUUU` pinout.
//! They are repeated here as constants so the firmware has one authoritative
//! place to compare against the wiring guide.

#![allow(
    dead_code,
    reason = "pinout reference table, also documented in README/WIRING"
)]

use esp_hal::gpio::{Input, InputConfig, Pull};
use esp_hal::peripherals::GPIO14;

/// UART1 TX → H7 USART RX (GPIO1 on the module header).
pub const H7_UART_TX: u8 = 1;
/// UART1 RX ← H7 USART TX (GPIO2 on the module header).
pub const H7_UART_RX: u8 = 2;
/// Role strap: high = camera A / server, low or floating = camera B.
pub const ROLE_DETECT: u8 = 14;

/// OV2640 SCCB data (SIOD).
pub const CAM_SIOD: u8 = 4;
/// OV2640 SCCB clock (SIOC).
pub const CAM_SIOC: u8 = 5;
/// OV2640 VSYNC.
pub const CAM_VSYNC: u8 = 6;
/// OV2640 HREF.
pub const CAM_HREF: u8 = 7;
/// OV2640 PCLK.
pub const CAM_PCLK: u8 = 13;
/// OV2640 XCLK / MCLK.
pub const CAM_XCLK: u8 = 15;
/// OV2640 data bits D0..D7. Note that the low nibble is not in GPIO order.
pub const CAM_DATA: [u8; 8] = [11, 9, 8, 10, 12, 18, 17, 16];

/// Which of the two otherwise-identical camera boards this is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Role {
    /// GPIO14 high: primary camera.
    A,
    /// GPIO14 low/floating: secondary camera.
    B,
}

impl Role {
    pub const fn name(self) -> &'static str {
        match self {
            Self::A => "A",
            Self::B => "B",
        }
    }
}

/// Configure GPIO14 as a pulled-down input and read the board role.
///
/// The original firmware used `GPIO_PULLDOWN_ONLY`; GPIO14 is free on this
/// carrier (it is not one of the camera data pins).
pub fn detect_role(pin: GPIO14<'static>) -> Role {
    let input = Input::new(pin, InputConfig::default().with_pull(Pull::Down));
    if input.is_high() { Role::A } else { Role::B }
}
