//! KIT_PSE84_AI ESP32-S3-CAM visual tracker — Rust `no_std` firmware.
//!
//! This is a functional rewrite of `code/ESP32_ov2640` from the original
//! ESP-IDF project. It keeps the same wire protocol, camera pinout, tracking
//! algorithm and PID behaviour, but replaces the FreeRTOS/C structure with an
//! async `esp-hal` + `esp-rtos` application built around owned state.
//!
//! Board: GOOUUU ESP32-S3-CAM N16R8 (ESP32-S3, 16 MB flash, 8 MB PSRAM,
//! OV2640). The firmware does not use PSRAM; all frame workspaces are static
//! internal RAM.

#![no_std]
#![no_main]
#![deny(
    clippy::mem_forget,
    reason = "esp-hal types often own DMA buffers; forgetting them would leak the transfer."
)]
#![deny(clippy::large_stack_frames)]

mod board;
mod camera;
#[cfg(any(feature = "self-test", feature = "preview-track"))]
mod self_test;
#[cfg(feature = "telemetry")]
mod telemetry;
mod tracking;
mod uart_link;

use defmt::{error, info};
use embassy_sync::channel::Channel;
use esp_hal::{
    clock::CpuClock,
    dma::DmaChannel,
    i2c::master::{Config as I2cConfig, I2c},
    time::Rate,
    timer::timg::TimerGroup,
};
use esp_rtos::embassy::Executor;
use esp32s3_cam_async::AsyncCameraDriver;
use kipts_tracker_core::vision::{IMAGE_PIXELS, RGB565_FRAME_BYTES};
use static_cell::{ConstStaticCell, StaticCell};

// The ESP-IDF bootloader expects an application descriptor in the image.
esp_bootloader_esp_idf::esp_app_desc!();
use panic_rtt_target as _;

static EXECUTOR: StaticCell<Executor> = StaticCell::new();
static COMMANDS: StaticCell<uart_link::CommandChannel> = StaticCell::new();

// Large DMA/frame workspaces are placed in .bss by ConstStaticCell, so they are
// never constructed on the (small) boot stack.
static RGB_FRAME: ConstStaticCell<[u8; RGB565_FRAME_BYTES]> =
    ConstStaticCell::new([0u8; RGB565_FRAME_BYTES]);
static GRAY_FRAME: ConstStaticCell<[u8; IMAGE_PIXELS]> = ConstStaticCell::new([0u8; IMAGE_PIXELS]);
static GRADIENT: ConstStaticCell<[u8; IMAGE_PIXELS]> = ConstStaticCell::new([0u8; IMAGE_PIXELS]);
static CAMERA_CHUNK: ConstStaticCell<[u8; camera::STREAM_SIZE]> =
    ConstStaticCell::new([0u8; camera::STREAM_SIZE]);
#[allow(
    clippy::large_stack_frames,
    reason = "main only owns small peripheral handles; frame workspaces are static"
)]
#[esp_hal::main]
fn main() -> ! {
    rtt_target::rtt_init_defmt!();
    info!("kipts-esp32s3 boot (no_std Rust rewrite)");

    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
    let peripherals = esp_hal::init(config);

    // esp-rtos provides the Embassy executor and the time driver. It must run
    // before the OV2640 init's `embassy_time::Timer` delays.
    let timer_group = TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(timer_group.timer0, peripherals.FROM_CPU_INTR0);
    info!("esp-rtos started");

    let role = board::detect_role(peripherals.GPIO14);
    info!("board role: {} (GPIO14)", role.name());

    // The camera must be created (and XCLK started) before probing the OV2640
    // over SCCB; otherwise the sensor does not acknowledge its address.
    let camera = match AsyncCameraDriver::new(
        peripherals.LCD_CAM,
        peripherals.DMA_CH0.split().0,
        camera::camera_config(),
        camera::RGB565_CONVERTER,
        peripherals.GPIO15, // MCLK / XCLK
        peripherals.GPIO13, // PCLK
        peripherals.GPIO6,  // VSYNC
        peripherals.GPIO7,  // HREF
        peripherals.GPIO11, // D0
        peripherals.GPIO9,  // D1
        peripherals.GPIO8,  // D2
        peripherals.GPIO10, // D3
        peripherals.GPIO12, // D4
        peripherals.GPIO18, // D5
        peripherals.GPIO17, // D6
        peripherals.GPIO16, // D7
    ) {
        Ok(driver) => {
            match I2c::new(
                peripherals.I2C0,
                I2cConfig::default().with_frequency(Rate::from_khz(100)),
            ) {
                Ok(i2c) => {
                    let i2c = i2c.with_sda(peripherals.GPIO4).with_scl(peripherals.GPIO5);
                    info!("camera peripheral configured");
                    Some(camera::CameraParts { driver, i2c })
                }
                Err(error) => {
                    error!("I2C0 init failed: {:?}", defmt::Debug2Format(&error));
                    None
                }
            }
        }
        Err(error) => {
            error!("LCD_CAM init failed: {:?}", defmt::Debug2Format(&error));
            None
        }
    };

    let uart = match uart_link::init(peripherals.UART1, peripherals.GPIO1, peripherals.GPIO2) {
        Ok(uart) => uart,
        Err(error) => {
            error!("UART1 init failed: {:?}", defmt::Debug2Format(&error));
            panic!("cannot start without the H7 UART");
        }
    };

    let commands = COMMANDS.init(Channel::new());
    let command_sender = commands.sender();
    let command_receiver = commands.receiver();

    let rgb = RGB_FRAME.take();
    let gray = GRAY_FRAME.take();
    let grad = GRADIENT.take();
    let chunk = CAMERA_CHUNK.take();
    let executor = EXECUTOR.init(Executor::new());
    executor.run(|spawner| {
        #[cfg(feature = "telemetry-usb")]
        let telemetry = telemetry::init_usb(peripherals.USB_DEVICE, spawner);
        #[cfg(all(feature = "telemetry", not(feature = "telemetry-usb")))]
        let telemetry = telemetry::init(peripherals.UART0, peripherals.GPIO43, spawner);

        #[cfg(any(feature = "self-test", feature = "preview-track"))]
        spawner.spawn(self_test::task(command_sender).unwrap());
        spawner.spawn(uart_link::rx_task(uart.rx, command_sender).unwrap());
        spawner.spawn(
            tracking::tracking_task(
                camera,
                uart.tx,
                command_receiver,
                tracking::TrackingResources {
                    rgb,
                    gray,
                    grad,
                    chunk,
                    role,
                    #[cfg(feature = "telemetry")]
                    telemetry,
                },
            )
            .unwrap(),
        );
    });
}
