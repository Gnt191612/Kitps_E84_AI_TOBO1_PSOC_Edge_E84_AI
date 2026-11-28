//! OV2640 camera setup and streaming DMA capture.
//!
//! The sensor register programming is delegated to the vendored
//! `esp32s3-cam-async` crate (its OV2640 tables are the esp32-camera/OpenMV
//! tables). The capture path keeps the LCD_CAM DMA running continuously, like
//! the original esp32-camera `fb_get()` loop, because re-arming the peripheral
//! with `cam_reset` once per frame costs an extra VSYNC period (about 10 fps
//! instead of 25 fps).
//!
//! VSYNC is the frame boundary. The LCD_CAM AFIFO tail (64 bytes here) arrives
//! after the VSYNC EOF, so the streaming driver reports 38,336 bytes for a
//! 38,400-byte QQVGA frame. The application zero-fills that last half-row; the
//! tracker never uses the bottom row.

use defmt::{info, warn};
use esp_hal::{
    Blocking, dma_rx_stream_buffer,
    i2c::master::I2c,
    lcd_cam::ByteOrder,
    lcd_cam::cam::{Config as CamConfig, EofMode, VhdeMode, VsyncFilterThreshold},
};
#[cfg(feature = "self-test")]
use esp32s3_cam_async::ov2640::registers::{BANK_SEL, BANK_SENSOR, COM7};
use esp32s3_cam_async::{
    AsyncCameraDriver, CameraCapture, CaptureConfig, ConverterMode,
    ov2640::{ClockConfig, Ov2640, Ov2640Config, PixelFormat, Resolution},
};

/// XCLK fed to the OV2640 and used by the LCD_CAM clock divider.
///
/// 20 MHz matches the original esp32-camera build and yields ~25 fps at QQVGA.
pub const XCLK: ClockConfig = ClockConfig::HIGH_FPS;

/// DMA ring size. 32 KiB absorbs ~33 ms of streaming at 20 MHz while the
/// tracker consumes the previous frame (initial model building costs ~15 ms).
pub const STREAM_SIZE: usize = 32 * 1024;
/// DMA descriptor size inside the ring.
pub const STREAM_CHUNK: usize = 1024;

/// Everything the tracking task needs to bring up the sensor.
pub struct CameraParts {
    pub driver: AsyncCameraDriver<'static>,
    pub i2c: I2c<'static, Blocking>,
}

/// Errors from the camera bring-up path.
#[derive(Debug, Clone, Copy, defmt::Format)]
pub enum CameraError {
    /// The OV2640 did not acknowledge or its register write failed.
    Sccb,
    /// The DMA stream could not be armed.
    Dma,
}

/// Camera peripheral configuration shared by bring-up and diagnostics.
pub fn camera_config() -> CamConfig {
    CamConfig::default()
        .with_frequency(XCLK.xclk())
        .with_eof_mode(EofMode::VsyncSignal)
        .with_vh_de_mode(VhdeMode::De)
        .with_vsync_filter_threshold(VsyncFilterThreshold::Four)
        .with_byte_order(ByteOrder::Native)
        .with_enable_2byte_mode(false)
}

/// Probe the OV2640, load the RGB565 QQVGA sequence and arm the stream.
pub async fn init_sensor(parts: CameraParts) -> Result<CameraCapture<'static>, CameraError> {
    let CameraParts { driver, mut i2c } = parts;

    let sensor = Ov2640::new(Ov2640Config {
        format: PixelFormat::Rgb565,
        resolution: Resolution::Qqvga,
        clock: XCLK,
        ..Default::default()
    });

    sensor.check_id(&mut i2c).map_err(|error| {
        warn!(
            "OV2640 SCCB probe failed: {:?}",
            defmt::Debug2Format(&error)
        );
        CameraError::Sccb
    })?;

    sensor.init(&mut i2c).await.map_err(|error| {
        warn!(
            "OV2640 register init failed: {:?}",
            defmt::Debug2Format(&error)
        );
        CameraError::Sccb
    })?;
    info!(
        "OV2640 ready: RGB565 QQVGA @ {} MHz XCLK",
        XCLK.xclk().as_mhz()
    );

    #[cfg(feature = "self-test")]
    {
        // Static high-contrast test pattern, so camera/tracker bring-up does not
        // depend on whatever texture happens to be in front of the lens.
        // COM7 lives in the sensor bank. The crate's init leaves the DSP bank
        // selected, so select the bank explicitly before writing the test bit.
        sensor
            .write_reg(&mut i2c, BANK_SEL, BANK_SENSOR)
            .map_err(|error| {
                warn!(
                    "OV2640 bank select failed: {:?}",
                    defmt::Debug2Format(&error)
                );
                CameraError::Sccb
            })?;
        sensor.write_reg(&mut i2c, COM7, 0x02).map_err(|error| {
            warn!(
                "OV2640 colour-bar enable failed: {:?}",
                defmt::Debug2Format(&error)
            );
            CameraError::Sccb
        })?;
        info!("self-test: OV2640 colour bar enabled");
    }

    let stream = dma_rx_stream_buffer!(STREAM_SIZE, STREAM_CHUNK);
    let mut capture = CameraCapture::new(
        driver,
        stream,
        CaptureConfig {
            dma_wait_timeout_ms: 500,
            dma_recovery_delay_ms: 2,
        },
    );
    capture.start().map_err(|error| {
        warn!("camera DMA start failed: {:?}", defmt::Debug2Format(&error));
        CameraError::Dma
    })?;
    info!("camera DMA armed ({} byte ring)", STREAM_SIZE);
    Ok(capture)
}

/// Converter mode required by the OV2640 RGB565 byte stream.
pub const RGB565_CONVERTER: ConverterMode = ConverterMode::Bypass;
