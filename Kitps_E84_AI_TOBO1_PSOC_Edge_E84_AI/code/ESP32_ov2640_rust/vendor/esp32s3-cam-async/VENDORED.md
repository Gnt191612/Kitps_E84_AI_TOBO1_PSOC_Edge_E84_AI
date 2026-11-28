# Vendored `esp32s3-cam-async`

Source: <https://github.com/cbruiz/esp32s3-cam-async>, crate version `0.1.0`,
dual-licensed MIT / Apache-2.0 (see `LICENSE-MIT`, `LICENSE-APACHE`).

## Why it is vendored

The upstream release targets `esp-hal` 1.1. Two API renames in `esp-hal` 1.2
break it:

- `esp_hal::dma::AnyGdmaRxChannel` → `esp_hal::dma::AhbGdmaRxChannel`
- `DmaPeripheral::LcdCam` was replaced by the generated
  `DmaPeripheral::LCD_CAM` constant; its numeric value is private in 1.2.

## Patches

1. `src/driver.rs`: use `AhbGdmaRxChannel` for the DMA handle.
2. `src/driver.rs`: pass the raw ESP32-S3 LCD_CAM DMA selector (`5`) to
   `set_peripheral`, with a comment pointing at the `esp-metadata` table.
3. `Cargo.toml`: depend on `esp-hal = "1.2"`, drop unused dev-dependencies and
   examples, and default to `ov2640` only.
4. Capture runs continuously with `EofMode::VsyncSignal`. On this board a
   QQVGA frame arrives as 38,336 bytes; the firmware zero-fills the missing
   64-byte AFIFO tail (the last half-row) in `src/tracking.rs`. `ByteLen` was
   tried but is not used: it occasionally drifted by 512 bytes and overflowed
   the stream ring.

No functional changes were made to the OV2640 register tables.
