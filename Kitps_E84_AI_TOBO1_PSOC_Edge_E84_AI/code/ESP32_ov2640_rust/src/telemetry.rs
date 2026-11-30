//! Optional PC monitor stream on UART0 (the board's USB-UART port).
//!
//! This is deliberately separate from the H7 UART1 link: UART0 only carries a
//! best-effort preview for development, while UART1 remains byte-compatible
//! with the STM32H7. The feature is off by default; when enabled, frames are
//! never sent synchronously from the tracker task. A one-slot channel drops
//! previews if the PC/usb bridge cannot keep up.
//!
//! Wire format (little endian):
//!
//! `A5 5A | version=1 | type | len_lo len_hi | seq_lo seq_hi | payload | crc16`
//!
//! CRC-16/CCITT-FALSE over `version .. payload` (the two magic bytes are not
//! included). Image payload: `w, h, format, reserved, data...`; format 0 is
//! gray8, format 1 is RGB565 little-endian. Tracking payload: see
//! `TRACK_PAYLOAD_LEN` and `send_track`.

use defmt::{info, warn};
use embassy_executor::Spawner;
use embassy_sync::{
    blocking_mutex::raw::CriticalSectionRawMutex,
    channel::{Channel, Receiver, Sender},
};
use esp_hal::Async;
use esp_hal::uart::{Config, UartTx};
#[cfg(feature = "telemetry-usb")]
use esp_hal::usb::usb_serial_jtag::{UsbSerialJtag, UsbSerialJtagTx};
use kipts_tracker_core::math::{clamp_i32, round_i32};
use kipts_tracker_core::tracker::{TrackState, Tracker};
#[cfg(not(feature = "preview-color"))]
use kipts_tracker_core::vision::IMAGE_PIXELS;
#[cfg(not(feature = "preview-hires"))]
use kipts_tracker_core::vision::IMAGE_WIDTH;
use kipts_tracker_core::vision::{PIXEL_TO_MM, RGB565_FRAME_BYTES, ROI_MAX};
use static_cell::StaticCell;

#[allow(
    dead_code,
    reason = "UART0 fallback is used when telemetry-usb is not selected"
)]
pub const BAUD: u32 = 921_600;
pub const MAGIC: [u8; 2] = [0xA5, 0x5A];
pub const VERSION: u8 = 1;
pub const TYPE_IMAGE: u8 = 1;
pub const TYPE_TRACK: u8 = 2;

#[cfg(not(feature = "preview-hires"))]
pub const PREVIEW_W: usize = 80;
#[cfg(not(feature = "preview-hires"))]
pub const PREVIEW_H: usize = 60;
#[cfg(feature = "preview-hires")]
pub const PREVIEW_W: usize = 160;
#[cfg(feature = "preview-hires")]
pub const PREVIEW_H: usize = 120;
pub const PREVIEW_BYTES: usize = PREVIEW_W * PREVIEW_H;
pub const PREVIEW_FORMAT: u8 = if cfg!(feature = "preview-color") {
    2
} else {
    0
};
// A colour frame is sent as eight RGB565 chunks. Each chunk is 4,800 bytes at
// 160x120, keeping the tracking-task stack well below the 64 KiB limit.
const PREVIEW_DATA_BYTES: usize = if cfg!(feature = "preview-color") {
    PREVIEW_BYTES / 4
} else {
    PREVIEW_BYTES
};

const HEADER_LEN: usize = 8;
const CRC_LEN: usize = 2;
const IMAGE_PAYLOAD_LEN: usize = 4 + PREVIEW_DATA_BYTES;
const IMAGE_PACKET_LEN: usize = HEADER_LEN + IMAGE_PAYLOAD_LEN + CRC_LEN;
const TRACK_PAYLOAD_LEN: usize = 58;
const TRACK_PACKET_LEN: usize = HEADER_LEN + TRACK_PAYLOAD_LEN + CRC_LEN;

/// Send an image preview every N processed frames (5 fps at the normal 25 fps).
pub const IMAGE_EVERY: u32 = if cfg!(feature = "preview-color") {
    // 160x120 RGB565 is 38.4 KiB; ~8.3 fps over USB CDC.
    3
} else if cfg!(feature = "telemetry-usb") {
    // USB CDC has enough bandwidth for ~12.5 previews/s.
    2
} else if cfg!(feature = "preview-hires") {
    10
} else {
    5
};

// Reserve enough slots for one complete colour preview, or a preview plus a
// track packet in the grayscale modes. The preview is queued before track.
const QUEUE_DEPTH: usize = if cfg!(feature = "preview-color") {
    16
} else {
    4
};
pub type MonitorChannel = Channel<CriticalSectionRawMutex, TelemetryPacket, QUEUE_DEPTH>;
pub type MonitorSender = Sender<'static, CriticalSectionRawMutex, TelemetryPacket, QUEUE_DEPTH>;
pub type MonitorReceiver = Receiver<'static, CriticalSectionRawMutex, TelemetryPacket, QUEUE_DEPTH>;

static CHANNEL: StaticCell<MonitorChannel> = StaticCell::new();

pub struct ImagePacket {
    bytes: [u8; IMAGE_PACKET_LEN],
}

pub struct TrackPacket {
    bytes: [u8; TRACK_PACKET_LEN],
}

#[allow(
    clippy::large_enum_variant,
    reason = "one preview slot is deliberately inline; telemetry must not allocate"
)]
pub enum TelemetryPacket {
    Image(ImagePacket),
    Track(TrackPacket),
}

impl TelemetryPacket {
    fn as_bytes(&self) -> &[u8] {
        match self {
            Self::Image(packet) => &packet.bytes,
            Self::Track(packet) => &packet.bytes,
        }
    }
}

/// Configure UART0 (TX GPIO43) and spawn the best-effort transmitter.
///
/// Returns `None` if the UART cannot be configured or the task pool is full;
/// the firmware then runs without monitoring.
#[allow(
    clippy::large_stack_frames,
    reason = "diagnostic packet construction runs on the 180 KiB main stack"
)]
#[allow(
    dead_code,
    reason = "UART0 fallback is used when telemetry-usb is not selected"
)]
pub fn init(
    uart: esp_hal::peripherals::UART0<'static>,
    tx: esp_hal::peripherals::GPIO43<'static>,
    spawner: Spawner,
) -> Option<MonitorSender> {
    let tx = match UartTx::new(uart, Config::default().with_baudrate(BAUD)) {
        Ok(uart_tx) => uart_tx.with_tx(tx).into_async(),
        Err(error) => {
            warn!(
                "telemetry UART0 init failed: {:?}",
                defmt::Debug2Format(&error)
            );
            return None;
        }
    };

    let channel = CHANNEL.init(Channel::new());
    let sender = channel.sender();
    let token = match tx_task(tx, channel.receiver()) {
        Ok(token) => token,
        Err(_) => {
            warn!("telemetry task pool full");
            return None;
        }
    };
    spawner.spawn(token);
    info!("telemetry UART0 up: 921600 8N1, TX=GPIO43");
    Some(sender)
}

/// USB Serial/JTAG CDC variant. The CH340 UART remains available for flashing.
#[cfg(feature = "telemetry-usb")]
#[allow(
    clippy::large_stack_frames,
    reason = "the task token holds the preview future in the task pool"
)]
pub fn init_usb(
    usb: esp_hal::peripherals::USB_DEVICE<'static>,
    spawner: Spawner,
) -> Option<MonitorSender> {
    let usb = UsbSerialJtag::new(usb).into_async();
    let (_rx, tx) = usb.split();

    let channel = CHANNEL.init(Channel::new());
    let sender = channel.sender();
    let token = match usb_tx_task(tx, channel.receiver()) {
        Ok(token) => token,
        Err(_) => {
            warn!("telemetry USB task pool full");
            return None;
        }
    };
    spawner.spawn(token);
    info!("telemetry USB Serial/JTAG CDC up");
    Some(sender)
}

#[cfg(feature = "telemetry-usb")]
#[allow(
    clippy::large_stack_frames,
    reason = "the async future is stored in the embassy task pool, not on the stack"
)]
#[embassy_executor::task]
async fn usb_tx_task(mut tx: UsbSerialJtagTx<'static, Async>, receiver: MonitorReceiver) {
    loop {
        let packet = receiver.receive().await;
        if embedded_io_async::Write::write(&mut tx, packet.as_bytes())
            .await
            .is_err()
        {
            warn!("telemetry USB write failed");
        }
    }
}

#[allow(
    clippy::large_stack_frames,
    reason = "the async future is stored in the embassy task pool, not on the stack"
)]
#[embassy_executor::task]
async fn tx_task(mut tx: UartTx<'static, Async>, receiver: MonitorReceiver) {
    loop {
        let packet = receiver.receive().await;
        let bytes = packet.as_bytes();
        let mut sent = 0usize;
        while sent < bytes.len() {
            match tx.write_async(&bytes[sent..]).await {
                Ok(0) => break,
                Ok(count) => sent += count,
                Err(error) => {
                    warn!("telemetry write failed: {:?}", defmt::Debug2Format(&error));
                    break;
                }
            }
        }
    }
}

/// Queue a downsampled grayscale preview. Never blocks the tracker.
#[cfg(not(feature = "preview-color"))]
#[allow(
    clippy::large_stack_frames,
    reason = "diagnostic packet construction runs on the 180 KiB main stack"
)]
pub fn send_image(sender: &MonitorSender, gray: &[u8; IMAGE_PIXELS], seq: u16) {
    let mut packet = ImagePacket {
        bytes: [0u8; IMAGE_PACKET_LEN],
    };
    write_header(&mut packet.bytes, TYPE_IMAGE, IMAGE_PAYLOAD_LEN as u16, seq);

    let payload = &mut packet.bytes[HEADER_LEN..HEADER_LEN + IMAGE_PAYLOAD_LEN];
    payload[0] = PREVIEW_W as u8;
    payload[1] = PREVIEW_H as u8;
    payload[2] = 0; // gray8
    payload[3] = 0;
    #[cfg(feature = "preview-hires")]
    payload[4..].copy_from_slice(gray);
    #[cfg(not(feature = "preview-hires"))]
    downsample(gray, &mut payload[4..]);

    write_crc(&mut packet.bytes, HEADER_LEN + IMAGE_PAYLOAD_LEN);
    let _ = sender.try_send(TelemetryPacket::Image(packet));
}

/// Queue a raw RGB565 preview as eight format-2 chunks. The tracker still
/// consumes `gray`; the PC reassembles the chunks.
#[cfg(feature = "preview-color")]
#[allow(
    clippy::large_stack_frames,
    reason = "diagnostic packet construction runs on the 180 KiB main stack"
)]
pub fn send_image_color(sender: &MonitorSender, rgb: &[u8; RGB565_FRAME_BYTES], seq: u16) {
    for chunk in 0..8usize {
        let mut packet = ImagePacket {
            bytes: [0u8; IMAGE_PACKET_LEN],
        };
        write_header(&mut packet.bytes, TYPE_IMAGE, IMAGE_PAYLOAD_LEN as u16, seq);

        let payload = &mut packet.bytes[HEADER_LEN..HEADER_LEN + IMAGE_PAYLOAD_LEN];
        payload[0] = PREVIEW_W as u8;
        payload[1] = PREVIEW_H as u8;
        payload[2] = PREVIEW_FORMAT;
        payload[3] = chunk as u8;
        let chunk_bytes = PREVIEW_BYTES / 4;
        let start = chunk * chunk_bytes;
        payload[4..].copy_from_slice(&rgb[start..start + chunk_bytes]);

        write_crc(&mut packet.bytes, HEADER_LEN + IMAGE_PAYLOAD_LEN);
        let _ = sender.try_send(TelemetryPacket::Image(packet));
    }
}

/// Queue the tracking metadata for one processed frame.
#[allow(
    clippy::large_stack_frames,
    reason = "diagnostic packet construction runs on the 180 KiB main stack"
)]
pub fn send_track(
    sender: &MonitorSender,
    tracker: &Tracker,
    state: TrackState,
    proc_us: u32,
    fps_x10: u16,
    seq: u16,
) {
    let idle = state == TrackState::Idle;
    let output = tracker.output();
    let rois = if idle {
        [None; ROI_MAX]
    } else {
        tracker.roi_rects()
    };
    let raw = if idle {
        None
    } else {
        tracker.last_match_pixel()
    };
    let x_px = if idle {
        -1
    } else {
        clamp_i32(round_i32(output.x_mm / PIXEL_TO_MM), -1, i16::MAX as i32) as i16
    };
    let y_px = if idle {
        -1
    } else {
        clamp_i32(round_i32(output.y_mm / PIXEL_TO_MM), -1, i16::MAX as i32) as i16
    };
    let (raw_x, raw_y) = raw
        .map(|(x, y)| {
            (
                clamp_i32(round_i32(x), -1, i16::MAX as i32) as i16,
                clamp_i32(round_i32(y), -1, i16::MAX as i32) as i16,
            )
        })
        .unwrap_or((-1, -1));

    let mut packet = TrackPacket {
        bytes: [0u8; TRACK_PACKET_LEN],
    };
    write_header(&mut packet.bytes, TYPE_TRACK, TRACK_PAYLOAD_LEN as u16, seq);
    let payload = &mut packet.bytes[HEADER_LEN..HEADER_LEN + TRACK_PAYLOAD_LEN];
    let mut offset = 0usize;
    put_u8(payload, &mut offset, state.code());
    put_u8(
        payload,
        &mut offset,
        if idle { 0 } else { tracker.target_id() },
    );
    put_u8(payload, &mut offset, u8::from(!idle && output.lost));
    put_u8(payload, &mut offset, rois.iter().flatten().count() as u8);
    put_i16(payload, &mut offset, x_px);
    put_i16(payload, &mut offset, y_px);
    put_f32(payload, &mut offset, if idle { 0.0 } else { output.x_mm });
    put_f32(payload, &mut offset, if idle { 0.0 } else { output.y_mm });
    put_f32(payload, &mut offset, if idle { 0.0 } else { output.pan });
    put_f32(payload, &mut offset, if idle { 0.0 } else { output.tilt });
    put_i16(payload, &mut offset, raw_x);
    put_i16(payload, &mut offset, raw_y);
    put_u32(payload, &mut offset, if idle { 0 } else { proc_us });
    put_u16(payload, &mut offset, if idle { 0 } else { fps_x10 });
    for roi in rois {
        match roi {
            Some(rect) => {
                put_i16(payload, &mut offset, rect.x as i16);
                put_i16(payload, &mut offset, rect.y as i16);
                put_i16(payload, &mut offset, rect.w as i16);
                put_i16(payload, &mut offset, rect.h as i16);
            }
            None => {
                put_i16(payload, &mut offset, -1);
                put_i16(payload, &mut offset, 0);
                put_i16(payload, &mut offset, 0);
                put_i16(payload, &mut offset, 0);
            }
        }
    }
    debug_assert_eq!(offset, TRACK_PAYLOAD_LEN);

    write_crc(&mut packet.bytes, HEADER_LEN + TRACK_PAYLOAD_LEN);
    let _ = sender.try_send(TelemetryPacket::Track(packet));
}

#[cfg(not(feature = "preview-hires"))]
fn downsample(gray: &[u8; IMAGE_PIXELS], out: &mut [u8]) {
    debug_assert!(out.len() >= PREVIEW_BYTES);
    for y in 0..PREVIEW_H {
        for x in 0..PREVIEW_W {
            let src = (y * 2) * IMAGE_WIDTH + x * 2;
            let sum = u16::from(gray[src])
                + u16::from(gray[src + 1])
                + u16::from(gray[src + IMAGE_WIDTH])
                + u16::from(gray[src + IMAGE_WIDTH + 1]);
            out[y * PREVIEW_W + x] = (sum / 4) as u8;
        }
    }
}

fn write_header(bytes: &mut [u8], kind: u8, payload_len: u16, seq: u16) {
    bytes[0] = MAGIC[0];
    bytes[1] = MAGIC[1];
    bytes[2] = VERSION;
    bytes[3] = kind;
    bytes[4..6].copy_from_slice(&payload_len.to_le_bytes());
    bytes[6..8].copy_from_slice(&seq.to_le_bytes());
}

fn write_crc(bytes: &mut [u8], payload_end: usize) {
    let crc = crc16(&bytes[2..payload_end]);
    bytes[payload_end..payload_end + CRC_LEN].copy_from_slice(&crc.to_le_bytes());
}

fn crc16(data: &[u8]) -> u16 {
    let mut crc = 0xFFFFu16;
    for &byte in data {
        crc ^= u16::from(byte) << 8;
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 {
                (crc << 1) ^ 0x1021
            } else {
                crc << 1
            };
        }
    }
    crc
}

fn put_u8(buf: &mut [u8], offset: &mut usize, value: u8) {
    buf[*offset] = value;
    *offset += 1;
}

fn put_u16(buf: &mut [u8], offset: &mut usize, value: u16) {
    buf[*offset..*offset + 2].copy_from_slice(&value.to_le_bytes());
    *offset += 2;
}

fn put_i16(buf: &mut [u8], offset: &mut usize, value: i16) {
    buf[*offset..*offset + 2].copy_from_slice(&value.to_le_bytes());
    *offset += 2;
}

fn put_u32(buf: &mut [u8], offset: &mut usize, value: u32) {
    buf[*offset..*offset + 4].copy_from_slice(&value.to_le_bytes());
    *offset += 4;
}

fn put_f32(buf: &mut [u8], offset: &mut usize, value: f32) {
    buf[*offset..*offset + 4].copy_from_slice(&value.to_le_bytes());
    *offset += 4;
}
