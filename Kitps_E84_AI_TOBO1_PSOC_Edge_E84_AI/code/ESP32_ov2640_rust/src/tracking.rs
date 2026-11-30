//! Camera → grayscale → tracker → H7 result pipeline.
//!
//! One task owns the camera, the tracker state and the UART TX half. The camera
//! DMA runs continuously (as in the original esp32-camera firmware); complete
//! frames are assembled from stream chunks and only then sent to the tracker.
//! Commands are polled before every chunk, so a TRACK/RELEASE is handled within
//! a few milliseconds even while frames are streaming.

use defmt::{debug, error, info, warn};
use embassy_time::{Duration, Instant};
use esp_hal::Async;
use esp_hal::uart::UartTx;
use esp32s3_cam_async::{CameraCapture, CaptureEvent};
use kipts_tracker_core::protocol::{Command, CommandKind, TrackResult, angle_distance_to_pixel};
use kipts_tracker_core::tracker::{TrackState, Tracker};
#[cfg(feature = "roi-gray")]
use kipts_tracker_core::vision::{IMAGE_HEIGHT, IMAGE_WIDTH, ROI_MAX, Rect, rgb565_to_gray_rect};
use kipts_tracker_core::vision::{IMAGE_PIXELS, RGB565_FRAME_BYTES, rgb565_to_gray};

use crate::board::Role;
use crate::camera::{self, CameraParts, STREAM_SIZE};
#[cfg(feature = "telemetry")]
use crate::telemetry::{self, MonitorSender};
use crate::uart_link::CommandReceiver;

/// Periodic diagnostic interval (frames or wall time, whichever comes first).
const REPORT_FRAMES: u32 = 30;
const REPORT_INTERVAL: Duration = Duration::from_secs(2);
#[cfg(feature = "roi-gray")]
const ROI_GRAY_MARGIN: i32 = 16;

/// The AFIFO tail missing from a VSYNC-triggered frame.
const EOF_TAIL_BYTES: usize = 64;

/// Static buffers and board metadata owned by the tracking task.
pub struct TrackingResources {
    pub rgb: &'static mut [u8; RGB565_FRAME_BYTES],
    pub gray: &'static mut [u8; IMAGE_PIXELS],
    pub grad: &'static mut [u8; IMAGE_PIXELS],
    pub chunk: &'static mut [u8; STREAM_SIZE],
    pub role: Role,
    #[cfg(feature = "telemetry")]
    pub telemetry: Option<MonitorSender>,
}

/// Main camera/tracking task.
#[allow(clippy::large_stack_frames)]
#[embassy_executor::task]
pub async fn tracking_task(
    camera: Option<CameraParts>,
    mut uart_tx: UartTx<'static, Async>,
    commands: CommandReceiver,
    resources: TrackingResources,
) {
    #[cfg(feature = "telemetry")]
    let telemetry = resources.telemetry;
    let TrackingResources {
        rgb,
        gray,
        grad,
        chunk,
        role,
        ..
    } = resources;
    info!("tracking task start (board {})", role.name());

    let Some(mut capture) = start_camera(camera).await else {
        warn!("camera unavailable: tracking disabled; TRACK commands get a lost result");
        no_camera_loop(commands, uart_tx).await;
    };

    let mut tracker = Tracker::new(0);
    let mut last_state = tracker.state();
    let mut frame_pos = 0usize;
    let mut discard_until_eof = false;
    let mut short_frames = 0u32;
    let mut total_frames = 0u32;
    let mut window_frames = 0u32;
    let mut window_start = Instant::now();
    let mut proc_sum_us = 0u64;
    let mut proc_max_us = 0u64;
    #[cfg(feature = "telemetry")]
    let mut last_fps_x10 = 0u16;
    #[cfg(feature = "idle-preview")]
    let mut idle_preview_frame = 0u32;

    info!("tracking pipeline ready; waiting for H7 commands");

    loop {
        // Poll commands between DMA chunks, not just between frames.
        while let Ok(command) = commands.try_receive() {
            handle_command(&mut tracker, command);
        }

        let event = capture.next_chunk(&mut chunk[..]).await;

        match event.event {
            CaptureEvent::None => {}
            CaptureEvent::Timeout => warn!("camera DMA timeout; resyncing to next frame"),
            CaptureEvent::DmaError => warn!("camera DMA error; resyncing to next frame"),
        }

        if event.resyncing {
            discard_until_eof = true;
        }
        if discard_until_eof {
            if event.eof {
                discard_until_eof = false;
                frame_pos = 0;
            }
            continue;
        }
        if event.len == 0 {
            if event.eof {
                frame_pos = 0;
            }
            continue;
        }

        let remaining = RGB565_FRAME_BYTES.saturating_sub(frame_pos);
        let copy_len = event.len.min(remaining);
        rgb[frame_pos..frame_pos + copy_len].copy_from_slice(&chunk[..copy_len]);
        frame_pos += copy_len;

        if !event.eof {
            continue;
        }

        // A VSYNC EOF arrives EOF_TAIL_BYTES before the AFIFO tail. Accept the
        // frame when it is complete except for that known tail.
        if frame_pos + EOF_TAIL_BYTES >= RGB565_FRAME_BYTES {
            if frame_pos < RGB565_FRAME_BYTES {
                rgb[frame_pos..].fill(0);
            }
        } else {
            short_frames = short_frames.saturating_add(1);
            if short_frames <= 3 || short_frames.is_multiple_of(100) {
                warn!(
                    "short camera frame: {} / {} bytes (count {})",
                    frame_pos, RGB565_FRAME_BYTES, short_frames
                );
            }
            frame_pos = 0;
            continue;
        }
        frame_pos = 0;

        // While idle we still drain the camera so VSYNC alignment is preserved.
        // The optional idle-preview feature converts every fifth frame and sends
        // it with an IDLE status packet; tracking and H7 results stay untouched.
        if tracker.state() == TrackState::Idle {
            #[cfg(feature = "idle-preview")]
            {
                idle_preview_frame = idle_preview_frame.wrapping_add(1);
                if idle_preview_frame.is_multiple_of(telemetry::IMAGE_EVERY)
                    && let Some(sender) = telemetry.as_ref()
                {
                    send_idle_preview(sender, rgb, gray, &tracker, idle_preview_frame as u16);
                }
            }
            continue;
        }

        let process_start = Instant::now();
        #[cfg(feature = "roi-gray")]
        let mut bands = [Rect::new(0, 0, 0, 0); ROI_MAX];
        #[cfg(feature = "roi-gray")]
        let mut band_count = 0usize;
        #[cfg(feature = "roi-gray")]
        let mut full_gray = tracker.needs_full_gray();
        #[cfg(feature = "roi-gray")]
        if !full_gray {
            for rect in tracker.roi_rects().into_iter().flatten() {
                let band = Rect::new(
                    rect.x - ROI_GRAY_MARGIN,
                    rect.y - ROI_GRAY_MARGIN,
                    rect.w + 2 * ROI_GRAY_MARGIN,
                    rect.h + 2 * ROI_GRAY_MARGIN,
                );
                if rgb565_to_gray_rect(rgb, gray, band).is_err() {
                    full_gray = true;
                    band_count = 0;
                    break;
                }
                bands[band_count] = band;
                band_count += 1;
            }
            if band_count == 0 {
                full_gray = true;
            }
        }

        #[cfg(feature = "roi-gray")]
        let conversion: Result<(), kipts_tracker_core::vision::VisionError> = if full_gray {
            rgb565_to_gray(rgb, gray)
        } else {
            Ok(())
        };
        #[cfg(not(feature = "roi-gray"))]
        let conversion = rgb565_to_gray(rgb, gray);
        if let Err(error) = conversion {
            error!(
                "grayscale conversion failed: {:?}",
                defmt::Debug2Format(&error)
            );
            continue;
        }
        #[cfg(not(feature = "roi-gray"))]
        let brightness = mean_brightness(gray);
        #[cfg(feature = "roi-gray")]
        let brightness = if full_gray {
            mean_brightness(gray)
        } else {
            mean_brightness_bands(gray, &bands[..band_count])
        };

        let now_ms = process_start.as_millis() as u32;
        let state = match tracker.process(gray, grad, now_ms) {
            Ok(state) => state,
            Err(error) => {
                error!("tracker failed: {:?}", defmt::Debug2Format(&error));
                continue;
            }
        };
        let elapsed_us = process_start.elapsed().as_micros();
        proc_sum_us = proc_sum_us.saturating_add(elapsed_us);
        proc_max_us = proc_max_us.max(elapsed_us);

        #[cfg(feature = "telemetry")]
        if let Some(sender) = telemetry.as_ref() {
            // Queue the large preview first. If the one-slot queue was busy
            // with a previous track packet, sending track first would make
            // every image `try_send` fail and the PC stayed black.
            if total_frames.is_multiple_of(telemetry::IMAGE_EVERY) {
                #[cfg(feature = "preview-color")]
                telemetry::send_image_color(sender, rgb, total_frames as u16);
                #[cfg(not(feature = "preview-color"))]
                telemetry::send_image(sender, gray, total_frames as u16);
            }
            telemetry::send_track(
                sender,
                &tracker,
                state,
                elapsed_us.min(u64::from(u32::MAX)) as u32,
                last_fps_x10,
                total_frames as u16,
            );
        }

        if state != TrackState::Idle {
            let output = tracker.output();
            let result = TrackResult {
                target_id: tracker.target_id(),
                x_mm: output.x_mm as i32,
                y_mm: output.y_mm as i32,
                pan: output.pan as i32,
                tilt: output.tilt as i32,
                lost: output.lost,
            };
            send_result(&mut uart_tx, &result).await;
        }

        if state != last_state {
            info!(
                "track state {} -> {} (target {})",
                state_name(last_state),
                state_name(state),
                tracker.target_id()
            );
            last_state = state;
        }

        total_frames = total_frames.saturating_add(1);
        window_frames = window_frames.saturating_add(1);
        if window_frames >= REPORT_FRAMES || window_start.elapsed() >= REPORT_INTERVAL {
            let elapsed_ms = window_start.elapsed().as_millis().max(1);
            let fps_tenths = (window_frames as u64 * 10_000) / elapsed_ms;
            let avg_proc = proc_sum_us / u64::from(window_frames);
            let output = tracker.output();
            info!(
                "frames={} fps={}.{} mean={} state={} out=({},{}) pan={} tilt={} lost={} proc_avg={}us proc_max={}us",
                total_frames,
                fps_tenths / 10,
                fps_tenths % 10,
                brightness,
                state_name(state),
                output.x_mm as i32,
                output.y_mm as i32,
                output.pan as i32,
                output.tilt as i32,
                output.lost,
                avg_proc,
                proc_max_us
            );
            #[cfg(feature = "telemetry")]
            {
                last_fps_x10 = (fps_tenths.min(u64::from(u16::MAX))) as u16;
            }
            window_frames = 0;
            proc_sum_us = 0;
            proc_max_us = 0;
            window_start = Instant::now();
        }
    }
}

#[cfg(all(feature = "idle-preview", feature = "preview-color"))]
fn send_idle_preview(
    sender: &MonitorSender,
    rgb: &[u8; RGB565_FRAME_BYTES],
    _gray: &mut [u8; IMAGE_PIXELS],
    tracker: &Tracker,
    seq: u16,
) {
    telemetry::send_image_color(sender, rgb, seq);
    telemetry::send_track(sender, tracker, TrackState::Idle, 0, 0, seq);
}

#[cfg(all(feature = "idle-preview", not(feature = "preview-color")))]
fn send_idle_preview(
    sender: &MonitorSender,
    rgb: &[u8; RGB565_FRAME_BYTES],
    gray: &mut [u8; IMAGE_PIXELS],
    tracker: &Tracker,
    seq: u16,
) {
    if rgb565_to_gray(rgb, gray).is_ok() {
        telemetry::send_image(sender, gray, seq);
        telemetry::send_track(sender, tracker, TrackState::Idle, 0, 0, seq);
    }
}

#[allow(
    clippy::large_stack_frames,
    reason = "the async future is stored in the embassy task pool, not on the stack"
)]
async fn start_camera(camera: Option<CameraParts>) -> Option<CameraCapture<'static>> {
    let parts = camera?;
    match camera::init_sensor(parts).await {
        Ok(capture) => Some(capture),
        Err(error) => {
            error!("camera init failed: {:?}", error);
            None
        }
    }
}

fn handle_command(tracker: &mut Tracker, command: Command) {
    info!(
        "H7 cmd=0x{:02X} target={} p1={} p2={}",
        command.code, command.target_id, command.param1, command.param2
    );

    match command.kind() {
        CommandKind::Track | CommandKind::AssistPos => {
            let seed = angle_distance_to_pixel(command.param1, command.param2);
            let keep_model =
                tracker.target_id() == command.target_id && tracker.state() != TrackState::Idle;
            tracker.set_target_id(command.target_id);
            tracker.start_at(seed, keep_model);
            match seed {
                Some((x, y)) => info!(
                    "start target {} seed px=({}, {}) keep_model={}",
                    command.target_id, x, y, keep_model
                ),
                None => info!(
                    "start target {} full-frame scan keep_model={}",
                    command.target_id, keep_model
                ),
            }
        }
        CommandKind::Relock => {
            tracker.relock();
            info!("relock target {}", command.target_id);
        }
        CommandKind::Release => {
            tracker.stop();
            info!("release target {}", command.target_id);
        }
        CommandKind::UploadData => {
            debug!("H7 upload command ignored (external control disabled)");
        }
        CommandKind::Unknown(code) => {
            warn!("unknown H7 command 0x{:02X}", code);
        }
    }
}

async fn send_result(tx: &mut UartTx<'static, Async>, result: &TrackResult) {
    let mut frame = [0u8; 32];
    let length = match result.encode_into(&mut frame) {
        Ok(length) => length,
        Err(error) => {
            warn!("result encode failed: {:?}", defmt::Debug2Format(&error));
            return;
        }
    };

    let mut sent = 0;
    while sent < length {
        match tx.write_async(&frame[sent..length]).await {
            Ok(0) => {
                warn!("UART TX wrote 0 bytes; dropping result");
                return;
            }
            Ok(count) => sent += count,
            Err(error) => {
                warn!("UART TX failed: {:?}", defmt::Debug2Format(&error));
                return;
            }
        }
    }
}

fn mean_brightness(gray: &[u8]) -> u8 {
    let sum: u32 = gray[..IMAGE_PIXELS]
        .iter()
        .map(|&value| u32::from(value))
        .sum();
    (sum / IMAGE_PIXELS as u32) as u8
}

#[cfg(feature = "roi-gray")]
#[allow(
    clippy::manual_checked_ops,
    reason = "count is checked for zero immediately above the division"
)]
fn mean_brightness_bands(gray: &[u8], bands: &[Rect]) -> u8 {
    let mut sum = 0u64;
    let mut count = 0u64;
    for rect in bands {
        let x0 = rect.x.max(0).min(IMAGE_WIDTH as i32);
        let y0 = rect.y.max(0).min(IMAGE_HEIGHT as i32);
        let x1 = (rect.x + rect.w).max(0).min(IMAGE_WIDTH as i32);
        let y1 = (rect.y + rect.h).max(0).min(IMAGE_HEIGHT as i32);
        for y in y0..y1 {
            for x in x0..x1 {
                sum += u64::from(gray[y as usize * IMAGE_WIDTH + x as usize]);
                count += 1;
            }
        }
    }
    if count == 0 { 0 } else { (sum / count) as u8 }
}

fn state_name(state: TrackState) -> &'static str {
    match state {
        TrackState::Idle => "idle",
        TrackState::Tracking => "tracking",
        TrackState::Lost => "lost",
        TrackState::Relocking => "relocking",
    }
}

/// Fallback when the OV2640 cannot be initialised. UART commands still receive
/// a `lost` result so the H7 can release/retry instead of waiting for a timeout.
async fn no_camera_loop(commands: CommandReceiver, mut uart_tx: UartTx<'static, Async>) -> ! {
    loop {
        let command = commands.receive().await;
        info!(
            "no-camera command 0x{:02X} target {}",
            command.code, command.target_id
        );
        match command.kind() {
            CommandKind::Track | CommandKind::AssistPos => {
                let result = TrackResult {
                    target_id: command.target_id,
                    x_mm: 0,
                    y_mm: 0,
                    pan: 0,
                    tilt: 0,
                    lost: true,
                };
                send_result(&mut uart_tx, &result).await;
            }
            CommandKind::Release => debug!("release in no-camera mode"),
            CommandKind::Relock => warn!("relock ignored: no camera"),
            _ => {}
        }
    }
}
