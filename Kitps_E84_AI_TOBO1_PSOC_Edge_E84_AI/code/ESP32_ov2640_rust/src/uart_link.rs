//! UART1 link to the STM32H7: 115200 8N1, `AA 55 ... XOR` frames.
//!
//! Reception is one async task. Complete commands are copied into an
//! `embassy_sync` channel; the tracking task drains it before each camera
//! frame. This mirrors the original FreeRTOS UART task → main-loop hand-off,
//! but the queue has a compile-time capacity and no heap allocation.

use defmt::{debug, info, warn};
use embassy_sync::{
    blocking_mutex::raw::CriticalSectionRawMutex,
    channel::{Channel, Receiver, Sender},
};
use embassy_time::{Duration, Instant, Timer};
use esp_hal::Async;
use esp_hal::uart::{Config, Uart, UartRx, UartTx};
use kipts_tracker_core::protocol::{
    Command, FRAME_TYPE_BROWSER_COMMAND, FRAME_TYPE_UPLOAD, FrameParser,
};

/// Number of parsed commands buffered for the tracking task. The H7 sends at
/// most a few commands per target transition, so eight is ample; overflow is
/// counted and the newest command is dropped (matching the old queue policy).
pub const COMMAND_QUEUE_DEPTH: usize = 8;

pub type CommandChannel = Channel<CriticalSectionRawMutex, Command, COMMAND_QUEUE_DEPTH>;
pub type CommandSender = Sender<'static, CriticalSectionRawMutex, Command, COMMAND_QUEUE_DEPTH>;
pub type CommandReceiver = Receiver<'static, CriticalSectionRawMutex, Command, COMMAND_QUEUE_DEPTH>;

/// Owned UART halves passed to the two tasks.
pub struct UartParts {
    pub rx: UartRx<'static, Async>,
    pub tx: UartTx<'static, Async>,
}

/// Configure UART1 at 115200 8N1 and switch both halves to async mode.
pub fn init(
    uart: esp_hal::peripherals::UART1<'static>,
    tx: esp_hal::peripherals::GPIO1<'static>,
    rx: esp_hal::peripherals::GPIO2<'static>,
) -> Result<UartParts, esp_hal::uart::ConfigError> {
    let uart = Uart::new(uart, Config::default().with_baudrate(115_200))?
        .with_tx(tx)
        .with_rx(rx)
        .into_async();
    let (rx, tx) = uart.split();
    Ok(UartParts { rx, tx })
}

/// Async UART receive/parser task.
#[allow(
    clippy::large_stack_frames,
    reason = "the async future is stored in the embassy task pool, not on the stack"
)]
#[embassy_executor::task]
pub async fn rx_task(mut rx: UartRx<'static, Async>, commands: CommandSender) {
    let mut parser = FrameParser::new();
    let mut buffer = [0u8; 64];
    let mut uploads = 0u32;
    let mut drops = 0u32;
    let mut last_report = Instant::now();

    info!("H7 UART1 up: 115200 8N1, TX=GPIO1 RX=GPIO2");

    loop {
        match rx.read_async(&mut buffer).await {
            Ok(0) => {}
            Ok(count) => {
                for &byte in &buffer[..count] {
                    let Some(frame) = parser.feed(byte) else {
                        continue;
                    };

                    if frame.kind() == FRAME_TYPE_UPLOAD {
                        uploads = uploads.saturating_add(1);
                        debug!(
                            "H7 upload frame, {} bytes (external control disabled)",
                            frame.payload_len()
                        );
                        continue;
                    }
                    if frame.kind() == FRAME_TYPE_BROWSER_COMMAND {
                        debug!("browser relay frame ignored (external control disabled)");
                        continue;
                    }

                    match Command::parse(&frame) {
                        Ok(command) => {
                            if commands.try_send(command).is_err() {
                                drops = drops.saturating_add(1);
                                if drops % 10 == 1 {
                                    warn!("H7 command queue full; dropped {} command(s)", drops);
                                }
                            }
                        }
                        Err(error) => {
                            warn!(
                                "bad H7 frame type={} len={}: {:?}",
                                frame.kind(),
                                frame.payload_len(),
                                defmt::Debug2Format(&error)
                            );
                        }
                    }
                }
            }
            Err(error) => {
                warn!("UART1 RX error: {:?}", defmt::Debug2Format(&error));
                parser.reset_rx();
                Timer::after(Duration::from_millis(10)).await;
            }
        }

        if last_report.elapsed() >= Duration::from_secs(5) {
            let stats = parser.stats();
            info!(
                "H7 link: frames={} xor_err={} bad_len={} uploads={} drops={}",
                stats.frames, stats.xor_errors, stats.bad_len, uploads, drops
            );
            last_report = Instant::now();
        }
    }
}
