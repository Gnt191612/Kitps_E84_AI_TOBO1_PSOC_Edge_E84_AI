//! Hardware bring-up helper: inject a TRACK command without an H7.
//!
//! Enabled with `cargo build --release --features self-test`. The command goes
//! through the same `embassy_sync` channel as a real UART command, so the
//! tracking task, camera pipeline, PID and result encoder all run unchanged.
//! Results are still written to GPIO1 (the H7 TX pin); RTT shows the periodic
//! diagnostics from the tracking task.

use defmt::info;
use embassy_time::{Duration, Timer};
use kipts_tracker_core::protocol::{Command, cmd};

use crate::uart_link::CommandSender;

#[embassy_executor::task]
pub async fn task(sender: CommandSender) {
    Timer::after(Duration::from_secs(3)).await;
    let command = Command {
        code: cmd::TRACK,
        target_id: 1,
        // 0° relative angle and 200 cm distance => seed at frame centre.
        param1: 0,
        param2: 200,
    };
    sender.send(command).await;
    info!("self-test: injected TRACK target 1 at frame centre");
}
