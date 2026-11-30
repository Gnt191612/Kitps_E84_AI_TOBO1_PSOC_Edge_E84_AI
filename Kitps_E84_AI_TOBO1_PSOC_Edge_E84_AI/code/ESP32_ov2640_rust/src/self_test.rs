//! Hardware bring-up helper: inject a TRACK command without an H7.
//!
//! Enabled with `self-test` (colour bar + injected TRACK) or `preview-track`
//! (real camera + injected TRACK). The command goes through the same
//! `embassy_sync` channel as a real UART command, so the tracking task, camera
//! pipeline, PID and result encoder all run unchanged. Results are still
//! written to GPIO1 (the H7 TX pin); RTT shows the periodic diagnostics.

use defmt::info;
use embassy_time::{Duration, Timer};
use kipts_tracker_core::protocol::{Command, cmd};

use crate::uart_link::CommandSender;

#[embassy_executor::task]
pub async fn task(sender: CommandSender) {
    Timer::after(Duration::from_secs(3)).await;
    // `self-test` uses the known colour-bar target at frame centre.
    // `preview-track` has no known target, so use distance 0 to request a
    // full-frame ROI scan; the tracker picks the strongest texture it finds.
    #[cfg(feature = "preview-track")]
    let (param1, param2) = (0, 0);
    #[cfg(not(feature = "preview-track"))]
    let (param1, param2) = (0, 200);
    let command = Command {
        code: cmd::TRACK,
        target_id: 1,
        param1,
        param2,
    };
    sender.send(command).await;
    info!("preview: injected TRACK target 1 at frame centre");
}
