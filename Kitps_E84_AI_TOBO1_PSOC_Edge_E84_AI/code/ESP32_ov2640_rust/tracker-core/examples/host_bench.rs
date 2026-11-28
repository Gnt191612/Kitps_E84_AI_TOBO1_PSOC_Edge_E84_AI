//! Host-side benchmark for the platform-independent tracker.
//!
//! The frame files are produced by `tools/bench/c_tracker_bench.c` so the C and
//! Rust implementations process exactly the same bytes. Run from the workspace
//! root (host target):
//!
//! ```sh
//! cargo run -p kipts-tracker-core --example host_bench \
//!   --target x86_64-unknown-linux-gnu -Zbuild-std= --release
//! ```

use std::hint::black_box;
use std::time::Instant;

use kipts_tracker_core::tracker::Tracker;
use kipts_tracker_core::vision::rgb565_to_gray;

const W: usize = 160;
const H: usize = 120;
const FRAMES: usize = 90;
const REPEATS: usize = 400;
const GRAY_REPEATS: usize = 20_000;
const FRAME_BYTES: usize = W * H;

fn main() {
    let tracker_path = std::env::args()
        .nth(1)
        .unwrap_or_else(|| "/tmp/esp32_frames_weak.bin".to_owned());
    let rgb_path = std::env::args()
        .nth(2)
        .unwrap_or_else(|| "/tmp/rgb565_rand.bin".to_owned());

    let data = std::fs::read(&tracker_path).expect("read tracker frames");
    assert_eq!(
        data.len(),
        FRAMES * FRAME_BYTES,
        "unexpected frame file size"
    );
    let mut checksum = 0u32;
    for &byte in &data {
        checksum = checksum.wrapping_mul(131).wrapping_add(u32::from(byte));
    }

    let grad = &mut vec![0u8; FRAME_BYTES];
    let mut tracker = Tracker::new(1);

    // Verify equivalence with the C benchmark on the same frames.
    tracker.start_at(Some((80, 60)), false);
    let mut lost = 0;
    let mut states = [0u32; 4];
    for i in 0..FRAMES {
        let now_ms = 1000 + 33 * (i as u32 + 1);
        let state = tracker
            .process(&data[i * FRAME_BYTES..(i + 1) * FRAME_BYTES], grad, now_ms)
            .unwrap();
        states[state.code() as usize] += 1;
        if tracker.output().lost {
            lost += 1;
        }
    }
    println!(
        "rust_diag states={}/{}/{}/{} lost={} x={:.2} y={:.2}",
        states[0],
        states[1],
        states[2],
        states[3],
        lost,
        tracker.output().x_mm / 1.875,
        tracker.output().y_mm / 1.875
    );

    // Warm-up.
    tracker.start_at(Some((80, 60)), false);
    for i in 0..FRAMES {
        let now_ms = 1000 + 33 * (i as u32 + 1);
        black_box(
            tracker
                .process(&data[i * FRAME_BYTES..(i + 1) * FRAME_BYTES], grad, now_ms)
                .unwrap(),
        );
    }

    let mut total = 0f64;
    let mut first = 0f64;
    let mut steady = 0f64;
    for _ in 0..REPEATS {
        tracker.start_at(Some((80, 60)), false);
        for i in 0..FRAMES {
            let now_ms = 1000 + 33 * (i as u32 + 1);
            let frame = &data[i * FRAME_BYTES..(i + 1) * FRAME_BYTES];
            let start = Instant::now();
            black_box(tracker.process(frame, grad, now_ms).unwrap());
            let elapsed = start.elapsed().as_secs_f64() * 1e6;
            total += elapsed;
            if i == 0 {
                first += elapsed;
            } else {
                steady += elapsed;
            }
        }
    }

    let calls = (REPEATS * FRAMES) as f64;
    let steady_calls = (REPEATS * (FRAMES - 1)) as f64;
    println!("rust_checksum={checksum} frames={FRAMES} repeats={REPEATS}");
    println!(
        "rust_tracker_total_avg_us={:.3} rust_tracker_first_us={:.3} rust_tracker_steady_avg_us={:.3}",
        total / calls,
        first / REPEATS as f64,
        steady / steady_calls
    );

    // Grayscale benchmark uses the same random RGB565 frame as the C harness.
    let rgb = std::fs::read(&rgb_path).expect("read RGB565 frame");
    assert_eq!(rgb.len(), FRAME_BYTES * 2);
    let mut gray = vec![0u8; FRAME_BYTES];
    for _ in 0..100 {
        rgb565_to_gray(&rgb, &mut gray).unwrap();
    }
    let start = Instant::now();
    for _ in 0..GRAY_REPEATS {
        rgb565_to_gray(black_box(&rgb), black_box(&mut gray)).unwrap();
    }
    let gray_us = start.elapsed().as_secs_f64() * 1e6 / GRAY_REPEATS as f64;
    println!(
        "rust_gray_us={gray_us:.3} checksum={}",
        u32::from(gray[0]) + u32::from(gray[FRAME_BYTES - 1])
    );
}
