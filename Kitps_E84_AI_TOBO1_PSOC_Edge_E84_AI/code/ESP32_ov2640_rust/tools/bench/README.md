# C ↔ Rust tracker benchmark

The benchmark feeds **the same 90-frame sequence** to the C tracker and the Rust
tracker. Frames are written by the C harness to `/tmp/esp32_frames_weak.bin`
(and a random RGB565 frame to `/tmp/rgb565_rand.bin`); the Rust example reads
those files. Both implementations report the same checksum and final target
position, so the comparison is on identical inputs.

## C side

Set `C_SRC` to the original `code/ESP32_ov2640` directory:

```bash
C_SRC=../ESP32_ov2640
gcc -std=c11 -D_POSIX_C_SOURCE=200809L -O2 \
  -I"$C_SRC" -DEXP_TRACK_FULL_FRAME=0 -DTRACK_TIME_MS=bench_time_ms \
  tools/bench/c_tracker_bench.c \
  "$C_SRC/tracking/tracker.c" "$C_SRC/tracking/closed_loop.c" \
  "$C_SRC/tracking/relock.c" "$C_SRC/algorithm/track_algorithm.c" \
  "$C_SRC/algorithm/filter.c" "$C_SRC/algorithm/predict.c" \
  "$C_SRC/Vision/roi/roi_select.c" "$C_SRC/Vision/feature.c" \
  "$C_SRC/Vision/preprocess.c" -o /tmp/c_tracker_bench -lm
taskset -c 0 /tmp/c_tracker_bench
```

Use `-Os` instead of `-O2` to match the ESP-IDF release optimization level.

## Rust side

```bash
cargo run -p kipts-tracker-core --example host_bench \
  --target x86_64-unknown-linux-gnu -Zbuild-std= --release
```

Build with `CARGO_PROFILE_RELEASE_OPT_LEVEL=s` to match the firmware's
`opt-level = "s"` profile.

## Notes

- The C tracker copies the 19,200-byte frame into `tracker->frame_buf` on every
  `Tracker_Process`; the Rust tracker borrows the frame. The copy is included in
  the C timing.
- The final target position is `x=107.97`, `y=62.99` for both implementations.
- The benchmark is CPU-only and excludes camera I/O, UART, logging and FreeRTOS.
  It is not a substitute for on-target `$T` timing in the C firmware.
