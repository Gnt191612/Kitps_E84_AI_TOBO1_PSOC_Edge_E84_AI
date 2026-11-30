# ESP32-S3 Tracking / Image-Pipeline Optimization Plan

Status: **RFC / design only — no optimization code in this PR.**

This document records the current baseline, the literature-backed options for
each part of the pipeline, a phased implementation route, and the decisions
that need to be made before implementation starts. The implementation PR will
follow only after the choices in [Open questions](#7-open-questions) are
answered.

## 1. Goals and constraints

Goals:

- Keep the H7 UART1 protocol and production `no_std` build unchanged.
- Reduce per-frame processing time and/or allow a larger preview or more ROIs.
- Improve robustness on low-texture / low-light / auto-exposure scenes without
  making the tracker dependent on a PC.
- Keep the PC monitor usable as the A/B measurement tool.

Hard constraints:

- ESP32-S3, 240 MHz, 512 KiB internal SRAM, 8 MiB PSRAM on the N16R8 board.
- No heap in the tracking path; bounded static buffers only.
- 160×120 RGB565 camera input, 25 fps camera clock.
- The H7 protocol (`AA 55 ...`) and the existing telemetry protocol must remain
  compatible.

Useful hardware facts:

- The LX7 core has 128-bit SIMD/vector instructions and a single-precision FPU
  ([ESP32-S3 datasheet](https://www.espressif.com/sites/default/files/documentation/esp32-s3_datasheet_en.pdf)).
- The Rust toolchain does not expose those vector instructions as stable
  intrinsics, so using them means `esp-dsp`, C, or hand-written assembly.

## 2. Current baseline

The Rust tracker is a three-ROI template matcher:

- RGB565 → gray8 for the full 160×120 frame (19,200 pixels).
- Three 16×16 high-gradient templates selected by a 3×2 grid.
- Every tracking frame: each template is searched in a ±8 px window, step 1
  (`17×17 = 289` candidates per ROI, up to 867 candidates and ~222k byte
  comparisons worst case).
- SAD has a row-level early exit. Large re-acquire radii use a step-2 coarse
  pass followed by ±1 refinement.
- Median displacement rejects outliers; the template is slowly updated with
  `(3T + new) / 4`.
- A 5-sample mean filter and a 4×4 constant-velocity Kalman filter feed the PID.
- Full-frame Sobel is computed only when a model is built, not every frame.

Live measurement from the current firmware:

```text
LOST/re-acquire path: proc_us ≈ 6.56 ms
camera/tracker cadence: 25 fps (40 ms budget)
```

This means the current firmware is not CPU-saturated at 160×120. The purpose
of optimization is to create headroom for:

- 320×240 or higher preview resolution;
- more ROIs / a larger search window;
- higher tracking rate while keeping the H7 result rate;
- better robustness (ZNCC/Census/BPC) without dropping frames.

Relevant code:

- [`vision.rs`](../tracker-core/src/vision.rs): grayscale, Sobel, ROI
  selection, SAD search.
- [`tracker.rs`](../tracker-core/src/tracker.rs): model build, match, median
  outlier rejection, template update.
- [`filter.rs`](../tracker-core/src/filter.rs): mean filter, Kalman, PID
  consumers.

## 3. Literature summary

| Work | Main idea | Reported result | Fit for this project |
|---|---|---|---|
| [MOSSE, CVPR 2010](https://doi.org/10.1109/CVPR.2010.5539960) | Adaptive correlation filter, single-frame initialisation | 669 fps | High speed, but needs FFT/complex buffers; not a drop-in SAD replacement |
| [KCF, TPAMI 2014](https://doi.org/10.1109/TPAMI.2014.2345390) | Circulant matrices + FFT, multi-channel DCF | Hundreds of fps | Good accuracy; FFT and memory cost are significant on MCU |
| [DCF for resource-constrained IoT, Sensors 2025](https://doi.org/10.3390/s25165025) | Adaptive mapped features + sparse scale intervals | 41.3 fps on a cheap CPU | Closest DCF work for constrained devices, but still heavier than three-ROI SAD |
| [Bounded Partial Correlation, 2003/2005](https://doi.org/10.1007/s00138-002-0070-5) | Abort ZNCC when partial correlation cannot beat the current best | Exact, no accuracy loss | Best fit for safe early termination in template matching |
| [Adaptive skipping, ICPR 2004](https://doi.org/10.1109/ICPR.2004.1334614) | Skip neighbouring windows using sub-template distance bounds | 5× faster than SSDA, same accuracy | Directly applicable to the three-ROI search |
| [Fast NCC, SPIE 2001](https://doi.org/10.1117/12.421129) | Represent the template as rectangular basis functions | Can outperform FFT-based NCC | Good if SAD is upgraded to ZNCC |
| [MiniTracker, 2018](https://doi.org/10.1109/ICDSP.2018.8631813) | 8-bit quantised Siamese CNN + FPGA | 1.939 MB model, 18.6 fps, 1.284 W on ZedBoard | Model is far larger than 512 KiB SRAM; no NPU on ESP32-S3 |
| [LightTrack, CVPR 2021](https://doi.org/10.1109/CVPR46437.2021.01493) | NAS-designed lightweight tracker | 12× faster than Ocean on Snapdragon 845 GPU | Mobile-GPU target; not an MCU solution |
| [Embedded Kalman, Sensors 2017](https://doi.org/10.3390/s17122810) | MCU-oriented Kalman implementation methodology | 1.18 ms, 3.8% CPU at 32 MHz STM32L053 | Confirms Kalman itself is cheap; not the first bottleneck |
| [ML for MCU-class hardware, 2022](https://doi.org/10.1109/JSEN.2022.3210773) | Hardware-aware model development workflow | Survey | Supports a handcrafted-first approach on this class of MCU |
| [EMO: edge tracking measurement study, 2023](https://arxiv.org/abs/2309.02666) | Window-based / similarity-reuse optimisations for edge devices | Shows random frame drops under compute pressure | Motivates predictable, bounded per-frame work rather than best-effort deep inference |

Conclusion from the literature:

1. For this MCU and this 160×120 sensor, **template matching with safe early
   termination** is a better first step than KCF/MOSSE or a CNN.
2. The largest gains are in **search-space reduction** and **avoiding full-frame
   grayscale work**, not in the Kalman/PID filters.
3. Correlation filters and lightweight deep trackers should stay in P2 unless
   SAD/ZNCC accuracy is insufficient.

## 4. Candidate design per pipeline part

### 4.1 Core matcher

| Option | Description | Pros | Cons |
|---|---|---|---|
| A. SAD + prediction | Keep current SAD, add predicted centre and adaptive radius | Smallest change, deterministic, no FFT | Sensitive to illumination/exposure |
| B. ZNCC + BPC | Mean/variance-normalised matching; bounded partial correlation early exit | Illumination robust; exact early exit | 2–3× more arithmetic per pixel; more state |
| C. MOSSE/KCF/DCF | Correlation filter on a small ROI | Strong appearance model; high fps on PC | FFT buffers, complex arithmetic, tuning; more RAM |
| D. CNN tracker | MiniTracker/LightTrack-style | Best accuracy on difficult data | 1.9 MB+ model, no NPU, not real-time |

Recommendation: **A for P0, B for P1 if lighting is a problem, C only as a
spike, D not now.**

### 4.2 Search strategy

Current: full ±8 square, step 1, around the previous ROI; step 2 only for
large re-acquire radii.

Options:

1. **Predicted centre + adaptive radius**: use the Kalman prediction (or
   previous velocity) as the search centre; radius 4 when confident, expand to
   8/16 on failure.
2. **Coarse-to-fine**: step 2 over ±8, then ±1 around the best candidate.
3. **BPC / adaptive skipping**: safe lower-bound pruning across candidates.
4. **Keep exhaustive**: simplest, but 867 candidates worst case.

Recommendation: combine 1 + 2 first, then add 3 only if the measured gain is
still needed. 1 and 2 change only search order/window; they do not change the
matching metric.

### 4.3 Grayscale / image source

Current: full-frame RGB565 → gray8 every frame.

Options:

1. **ROI-only grayscale**: convert only the three search bands plus the
   template-update patches (~3k pixels versus 19.2k). Requires refactoring the
   `gray` buffer ownership.
2. **YUV422 camera path**: OV2640 outputs YUV422; use the Y plane directly for
   tracking. Removes RGB565→gray work, but changes the camera format and the PC
   color path.
3. **Keep full-frame**: simplest and already working.

Separate correctness finding: the colour preview only looks natural when the
PC decodes RGB565 as **big-endian**, while `rgb565_to_gray` currently uses
`from_le_bytes` (the C implementation does the same). This swaps the R/B
weights. It is not a speed issue, but it can affect low-light/low-texture
matching. Fixing it needs an A/B run and updated host tests.

Recommendation: P0 keep full-frame; P1 ROI-only; evaluate YUV422 only if the
camera/preview work is acceptable. Fix/ablate the byte order before judging
real-scene accuracy.

### 4.4 Image filters

Current: no per-frame denoise; full-frame Sobel only at model build.

Options:

- No extra filter (recommended baseline).
- 3×3 separable Gaussian/box on each ROI only.
- 3×3 median on each ROI only.
- Bilateral / non-local means: too expensive for this MCU.
- Temporal IIR on match score/position instead of image convolution.

Recommendation: **do not add full-frame Gaussian/median/bilateral filters.**
If noise becomes the limiting factor, test a 3×3 separable filter on ROI
patches only, and compare against a temporal score filter. Keep Sobel at model
build.

### 4.5 Output filters

- Kalman: current 4×4 f32. The FPU makes this cheap; exploit the sparse F/H
  structure if code size matters. Fixed-point is not a first-order win.
- Alpha-beta: a cheaper constant-velocity alternative, but needs re-tuning of
  the PID/result response.
- Mean filter: use a running sum instead of summing five samples each update.
- Template update: gate to every 2–3 frames or high-confidence matches to
  reduce drift and a small amount of work.
- PID: keep the existing structure; verify anti-windup and derivative filtering
  before changing it.

Recommendation: keep Kalman for P0, add mean-filter running sum and template
update gating. Consider alpha-beta only if profiling shows the filter matters
(it probably will not).

### 4.6 SIMD / esp-dsp

The ESP32-S3 has 128-bit vector operations, but the Rust compiler will not
automatically use them for these loops.

Options:

1. Pure Rust scalar optimisations (slice-based SAD, fewer bounds checks,
   running sums) — low risk.
2. `esp-dsp` / C / assembly kernels for SAD, dot products, FFT — high effort,
   needs a build-system bridge.
3. PPA/assembly for a 16-byte SAD kernel — highest effort, highest upside.

Recommendation: P0 pure Rust; P1 measure whether SIMD is worth a C/asm kernel.
Do not start with SIMD before the search space is reduced.

## 5. Phased implementation route

### P0 — low-risk, feature-gated

Scope:

- On-target stage timing (gray / SAD / model / filters) behind RTT or a
  diagnostic counter.
- Predicted search centre + adaptive radius.
- Coarse-to-fine search at normal radius.
- `best == 0` perfect-match exit and slice-based SAD cleanup.
- Template-update gating.
- MeanFilter running sum.

Expected:

- 30–50% lower p95 `proc_us` on tracking frames.
- No increase in LOST rate; centre error within +0.5 px on the recorded
  sequences.
- No H7 protocol change.

### P1 — pipeline and robustness

- ROI-only grayscale (or YUV422 if selected).
- Byte-order A/B and test updates.
- ZNCC + BPC or Census/LBP if illumination is a demonstrated problem.
- SIMD/esp-dsp spike only if P0 is insufficient.
- Integral image for ROI scoring only if model-build time matters.

### P2 — algorithm family

- MOSSE/KCF/DCF spike on a 64×64 ROI using `esp-dsp` FFT.
- Deep models: not planned on ESP32-S3; keep detection on the H7/PSE84 NPU.

## 6. Validation plan

Record three short sequences with the PC monitor:

1. static textured target;
2. fast lateral motion;
3. low-light / low-texture / auto-exposure transition.

Metrics:

- p50/p95 `proc_us` and tracking FPS.
- LOST rate and re-acquire time.
- Centre error versus the host reference / manually labelled points.
- Peak RAM and flash size.
- Telemetry CRC/drop rate (must not regress).

Every P0 change must be behind a Cargo feature or a compile-time constant so
the old and new paths can be flashed and A/B compared on the same board.

## 7. Open questions

Implementation does not start until these are answered:

1. **Matcher**: SAD + prediction (recommended), ZNCC + BPC, or a MOSSE/KCF
   spike?
2. **Search**: predicted centre + adaptive radius + coarse-to-fine
   (recommended), keep exhaustive ±8, or add BPC/adaptive skipping?
3. **Grayscale source**: keep full-frame (P0), ROI-only (P1), or switch the
   camera to YUV422?
4. **Byte order**: fix `rgb565_to_gray` to big-endian and accept C/Rust
   divergence, or keep C-compatible little-endian and document it?
5. **Image filtering**: none/ROI-only (recommended), 3×3 separable, median, or
   temporal IIR?
6. **Output filters**: keep 4×4 Kalman, switch to alpha-beta, or add
   fixed-point? Which of mean running-sum / template-update gating should be
   included?
7. **Hardware acceleration**: pure Rust first (recommended), or invest in
   `esp-dsp`/C/assembly SIMD kernels in P1?
8. **Acceptance target**: lower latency at 160×120/25 fps, 40 fps at 160×120,
   or 320×240 at ~10 fps?

## 8. Non-goals and risks

- Do not change the H7 UART1 wire protocol or production defaults.
- Do not make PSRAM or a PC connection required for tracking.
- Do not replace the handcrafted tracker with a CNN on this MCU.
- The biggest risk is optimising the wrong stage; measure before and after
  each change.
- The second risk is accuracy regression hidden by a faster frame rate; every
  P0/P1 change needs the recorded-sequence comparison.

## 9. Confirmed decisions (2026-11-30)

The following choices were confirmed before implementation:

| Part | Decision |
|---|---|
| Matcher | SAD + prediction/search optimisation (keep SAD) |
| P0 search | Predicted centre + adaptive radius + coarse-to-fine |
| Grayscale | P0 full-frame; P1 ROI-only |
| Byte order | Fix to big-endian and A/B |
| Output filters | Kalman + mean running-sum + template-update gating |
| Image filters | None; prioritise ROI-only grayscale in P1 |
| SIMD | P0 pure Rust; re-evaluate `esp-dsp`/C/asm in P1 |
| Acceptance | Lower p95 latency at 160×120 |

P0 implementation: <https://github.com/fulatin/Kitps_E84_AI_TOBO1_PSOC_Edge_E84_AI/pull/2>

On-target synthetic-texture A/B (RTT, 10 s, same camera and 25 fps):

| Firmware | State | Frames | FPS | `proc_avg` | `proc_max` |
|---|---|---:|---:|---:|---:|
| Baseline `a7fed40` | TRACKING | 31 | 22.9 | 6664 µs | 8173 µs |
| P0 | TRACKING | 31 | 24.4 | 4749 µs | 5164 µs |

This is a search/early-exit microbenchmark, not a real-scene accuracy result.
Both firmwares still lose a low-texture real scene, and the sensor colour-bar
test pattern did not take effect in this setup.

A second A/B on a real textured scene (8 s, both firmwares TRACKING) showed:

| Firmware | Frames | Track packets | p50 | p95 | CRC |
|---|---:|---:|---:|---:|---:|
| Baseline `a7fed40` | 67 | 202 | 4674 µs | 4742 µs | 0 |
| P0 | 67 | 203 | 4737 µs | 4742 µs | 0 |

Real-scene p95 is unchanged. The synthetic gain comes mainly from the
`best == 0` early exit; real frames are dominated by the 19,200-pixel
grayscale conversion. **P1 ROI-only grayscale is required** for a real p95
win, rather than further shrinking the SAD window.

### P1 result

P1 implementation: <https://github.com/fulatin/Kitps_E84_AI_TOBO1_PSOC_Edge_E84_AI/pull/3>

Same real textured scene, 8 s, both runs TRACKING with 202 track packets and
CRC 0:

| Firmware | Grayscale | p50 | p95 |
|---|---|---:|---:|
| P0 full frame | full | 4674 µs | 4742 µs |
| P1 `roi-gray` | 3 × 48×48 bands | **2369 µs** | **2512 µs** |

P1 meets the real-scene target: p50 **-49%**, p95 **-47%**. The full-frame
fallback remains for model build, Lost/Relocking and pending re-acquire, so
the worst case is the P0 cost rather than a correctness failure.

30-minute P1 soak on a synthetic high-contrast target: 15,007 colour frames,
45,026 track packets, all TRACKING, 0 LOST, 0 CRC/bad, proc p50/p95/max
2869/2874/2874 µs. This validates stability and the sparse path; it is not a
real-scene accuracy result.

## References

- Bolme et al., *Visual Object Tracking using Adaptive Correlation Filters*,
  CVPR 2010. <https://doi.org/10.1109/CVPR.2010.5539960>
- Henriques et al., *High-Speed Tracking with Kernelized Correlation Filters*,
  TPAMI 2014. <https://doi.org/10.1109/TPAMI.2014.2345390>
- *Adaptive Feature- and Scale-Based Object Tracking with Correlation Filters
  for Resource-Constrained End Devices in the IoT*, Sensors 2025.
  <https://doi.org/10.3390/s25165025>
- Di Stefano et al., *ZNCC-based template matching using bounded partial
  correlation*, Pattern Recognition Letters 2005.
  <https://doi.org/10.1016/j.patrec.2005.03.022>
- *A fast template matching algorithm with adaptive skipping using
  inner-subtemplates' distances*, ICPR 2004.
  <https://doi.org/10.1109/ICPR.2004.1334614>
- Briechle & Hanebeck, *Template matching using fast normalized cross
  correlation*, SPIE 2001. <https://doi.org/10.1117/12.421129>
- Zhang et al., *MiniTracker: A Lightweight CNN-based System for Visual Object
  Tracking on Embedded Device*, DSP 2018.
  <https://doi.org/10.1109/ICDSP.2018.8631813>
- Yan et al., *LightTrack: Finding Lightweight Neural Networks for Object
  Tracking via One-Shot Architecture Search*, CVPR 2021.
  <https://doi.org/10.1109/CVPR46437.2021.01493>
- *A Study about Kalman Filters Applied to Embedded Sensors*, Sensors 2017.
  <https://doi.org/10.3390/s17122810>
- *Machine Learning for Microcontroller-Class Hardware: A Review*, IEEE Sensors
  Journal 2022. <https://doi.org/10.1109/JSEN.2022.3210773>
- *Fast and Resource-Efficient Object Tracking on Edge Devices: A Measurement
  Study*, arXiv 2023. <https://arxiv.org/abs/2309.02666>
