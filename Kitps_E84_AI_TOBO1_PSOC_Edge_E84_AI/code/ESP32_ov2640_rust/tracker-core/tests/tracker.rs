//! Host-side behavioural tests for the tracker.
//!
//! These mirror `code/tests/test_esp32_tracker.c` from the original project:
//! synthetic 160×120 grayscale frames with a textured moving target, a weak
//! wall-like background and a strong shelf-like background. The same tracker
//! code that runs on the ESP32 is compiled here as a normal host library.

use kipts_tracker_core::tracker::{TrackState, Tracker};
use kipts_tracker_core::vision::{IMAGE_HEIGHT, IMAGE_PIXELS, IMAGE_WIDTH, PIXEL_TO_MM};

const W: usize = IMAGE_WIDTH;
const H: usize = IMAGE_HEIGHT;

struct Rng(u32);

impl Rng {
    fn new(seed: u32) -> Self {
        Self(seed)
    }

    fn next_u32(&mut self) -> u32 {
        self.0 = self.0.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        self.0
    }

    fn next_u8(&mut self) -> u8 {
        (self.next_u32() >> 24) as u8
    }

    fn range(&mut self, low: i32, high: i32) -> i32 {
        low + (self.next_u32() % (high - low + 1) as u32) as i32
    }
}

fn clamp8(value: i32) -> u8 {
    value.clamp(0, 255) as u8
}

fn make_background(strong: bool) -> Vec<u8> {
    let mut background = vec![0u8; W * H];
    for y in 0..H {
        for x in 0..W {
            let value = if strong {
                // 8×8 random blocks: shelves, wallpaper, door frames.
                let mut rng = Rng::new(((x / 8) * 131 + (y / 8) * 977 + 7) as u32);
                rng.range(60, 200)
            } else {
                // Smooth wall with mild sensor noise.
                let mut rng = Rng::new((x * 7919 + y * 104729) as u32);
                let smooth = 110.0 + 20.0 * (x as f32 / 9.0).sin() + 15.0 * (y as f32 / 7.0).cos();
                smooth as i32 + rng.range(-4, 4)
            };
            background[y * W + x] = clamp8(value);
        }
    }
    background
}

fn make_target_texture() -> Vec<u8> {
    let mut rng = Rng::new(12345);
    let mut texture = vec![0u8; 120 * 120];
    for by in 0..20 {
        for bx in 0..20 {
            let value = rng.next_u8();
            for y in 0..6 {
                for x in 0..6 {
                    texture[(by * 6 + y) * 120 + bx * 6 + x] = value;
                }
            }
        }
    }
    texture
}

struct Scene {
    background: Vec<u8>,
    texture: Vec<u8>,
    frame: Vec<u8>,
    gray: Vec<u8>,
    grad: Vec<u8>,
    sim_ms: u32,
}

impl Scene {
    fn new(strong_background: bool) -> Self {
        Self {
            background: make_background(strong_background),
            texture: make_target_texture(),
            frame: vec![0u8; IMAGE_PIXELS],
            gray: vec![0u8; IMAGE_PIXELS],
            grad: vec![0u8; IMAGE_PIXELS],
            sim_ms: 1000,
        }
    }

    fn render(&mut self, cx: f32, cy: f32, target_w: i32, target_h: i32, visible: bool, seed: u32) {
        self.sim_ms = self.sim_ms.wrapping_add(33);
        self.frame.copy_from_slice(&self.background);

        if visible {
            let x0 = cx as i32 - target_w / 2;
            let y0 = cy as i32 - target_h / 2;
            for y in 0..target_h {
                for x in 0..target_w {
                    let px = x0 + x;
                    let py = y0 + y;
                    if px < 0 || py < 0 || px >= W as i32 || py >= H as i32 {
                        continue;
                    }
                    let tx = (x as usize) % 120;
                    let ty = (y as usize) % 120;
                    self.frame[py as usize * W + px as usize] = self.texture[ty * 120 + tx];
                }
            }
        }

        let mut rng = Rng::new(seed);
        for pixel in &mut self.frame {
            *pixel = clamp8(i32::from(*pixel) + rng.range(-3, 3));
        }
        self.gray.copy_from_slice(&self.frame);
    }
}

fn tracked_px(tracker: &Tracker) -> (f32, f32) {
    let output = tracker.output();
    (output.x_mm / PIXEL_TO_MM, output.y_mm / PIXEL_TO_MM)
}

fn run_motion(strong_background: bool, target_w: i32, target_h: i32) -> (f32, f32, usize) {
    let mut scene = Scene::new(strong_background);
    let mut tracker = Tracker::new(1);
    let mut cx = 80.0f32;
    let mut cy = 60.0f32;
    tracker.start_at(Some((cx as i32, cy as i32)), false);

    let mut max_error = 0.0f32;
    let mut max_match_error = 0.0f32;
    let mut lost_frames = 0usize;

    for frame in 0..90 {
        let velocity_x = if frame < 30 {
            1.5
        } else if frame < 60 {
            -1.5
        } else {
            1.0
        };
        cx += velocity_x;
        cy += if frame % 20 < 10 { 0.3 } else { -0.3 };

        scene.render(cx, cy, target_w, target_h, true, frame as u32);
        let state = tracker
            .process(&scene.gray, &mut scene.grad, scene.sim_ms)
            .expect("valid frame buffers");
        if state != TrackState::Tracking || tracker.output().lost {
            lost_frames += 1;
            continue;
        }
        if frame >= 3 {
            let (px, py) = tracked_px(&tracker);
            let error = ((px - cx).powi(2) + (py - cy).powi(2)).sqrt();
            max_error = max_error.max(error);
            if let Some((mx, my)) = tracker.last_match_pixel() {
                let match_error = ((mx - cx).powi(2) + (my - cy).powi(2)).sqrt();
                max_match_error = max_match_error.max(match_error);
            }
        }
    }

    (max_error, max_match_error, lost_frames)
}

#[test]
fn tracks_weak_background_target() {
    let (error, match_error, lost) = run_motion(false, 36, 80);
    println!("weak background: match {match_error:.2}px, filtered {error:.2}px, lost {lost}");
    assert!(
        match_error <= 3.5,
        "template match error {match_error:.2}px"
    );
    assert!(error <= 4.0, "filtered tracking error {error:.2}px");
    assert_eq!(lost, 0, "target must not be marked lost while visible");
}

#[test]
fn tracks_strong_background_target() {
    let (error, match_error, lost) = run_motion(true, 36, 80);
    println!("strong background: match {match_error:.2}px, filtered {error:.2}px, lost {lost}");
    assert!(
        match_error <= 3.5,
        "template match error {match_error:.2}px"
    );
    assert!(error <= 4.0, "filtered tracking error {error:.2}px");
    assert_eq!(lost, 0, "target must not be marked lost while visible");
}

#[test]
fn tracks_small_distant_target() {
    let (error, match_error, lost) = run_motion(false, 20, 44);
    println!("small target: match {match_error:.2}px, filtered {error:.2}px, lost {lost}");
    assert!(
        match_error <= 3.5,
        "template match error {match_error:.2}px"
    );
    assert!(error <= 4.0, "filtered tracking error {error:.2}px");
    assert_eq!(lost, 0, "target must not be marked lost while visible");
}

#[test]
fn stationary_target_does_not_jitter() {
    let mut scene = Scene::new(false);
    let mut tracker = Tracker::new(1);
    tracker.start_at(Some((80, 60)), false);

    let mut sum = 0.0f64;
    let mut sum_sq = 0.0f64;
    let mut count = 0usize;
    for frame in 0..80 {
        scene.render(80.0, 60.0, 36, 80, true, 300 + frame);
        tracker
            .process(&scene.gray, &mut scene.grad, scene.sim_ms)
            .unwrap();
        if frame >= 10 {
            let x = f64::from(tracked_px(&tracker).0);
            sum += x;
            sum_sq += x * x;
            count += 1;
        }
    }
    let mean = sum / count as f64;
    let variance = sum_sq / count as f64 - mean * mean;
    let deviation = variance.max(0.0).sqrt();
    println!("stationary: mean {mean:.3}px, std {deviation:.3}px");
    assert!(deviation <= 0.5, "stationary jitter {deviation:.3}px");
    assert!((mean - 80.0).abs() <= 2.0, "stationary mean {mean:.3}px");
}

#[test]
fn partial_occlusion_keeps_tracking_and_all_regions_lost_triggers_relock() {
    use kipts_tracker_core::tracker::LOST_THRESHOLD;
    use kipts_tracker_core::vision::ROI_SIZE;

    let mut frame = vec![0; IMAGE_PIXELS];
    let mut grad = vec![0; IMAGE_PIXELS];
    let mut rng = Rng::new(42);
    for x in [20, 76, 128] {
        for y in 20..20 + ROI_SIZE {
            for pixel in &mut frame[y * W + x..y * W + x + ROI_SIZE] {
                *pixel = rng.next_u8();
            }
        }
    }
    let mut tracker = Tracker::new(1);
    tracker.start();
    tracker.process(&frame, &mut grad, 0).unwrap();
    assert_eq!(tracker.roi_rects().iter().flatten().count(), 3);
    let (cx, cy) = tracker.last_match_pixel().unwrap();

    // 三块纹理同时右移两像素，左侧整片搜索区被遮住。
    for row in frame.chunks_exact_mut(W) {
        row.copy_within(..W - 2, 2);
        row[..W / 3].fill(0);
    }
    tracker.process(&frame, &mut grad, 40).unwrap();
    assert!(!tracker.output().lost);
    assert_eq!(tracker.last_match_pixel(), Some((cx + 2.0, cy)));

    let blank = vec![0; IMAGE_PIXELS];
    for count in 1..=LOST_THRESHOLD {
        tracker
            .process(&blank, &mut grad, 40 + 40 * u32::from(count))
            .unwrap();
        assert!(tracker.output().lost);
        if count < LOST_THRESHOLD {
            assert_eq!(tracker.state(), TrackState::Tracking);
        }
    }
    assert_eq!(tracker.state(), TrackState::Lost);
    tracker
        .process(&frame, &mut grad, 80 + 40 * u32::from(LOST_THRESHOLD))
        .unwrap();
    assert_eq!(tracker.state(), TrackState::Tracking);
    assert!(!tracker.output().lost);
}

#[test]
fn occlusion_loses_then_reacquires() {
    let mut scene = Scene::new(false);
    let mut tracker = Tracker::new(1);
    tracker.start_at(Some((80, 60)), false);

    for frame in 0..10 {
        scene.render(80.0, 60.0, 36, 70, true, frame);
        tracker
            .process(&scene.gray, &mut scene.grad, scene.sim_ms)
            .unwrap();
    }
    for frame in 0..10 {
        scene.render(80.0, 60.0, 36, 70, false, 100 + frame);
        tracker
            .process(&scene.gray, &mut scene.grad, scene.sim_ms)
            .unwrap();
    }
    assert_eq!(tracker.state(), TrackState::Lost);

    // The H7 re-issues TRACK for the same target after the occlusion.
    tracker.start_at(Some((80, 60)), true);
    let mut acquired_at = None;
    for frame in 0..6 {
        scene.render(92.0, 62.0, 36, 70, true, 200 + frame);
        tracker
            .process(&scene.gray, &mut scene.grad, scene.sim_ms)
            .unwrap();
        if acquired_at.is_none() && !tracker.output().lost {
            acquired_at = Some(frame);
        }
    }
    println!("reacquired at frame {acquired_at:?}");
    assert!(
        acquired_at.is_some_and(|frame| frame <= 2),
        "reacquire within 3 frames"
    );
    let (x, _) = tracked_px(&tracker);
    assert!((x - 92.0).abs() <= 4.0, "reacquired x {x:.2}px");
}
