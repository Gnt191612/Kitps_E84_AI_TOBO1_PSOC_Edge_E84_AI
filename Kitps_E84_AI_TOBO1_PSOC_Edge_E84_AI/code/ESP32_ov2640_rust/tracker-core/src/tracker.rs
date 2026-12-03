//! Three high-gradient ROI tracker.
//!
//! The first frame after a `start` builds a model from up to three 16×16
//! templates selected in a 3×2 grid around the H7-provided seed. Every
//! subsequent frame performs a local SAD search for each template, rejects
//! displacement outliers, averages the remaining displacements and slowly
//! updates the templates. A lost target is re-acquired with the saved templates
//! over an expanding search radius (16 → 32 → 64 px).
//!
//! This is a direct behavioural port of `track_algorithm.c`, `tracker.c`,
//! `filter.c` and `closed_loop.c` from the ESP-IDF firmware, restructured as a
//! single owning state machine instead of file-scope mutable state.

use crate::control::Pid;
use crate::filter::{KalmanFilter, MeanFilter};
use crate::math::{clamp_f32, clamp_i32, median_i32, round_i32};
#[cfg(not(feature = "zncc"))]
use crate::vision::search_patch;
#[cfg(feature = "zncc")]
use crate::vision::search_patch_zncc;
use crate::vision::{
    IMAGE_HEIGHT, IMAGE_PIXELS, IMAGE_WIDTH, PIXEL_TO_MM, ROI_AREA, ROI_MAX, ROI_SIZE, Rect, Roi,
    VisionError, copy_patch, gradient_magnitude, select_rois,
};

/// Local search radius during normal tracking.
pub const TRACK_SEARCH_PX: i32 = 8;
/// Tight search radius when the predicted motion is small.
pub const TRACK_SEARCH_MIN_PX: i32 = 4;
/// Medium search radius before falling back to `TRACK_SEARCH_PX`.
pub const TRACK_SEARCH_MID_PX: i32 = 6;
/// Width of the seed-centred model-building window.
pub const TRACK_SEED_WIN_W: i32 = 64;
/// Height of the seed-centred model-building window.
pub const TRACK_SEED_WIN_H: i32 = 48;
/// Maximum mean absolute difference for an accepted template match.
pub const TRACK_MAD_MAX: f32 = 22.0;
/// Minimum ZNCC score for an accepted template match (P2).
#[cfg(feature = "zncc")]
pub const TRACK_ZNCC_MIN: f32 = 0.60;
/// A displacement more than this many pixels from the median is an outlier.
pub const TRACK_OUTLIER_PX: i32 = 4;
/// Consecutive failed frames before the tracker enters `Lost`.
pub const LOST_THRESHOLD: u8 = 5;
/// Number of re-acquire attempts tried automatically.
pub const RELOCK_MAX_ATTEMPTS: usize = 3;
/// Re-acquire radii, tried in order for each attempt.
pub const RELOCK_RADII: [i32; RELOCK_MAX_ATTEMPTS] = [16, 32, 64];

/// Public tracking state. The H7 only needs to know whether results are valid,
/// but the firmware logs these transitions.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrackState {
    /// No target assigned; no frames are processed.
    Idle,
    /// Templates are matched against every frame.
    Tracking,
    /// Five consecutive match failures; automatic re-acquire attempts have
    /// been exhausted (or have not yet started).
    Lost,
    /// An explicit `RELOCK` command was received; expanding searches run.
    Relocking,
}

impl TrackState {
    pub const fn code(self) -> u8 {
        match self {
            Self::Idle => 0,
            Self::Tracking => 1,
            Self::Lost => 2,
            Self::Relocking => 3,
        }
    }
}

/// A snapshot of the tracker output for one frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrackerOutput {
    pub x_mm: f32,
    pub y_mm: f32,
    pub lost: bool,
    pub pan: f32,
    pub tilt: f32,
}

impl Default for TrackerOutput {
    fn default() -> Self {
        Self {
            x_mm: 0.0,
            y_mm: 0.0,
            lost: false,
            pan: 0.0,
            tilt: 0.0,
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct Model {
    rois: [Roi; ROI_MAX],
    roi_count: usize,
    templates: [[u8; ROI_AREA]; ROI_MAX],
    cx: f32,
    cy: f32,
}

/// Owning tracker state machine.
#[derive(Debug)]
pub struct Tracker {
    state: TrackState,
    model: Option<Model>,
    target_id: u8,
    seed: Option<(i32, i32)>,
    pending_reacquire: bool,
    pending_seed: Option<(i32, i32)>,
    lost_counter: u8,
    relock_attempts: usize,
    lost: bool,
    result_x_mm: f32,
    result_y_mm: f32,
    kalman: KalmanFilter,
    mean: MeanFilter,
    pid: Pid,
    use_kalman: bool,
    prev_time_ms: Option<u32>,
    frame_count: u32,
    last_match_px: Option<(f32, f32)>,
}

impl Tracker {
    /// Create an idle tracker for `target_id`.
    pub fn new(target_id: u8) -> Self {
        Self {
            state: TrackState::Idle,
            model: None,
            target_id,
            seed: None,
            pending_reacquire: false,
            pending_seed: None,
            lost_counter: 0,
            relock_attempts: 0,
            lost: false,
            result_x_mm: 0.0,
            result_y_mm: 0.0,
            kalman: KalmanFilter::new(),
            mean: MeanFilter::new(),
            pid: Pid::new(),
            use_kalman: true,
            prev_time_ms: None,
            frame_count: 0,
            last_match_px: None,
        }
    }

    #[inline]
    pub const fn state(&self) -> TrackState {
        self.state
    }

    #[inline]
    pub const fn target_id(&self) -> u8 {
        self.target_id
    }

    pub fn set_target_id(&mut self, target_id: u8) {
        self.target_id = target_id;
    }

    #[inline]
    pub const fn has_model(&self) -> bool {
        self.model.is_some()
    }

    /// Whether the next processed frame needs a full grayscale image.
    ///
    /// Model build, pending re-acquire and Lost/Relocking paths may read
    /// outside the three normal search bands; the steady Tracking path only
    /// needs the bands around the current ROIs.
    #[inline]
    pub const fn needs_full_gray(&self) -> bool {
        self.model.is_none()
            || self.pending_reacquire
            || !matches!(self.state, TrackState::Tracking)
    }

    #[inline]
    pub const fn frame_count(&self) -> u32 {
        self.frame_count
    }

    /// Latest unfiltered template-match centre in pixels, for diagnostics/tests.
    #[inline]
    pub const fn last_match_pixel(&self) -> Option<(f32, f32)> {
        self.last_match_px
    }

    /// Pixel rectangles of the active 16x16 templates, for host-side monitoring.
    ///
    /// Unused slots are `None`; an idle or lost tracker may still expose the
    /// last model so the PC can show where the templates were.
    pub fn roi_rects(&self) -> [Option<Rect>; ROI_MAX] {
        let mut rects = [None; ROI_MAX];
        if let Some(model) = &self.model {
            for i in 0..model.roi_count {
                rects[i] = Some(Rect::new(
                    model.rois[i].x,
                    model.rois[i].y,
                    ROI_SIZE as i32,
                    ROI_SIZE as i32,
                ));
            }
        }
        rects
    }

    /// Result snapshot, including the most recent PID outputs.
    pub fn output(&self) -> TrackerOutput {
        let (pan, tilt) = self.pid.output();
        TrackerOutput {
            x_mm: self.result_x_mm,
            y_mm: self.result_y_mm,
            lost: self.lost,
            pan,
            tilt,
        }
    }

    /// Reset the output filters. Called when a model is discarded, matching the
    /// C `TrackAlgo_Reset`.
    fn reset_filters(&mut self) {
        self.kalman.reset();
        self.mean.reset();
        self.prev_time_ms = None;
        self.frame_count = 0;
        self.last_match_px = None;
    }

    /// Start tracking with no prediction (full-frame model search).
    pub fn start(&mut self) {
        self.start_at(None, false);
    }

    /// Start tracking with an optional H7 seed in pixels.
    ///
    /// `keep_model` implements the C "same target, re-issue TRACK" case: when a
    /// model already exists, try the old templates near the new seed first and
    /// fall back to rebuilding the model only if that fails.
    pub fn start_at(&mut self, seed: Option<(i32, i32)>, keep_model: bool) {
        self.state = TrackState::Tracking;
        self.lost_counter = 0;
        self.relock_attempts = 0;
        self.lost = false;
        self.pid.reset();

        let seed = seed.map(|(x, y)| {
            (
                clamp_i32(x, 0, IMAGE_WIDTH as i32 - 1),
                clamp_i32(y, 0, IMAGE_HEIGHT as i32 - 1),
            )
        });

        if keep_model && self.model.is_some() {
            self.pending_reacquire = true;
            self.pending_seed = seed;
        } else {
            self.model = None;
            self.seed = seed;
            self.pending_reacquire = false;
            self.pending_seed = None;
            self.reset_filters();
        }
    }

    /// Stop tracking and release the model.
    pub fn stop(&mut self) {
        self.state = TrackState::Idle;
        self.lost = true;
        self.model = None;
        self.seed = None;
        self.pending_reacquire = false;
        self.pending_seed = None;
        self.reset_filters();
    }

    /// Trigger an explicit relock. In `Idle` the command is ignored: there is no
    /// model to re-acquire and the C state machine would otherwise drift into
    /// `Lost` without ever having tracked anything.
    pub fn relock(&mut self) {
        if self.state != TrackState::Idle {
            self.state = TrackState::Relocking;
            self.relock_attempts = 0;
        }
    }

    /// Process one grayscale frame.
    ///
    /// `now_ms` is a monotonic millisecond timestamp used for the Kalman `dt`.
    /// `grad` is a reusable full-frame scratch buffer; it is only written while
    /// a model is being built.
    pub fn process(
        &mut self,
        frame: &[u8],
        grad: &mut [u8],
        now_ms: u32,
    ) -> Result<TrackState, VisionError> {
        if frame.len() < IMAGE_PIXELS || grad.len() < IMAGE_PIXELS {
            return Err(VisionError::BufferTooSmall);
        }
        self.frame_count = self.frame_count.saturating_add(1);

        match self.state {
            TrackState::Idle => {
                self.lost = true;
            }
            TrackState::Tracking => {
                if self.pending_reacquire {
                    self.pending_reacquire = false;
                    let seed = self.pending_seed.take();
                    match self.reacquire(frame, seed, RELOCK_RADII[1]) {
                        Ok((x, y)) => {
                            self.lost = false;
                            self.result_x_mm = x;
                            self.result_y_mm = y;
                            self.pid.update(x, y);
                            return Ok(self.state);
                        }
                        Err(_) => {
                            // Fall back to rebuilding the templates at the new
                            // seed. The C code resets the algorithm and then
                            // processes this same frame.
                            self.model = None;
                            self.seed = seed;
                            self.reset_filters();
                        }
                    }
                }

                match self.track_frame(frame, grad, now_ms) {
                    Ok((x, y)) => {
                        self.lost_counter = 0;
                        self.lost = false;
                        self.result_x_mm = x;
                        self.result_y_mm = y;
                        self.pid.update(x, y);
                    }
                    Err(_) => {
                        self.lost_counter = self.lost_counter.saturating_add(1);
                        self.lost = true;
                        if self.lost_counter >= LOST_THRESHOLD {
                            self.state = TrackState::Lost;
                            self.relock_attempts = 0;
                            self.pid.reset();
                        }
                    }
                }
            }
            TrackState::Lost => {
                self.lost = true;
                if self.relock_attempts < RELOCK_MAX_ATTEMPTS {
                    let radius = RELOCK_RADII[self.relock_attempts];
                    match self.reacquire(frame, None, radius) {
                        Ok((x, y)) => {
                            // The C code only flips the state here; updating the
                            // result immediately is more consistent for the H7
                            // and avoids one frame of stale coordinates.
                            self.state = TrackState::Tracking;
                            self.lost_counter = 0;
                            self.lost = false;
                            self.result_x_mm = x;
                            self.result_y_mm = y;
                            self.pid.update(x, y);
                        }
                        Err(_) => {
                            self.relock_attempts += 1;
                        }
                    }
                }
            }
            TrackState::Relocking => {
                self.lost = true;
                if self.relock_attempts < RELOCK_MAX_ATTEMPTS {
                    let radius = RELOCK_RADII[self.relock_attempts];
                    match self.reacquire(frame, None, radius) {
                        Ok((x, y)) => {
                            self.state = TrackState::Tracking;
                            self.lost_counter = 0;
                            self.lost = false;
                            self.result_x_mm = x;
                            self.result_y_mm = y;
                            self.pid.update(x, y);
                        }
                        Err(_) => {
                            self.relock_attempts += 1;
                            if self.relock_attempts >= RELOCK_MAX_ATTEMPTS {
                                self.state = TrackState::Lost;
                            }
                        }
                    }
                }
            }
        }

        Ok(self.state)
    }

    /// Kalman time step in seconds, clamped exactly like the C implementation.
    fn time_step(&mut self, now_ms: u32) -> f32 {
        let dt = match self.prev_time_ms {
            Some(previous) => {
                let elapsed = now_ms.wrapping_sub(previous) as f32 / 1000.0;
                if elapsed <= 0.0 || elapsed > 0.5 {
                    0.033
                } else {
                    elapsed
                }
            }
            None => 0.033,
        };
        self.prev_time_ms = Some(now_ms);
        dt
    }

    fn track_frame(
        &mut self,
        frame: &[u8],
        grad: &mut [u8],
        now_ms: u32,
    ) -> Result<(f32, f32), VisionError> {
        if self.model.is_none() {
            let model = build_model(frame, grad, self.seed)?;
            let (cx, cy) = (model.cx, model.cy);
            self.last_match_px = Some((cx, cy));
            self.model = Some(model);
            // A freshly built model has no filtered history yet; return the raw
            // centre like `TrackAlgo_Process` did.
            return Ok((cx * PIXEL_TO_MM, cy * PIXEL_TO_MM));
        }

        let dt = if self.use_kalman {
            Some(self.time_step(now_ms))
        } else {
            None
        };
        let prediction = match dt {
            Some(dt) if self.kalman.is_initialized() => {
                let (px, py) = self.kalman.predict(dt);
                Some((px / PIXEL_TO_MM, py / PIXEL_TO_MM))
            }
            _ => None,
        };
        let radius = self.search_radius(prediction);

        let (mm_x, mm_y) = {
            let model = self.model.as_mut().expect("model checked above");
            match_frame(model, frame, radius, prediction, self.frame_count % 2 == 0)?;
            self.last_match_px = Some((model.cx, model.cy));
            (model.cx * PIXEL_TO_MM, model.cy * PIXEL_TO_MM)
        };

        Ok(if let Some(dt) = dt {
            self.kalman.update(mm_x, mm_y, dt)
        } else {
            self.mean.update(mm_x, mm_y)
        })
    }

    /// Run the saved templates around an optional seed/current centre.
    fn reacquire(
        &mut self,
        frame: &[u8],
        seed: Option<(i32, i32)>,
        radius: i32,
    ) -> Result<(f32, f32), VisionError> {
        let (x, y) = {
            let model = self.model.as_mut().ok_or(VisionError::NoFeatures)?;

            if let Some((seed_x, seed_y)) = seed {
                // Move the whole ROI layout with the predicted centre, keeping
                // the relative placement of the three templates.
                let shift_x = seed_x - round_i32(model.cx);
                let shift_y = seed_y - round_i32(model.cy);
                for roi in &mut model.rois[..model.roi_count] {
                    roi.x = clamp_i32(roi.x + shift_x, 0, IMAGE_WIDTH as i32 - ROI_SIZE as i32);
                    roi.y = clamp_i32(roi.y + shift_y, 0, IMAGE_HEIGHT as i32 - ROI_SIZE as i32);
                }
                model.cx = seed_x as f32;
                model.cy = seed_y as f32;
            }

            match_frame(model, frame, radius, None, false)?;
            self.last_match_px = Some((model.cx, model.cy));
            (model.cx * PIXEL_TO_MM, model.cy * PIXEL_TO_MM)
        };
        Ok((x, y))
    }

    /// Tighten the search when the Kalman predicted motion is small.
    fn search_radius(&self, prediction: Option<(f32, f32)>) -> i32 {
        let Some((px, py)) = prediction else {
            return TRACK_SEARCH_PX;
        };
        let Some((lx, ly)) = self.last_match_px else {
            return TRACK_SEARCH_PX;
        };
        let dx = px - lx;
        let dy = py - ly;
        let speed_sq = dx * dx + dy * dy;
        if speed_sq <= 4.0 {
            TRACK_SEARCH_MIN_PX
        } else if speed_sq <= 36.0 {
            TRACK_SEARCH_MID_PX
        } else {
            TRACK_SEARCH_PX
        }
    }
}

/// Build a model: gradient image, ROI selection and template capture.
fn build_model(
    frame: &[u8],
    grad: &mut [u8],
    seed: Option<(i32, i32)>,
) -> Result<Model, VisionError> {
    gradient_magnitude(frame, grad)?;

    let rect = match seed {
        Some((seed_x, seed_y)) => {
            let x = clamp_i32(
                seed_x - TRACK_SEED_WIN_W / 2,
                0,
                IMAGE_WIDTH as i32 - TRACK_SEED_WIN_W,
            );
            let y = clamp_i32(
                seed_y - TRACK_SEED_WIN_H / 2,
                0,
                IMAGE_HEIGHT as i32 - TRACK_SEED_WIN_H,
            );
            Rect::new(x, y, TRACK_SEED_WIN_W, TRACK_SEED_WIN_H)
        }
        None => Rect::full(),
    };

    let mut rois = [Roi::default(); ROI_MAX];
    let roi_count = select_rois(grad, rect, &mut rois)?;
    if roi_count == 0 {
        return Err(VisionError::NoFeatures);
    }

    let mut templates = [[0u8; ROI_AREA]; ROI_MAX];
    let mut sum_x = 0.0f32;
    let mut sum_y = 0.0f32;
    for i in 0..roi_count {
        copy_patch(frame, rois[i].x, rois[i].y, &mut templates[i])?;
        sum_x += rois[i].x as f32 + ROI_SIZE as f32 / 2.0;
        sum_y += rois[i].y as f32 + ROI_SIZE as f32 / 2.0;
    }

    let (cx, cy) = match seed {
        Some((seed_x, seed_y)) => (seed_x as f32, seed_y as f32),
        None => (sum_x / roi_count as f32, sum_y / roi_count as f32),
    };

    Ok(Model {
        rois,
        roi_count,
        templates,
        cx,
        cy,
    })
}

/// Match all templates in the current frame and update the model centre.
fn match_frame(
    model: &mut Model,
    frame: &[u8],
    radius: i32,
    prediction: Option<(f32, f32)>,
    update_templates: bool,
) -> Result<(), VisionError> {
    let mut next_x = [0i32; ROI_MAX];
    let mut next_y = [0i32; ROI_MAX];
    let mut dx = [0i32; ROI_MAX];
    let mut dy = [0i32; ROI_MAX];
    let mut ok = [false; ROI_MAX];
    let mut ok_count = 0usize;

    let (shift_x, shift_y) = prediction
        .map(|(px, py)| (round_i32(px - model.cx), round_i32(py - model.cy)))
        .unwrap_or((0, 0));

    for i in 0..model.roi_count {
        let roi = model.rois[i];
        let template = &model.templates[i];
        let search_x = clamp_i32(roi.x + shift_x, 0, IMAGE_WIDTH as i32 - ROI_SIZE as i32);
        let search_y = clamp_i32(roi.y + shift_y, 0, IMAGE_HEIGHT as i32 - ROI_SIZE as i32);
        // Coarse step 2, then a ±1 refinement. For normal tracking this cuts
        // the candidate count roughly in half; the same path also handles the
        // larger re-acquire radii.
        #[cfg(feature = "zncc")]
        let (score, best_x, best_y) =
            match search_patch_zncc(frame, template, search_x, search_y, radius, 2)
                .and_then(|(_, x, y)| search_patch_zncc(frame, template, x, y, 1, 1))
            {
                Ok(best) => best,
                Err(VisionError::MatchFailed) => continue,
                Err(err) => return Err(err),
            };
        #[cfg(not(feature = "zncc"))]
        let (score, best_x, best_y) = {
            let (_, coarse_x, coarse_y) =
                search_patch(frame, template, search_x, search_y, radius, 2)?;
            search_patch(frame, template, coarse_x, coarse_y, 1, 1)?
        };

        #[cfg(feature = "zncc")]
        let accepted = score >= TRACK_ZNCC_MIN;
        #[cfg(not(feature = "zncc"))]
        let accepted = score <= TRACK_MAD_MAX;

        ok[i] = accepted;
        next_x[i] = best_x;
        next_y[i] = best_y;
        dx[i] = best_x - roi.x;
        dy[i] = best_y - roi.y;
        if ok[i] {
            ok_count += 1;
        }
    }

    if ok_count == 0 {
        return Err(VisionError::MatchFailed);
    }

    // Median displacement of all accepted regions; the regions should move
    // together with the target.
    let mut median_dx_values = [0i32; ROI_MAX];
    let mut median_dy_values = [0i32; ROI_MAX];
    let mut median_count = 0usize;
    for i in 0..model.roi_count {
        if ok[i] {
            median_dx_values[median_count] = dx[i];
            median_dy_values[median_count] = dy[i];
            median_count += 1;
        }
    }
    let median_dx = median_i32(&mut median_dx_values, median_count);
    let median_dy = median_i32(&mut median_dy_values, median_count);

    let mut shift_x = 0.0f32;
    let mut shift_y = 0.0f32;
    let mut kept = 0usize;
    for i in 0..model.roi_count {
        if !ok[i] {
            continue;
        }
        if (dx[i] - median_dx).abs() > TRACK_OUTLIER_PX
            || (dy[i] - median_dy).abs() > TRACK_OUTLIER_PX
        {
            continue;
        }
        shift_x += dx[i] as f32;
        shift_y += dy[i] as f32;
        kept += 1;
    }
    if kept == 0 {
        return Err(VisionError::MatchFailed);
    }
    shift_x /= kept as f32;
    shift_y /= kept as f32;

    for i in 0..model.roi_count {
        let good = ok[i]
            && (dx[i] - median_dx).abs() <= TRACK_OUTLIER_PX
            && (dy[i] - median_dy).abs() <= TRACK_OUTLIER_PX;
        if good {
            model.rois[i].x = next_x[i];
            model.rois[i].y = next_y[i];

            // Slow template update: T = (3T + current) / 4, gated to every
            // other processed frame to reduce drift and writes.
            if update_templates {
                let template = &mut model.templates[i];
                for row in 0..ROI_SIZE {
                    let src = (next_y[i] as usize + row) * IMAGE_WIDTH + next_x[i] as usize;
                    for col in 0..ROI_SIZE {
                        let old = i32::from(template[row * ROI_SIZE + col]);
                        let new = i32::from(frame[src + col]);
                        template[row * ROI_SIZE + col] = ((3 * old + new) / 4) as u8;
                    }
                }
            }
        } else {
            // Move the unmatched region along with the consensus shift so it
            // can recover on a later frame.
            model.rois[i].x = clamp_i32(
                model.rois[i].x + round_i32(shift_x),
                0,
                IMAGE_WIDTH as i32 - ROI_SIZE as i32,
            );
            model.rois[i].y = clamp_i32(
                model.rois[i].y + round_i32(shift_y),
                0,
                IMAGE_HEIGHT as i32 - ROI_SIZE as i32,
            );
        }
    }

    model.cx = clamp_f32(model.cx + shift_x, 0.0, IMAGE_WIDTH as f32 - 1.0);
    model.cy = clamp_f32(model.cy + shift_y, 0.0, IMAGE_HEIGHT as f32 - 1.0);
    Ok(())
}
