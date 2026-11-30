//! Image preprocessing, gradient extraction and three-ROI selection.
//!
//! The camera delivers QQVGA RGB565 frames (160×120, 2 bytes per pixel). The
//! tracker only needs an 8-bit luminance image. The C implementation used a
//! full-frame Sobel-magnitude buffer while building the initial model and then
//! discarded it; the functions below keep the same math but make the buffers
//! explicit so the firmware can reuse static memory instead of calling
//! `malloc` on every frame.

use crate::math::{clamp_i32, round_i32};

/// Image width in pixels (QVGA/QQVGA sensor window configured as 160×120).
pub const IMAGE_WIDTH: usize = 160;
/// Image height in pixels.
pub const IMAGE_HEIGHT: usize = 120;
/// Number of pixels in one grayscale frame.
pub const IMAGE_PIXELS: usize = IMAGE_WIDTH * IMAGE_HEIGHT;
/// Bytes in one RGB565 frame.
pub const RGB565_FRAME_BYTES: usize = IMAGE_PIXELS * 2;

/// One pixel is treated as 1.875 "pseudo millimetres" by the H7 protocol.
/// The H7 `config_mount.h` uses the same constant.
pub const PIXEL_TO_MM: f32 = 1.875;

/// Edge length of one ROI/template.
pub const ROI_SIZE: usize = 16;
/// Number of pixels in a 16×16 ROI.
pub const ROI_AREA: usize = ROI_SIZE * ROI_SIZE;
/// Maximum number of ROIs kept by the selector.
pub const ROI_MAX: usize = 3;

/// Errors returned by the vision pipeline.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VisionError {
    /// A caller-provided slice is shorter than the image/workspace requires.
    BufferTooSmall,
    /// A rectangle or template would leave the image bounds.
    OutOfBounds,
    /// The ROI selector found no region above its gradient threshold.
    NoFeatures,
    /// Template matching could not find an acceptable match.
    MatchFailed,
    /// The search window was empty (e.g. a radius smaller than the image).
    SearchRange,
}

/// A rectangular region in image coordinates.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Rect {
    pub x: i32,
    pub y: i32,
    pub w: i32,
    pub h: i32,
}

impl Rect {
    pub const fn new(x: i32, y: i32, w: i32, h: i32) -> Self {
        Self { x, y, w, h }
    }

    pub const fn full() -> Self {
        Self::new(0, 0, IMAGE_WIDTH as i32, IMAGE_HEIGHT as i32)
    }
}

/// One high-gradient region selected as a tracking template.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Roi {
    /// Left coordinate of the 16×16 template.
    pub x: i32,
    /// Top coordinate of the 16×16 template.
    pub y: i32,
    /// Mean gradient magnitude inside the region.
    pub score: f32,
}

impl Roi {
    pub const fn new(x: i32, y: i32, score: f32) -> Self {
        Self { x, y, score }
    }
}

impl Default for Roi {
    fn default() -> Self {
        Self::new(0, 0, 0.0)
    }
}

/// Convert a packed RGB565 frame to 8-bit luminance.
///
/// Byte order matches the OV2640 DVP output as consumed by the original C
/// firmware: the first byte is the high byte. The integer weights are the
/// same BT.601 approximation (`77R + 150G + 29B >> 8`).
pub fn rgb565_to_gray(rgb: &[u8], gray: &mut [u8]) -> Result<(), VisionError> {
    if rgb.len() < RGB565_FRAME_BYTES || gray.len() < IMAGE_PIXELS {
        return Err(VisionError::BufferTooSmall);
    }
    for (chunk, out) in rgb.chunks_exact(2).zip(gray.iter_mut()) {
        let pixel = u16::from_be_bytes([chunk[0], chunk[1]]);
        *out = rgb565_pixel_to_gray(pixel);
    }
    Ok(())
}

/// Convert only the pixels inside `rect`.
///
/// This is used for the ROI-only grayscale path: the tracker only reads the
/// search bands around the active templates, so converting the other 16k
/// pixels is wasted work. The rectangle is clipped to the image.
pub fn rgb565_to_gray_rect(rgb: &[u8], gray: &mut [u8], rect: Rect) -> Result<(), VisionError> {
    if rgb.len() < RGB565_FRAME_BYTES || gray.len() < IMAGE_PIXELS {
        return Err(VisionError::BufferTooSmall);
    }
    let x0 = rect.x.max(0).min(IMAGE_WIDTH as i32);
    let y0 = rect.y.max(0).min(IMAGE_HEIGHT as i32);
    let x1 = (rect.x + rect.w).max(0).min(IMAGE_WIDTH as i32);
    let y1 = (rect.y + rect.h).max(0).min(IMAGE_HEIGHT as i32);
    if x1 <= x0 || y1 <= y0 {
        return Ok(());
    }

    for y in y0..y1 {
        let row_start = (y as usize * IMAGE_WIDTH + x0 as usize) * 2;
        let row_end = (y as usize * IMAGE_WIDTH + x1 as usize) * 2;
        let gray_start = y as usize * IMAGE_WIDTH + x0 as usize;
        for (out, chunk) in gray[gray_start..gray_start + (x1 - x0) as usize]
            .iter_mut()
            .zip(rgb[row_start..row_end].chunks_exact(2))
        {
            *out = rgb565_pixel_to_gray(u16::from_be_bytes([chunk[0], chunk[1]]));
        }
    }
    Ok(())
}

#[inline]
fn rgb565_pixel_to_gray(pixel: u16) -> u8 {
    // The OV2640/DVP path emits the RGB565 high byte first. This also matches
    // the PC colour preview decoder.
    let r = ((pixel >> 8) & 0xF8) as u32;
    let g = ((pixel >> 3) & 0xFC) as u32;
    let b = ((pixel << 3) & 0xF8) as u32;
    ((77 * r + 150 * g + 29 * b) >> 8) as u8
}

/// Full-frame Sobel gradient magnitude, `|gx| + |gy|`, clamped to 255.
///
/// The border is left at zero, which matches the C implementation and avoids
/// special-casing the first/last row and column in the ROI scorer.
pub fn gradient_magnitude(gray: &[u8], grad: &mut [u8]) -> Result<(), VisionError> {
    if gray.len() < IMAGE_PIXELS || grad.len() < IMAGE_PIXELS {
        return Err(VisionError::BufferTooSmall);
    }
    grad[..IMAGE_PIXELS].fill(0);

    for y in 1..IMAGE_HEIGHT - 1 {
        let row_above = &gray[(y - 1) * IMAGE_WIDTH..y * IMAGE_WIDTH];
        let row = &gray[y * IMAGE_WIDTH..(y + 1) * IMAGE_WIDTH];
        let row_below = &gray[(y + 1) * IMAGE_WIDTH..(y + 2) * IMAGE_WIDTH];
        let out = &mut grad[y * IMAGE_WIDTH..(y + 1) * IMAGE_WIDTH];

        for x in 1..IMAGE_WIDTH - 1 {
            let gx = -i32::from(row_above[x - 1]) + i32::from(row_above[x + 1])
                - 2 * i32::from(row[x - 1])
                + 2 * i32::from(row[x + 1])
                - i32::from(row_below[x - 1])
                + i32::from(row_below[x + 1]);
            let gy = -i32::from(row_above[x - 1])
                - 2 * i32::from(row_above[x])
                - i32::from(row_above[x + 1])
                + i32::from(row_below[x - 1])
                + 2 * i32::from(row_below[x])
                + i32::from(row_below[x + 1]);
            let magnitude = gx.abs() + gy.abs();
            out[x] = magnitude.min(255) as u8;
        }
    }
    Ok(())
}

/// Mean gradient magnitude over a 16×16 region. Assumes the region is inside
/// the image; the selector clips its rectangles first.
fn region_mean(grad: &[u8], x: i32, y: i32) -> f32 {
    let x = x as usize;
    let y = y as usize;
    let mut sum = 0u32;
    for row in 0..ROI_SIZE {
        let start = (y + row) * IMAGE_WIDTH + x;
        let line = &grad[start..start + ROI_SIZE];
        sum += line.iter().map(|&v| u32::from(v)).sum::<u32>();
    }
    sum as f32 / ROI_AREA as f32
}

/// Insert a candidate into the descending top-`ROI_MAX` list.
fn insert_roi(rois: &mut [Roi; ROI_MAX], count: &mut usize, candidate: Roi) {
    if *count < ROI_MAX {
        rois[*count] = candidate;
        *count += 1;
        let mut i = *count - 1;
        while i > 0 && rois[i].score > rois[i - 1].score {
            rois.swap(i, i - 1);
            i -= 1;
        }
    } else if candidate.score > rois[ROI_MAX - 1].score {
        rois[ROI_MAX - 1] = candidate;
        let mut i = ROI_MAX - 1;
        while i > 0 && rois[i].score > rois[i - 1].score {
            rois.swap(i, i - 1);
            i -= 1;
        }
    }
}

/// Select up to three high-gradient 16×16 regions inside `rect`.
///
/// The search grid, 4-pixel stride, minimum score and overlap rule are ported
/// from `Vision/roi/roi_select.c`. When a seed is available the caller passes a
/// 64×48 rectangle around the seed; otherwise the full frame is used.
pub fn select_rois(
    grad: &[u8],
    rect: Rect,
    rois: &mut [Roi; ROI_MAX],
) -> Result<usize, VisionError> {
    if grad.len() < IMAGE_PIXELS {
        return Err(VisionError::BufferTooSmall);
    }

    let mut rx = rect.x;
    let mut ry = rect.y;
    let mut rw = rect.w;
    let mut rh = rect.h;
    if rw <= 0 || rh <= 0 {
        return Ok(0);
    }
    if rx < 0 {
        rw += rx;
        rx = 0;
    }
    if ry < 0 {
        rh += ry;
        ry = 0;
    }
    if rx + rw > IMAGE_WIDTH as i32 {
        rw = IMAGE_WIDTH as i32 - rx;
    }
    if ry + rh > IMAGE_HEIGHT as i32 {
        rh = IMAGE_HEIGHT as i32 - ry;
    }
    if rw < ROI_SIZE as i32 || rh < ROI_SIZE as i32 {
        return Ok(0);
    }

    let cell_w = (rw / 3).max(ROI_SIZE as i32);
    let cell_h = (rh / 2).max(ROI_SIZE as i32);
    let mut count = 0usize;

    for gy in 0..2 {
        for gx in 0..3 {
            let cell_x = rx + gx * cell_w;
            let cell_y = ry + gy * cell_h;
            if cell_x + ROI_SIZE as i32 > IMAGE_WIDTH as i32
                || cell_y + ROI_SIZE as i32 > IMAGE_HEIGHT as i32
            {
                continue;
            }

            let mut best_score = 0.0f32;
            let mut best_x = cell_x;
            let mut best_y = cell_y;

            let mut y = cell_y;
            while y <= cell_y + cell_h - ROI_SIZE as i32
                && y + ROI_SIZE as i32 <= IMAGE_HEIGHT as i32
            {
                let mut x = cell_x;
                while x <= cell_x + cell_w - ROI_SIZE as i32
                    && x + ROI_SIZE as i32 <= IMAGE_WIDTH as i32
                {
                    let score = region_mean(grad, x, y);
                    if score > best_score {
                        best_score = score;
                        best_x = x;
                        best_y = y;
                    }
                    x += 4;
                }
                y += 4;
            }

            let too_close = rois[..count].iter().any(|roi| {
                (roi.x - best_x).abs() < ROI_SIZE as i32 && (roi.y - best_y).abs() < ROI_SIZE as i32
            });
            if !too_close && best_score > 10.0 {
                insert_roi(
                    rois,
                    &mut count,
                    Roi {
                        x: best_x,
                        y: best_y,
                        score: best_score,
                    },
                );
            }
        }
    }

    Ok(count)
}

/// Copy a 16×16 patch out of a grayscale image.
pub fn copy_patch(
    gray: &[u8],
    x: i32,
    y: i32,
    out: &mut [u8; ROI_AREA],
) -> Result<(), VisionError> {
    if gray.len() < IMAGE_PIXELS {
        return Err(VisionError::BufferTooSmall);
    }
    if x < 0
        || y < 0
        || x + ROI_SIZE as i32 > IMAGE_WIDTH as i32
        || y + ROI_SIZE as i32 > IMAGE_HEIGHT as i32
    {
        return Err(VisionError::OutOfBounds);
    }
    let x = x as usize;
    let y = y as usize;
    for row in 0..ROI_SIZE {
        let src = (y + row) * IMAGE_WIDTH + x;
        let dst = row * ROI_SIZE;
        out[dst..dst + ROI_SIZE].copy_from_slice(&gray[src..src + ROI_SIZE]);
    }
    Ok(())
}

/// Sum of absolute differences between a 16×16 patch and a template.
///
/// Stops early when the partial sum reaches `limit`, which is how the C code
/// prunes candidates that cannot beat the current best match.
fn patch_sad(gray: &[u8], x: i32, y: i32, template: &[u8; ROI_AREA], limit: u32) -> u32 {
    let x = x as usize;
    let y = y as usize;
    let mut sad = 0u32;
    for row in 0..ROI_SIZE {
        let src = (y + row) * IMAGE_WIDTH + x;
        let tpl = row * ROI_SIZE;
        let src_row = &gray[src..src + ROI_SIZE];
        let tpl_row = &template[tpl..tpl + ROI_SIZE];
        for (&a, &b) in src_row.iter().zip(tpl_row) {
            sad += u32::from(a.abs_diff(b));
        }
        if sad >= limit {
            return sad;
        }
    }
    sad
}

/// Search for a template around `(x0, y0)` and return
/// `(mean absolute difference, best_x, best_y)`.
///
/// `radius` is in pixels and `step` is normally 1 (or 2 for the coarse pass of
/// a large relock search).
#[inline]
pub fn search_patch(
    gray: &[u8],
    template: &[u8; ROI_AREA],
    x0: i32,
    y0: i32,
    radius: i32,
    step: i32,
) -> Result<(f32, i32, i32), VisionError> {
    if gray.len() < IMAGE_PIXELS {
        return Err(VisionError::BufferTooSmall);
    }
    let radius = radius.max(0);
    let step = step.max(1);
    let max_x = IMAGE_WIDTH as i32 - ROI_SIZE as i32;
    let max_y = IMAGE_HEIGHT as i32 - ROI_SIZE as i32;
    let xmin = clamp_i32(x0 - radius, 0, max_x);
    let xmax = clamp_i32(x0 + radius, 0, max_x);
    let ymin = clamp_i32(y0 - radius, 0, max_y);
    let ymax = clamp_i32(y0 + radius, 0, max_y);
    if xmin > xmax || ymin > ymax {
        return Err(VisionError::SearchRange);
    }

    let mut best = u32::MAX;
    let mut best_x = x0;
    let mut best_y = y0;
    let mut y = ymin;
    while y <= ymax {
        let mut x = xmin;
        while x <= xmax {
            let sad = patch_sad(gray, x, y, template, best);
            if sad < best {
                best = sad;
                best_x = x;
                best_y = y;
                if best == 0 {
                    return Ok((0.0, best_x, best_y));
                }
            }
            x += step;
        }
        y += step;
    }
    if best == u32::MAX {
        return Err(VisionError::SearchRange);
    }
    Ok((best as f32 / ROI_AREA as f32, best_x, best_y))
}

/// ZNCC template search with the same coarse-to-fine contract as
/// [`search_patch`]. Returns the normalized correlation in `[-1, 1]`.
///
/// This is the P2 illumination-robust matcher: unlike SAD, it subtracts the
/// template and candidate means, so a global brightness offset does not change
/// the score. It does not yet implement bounded partial correlation; the
/// coarse pass plus the row-independent full score is the first P2 increment.
#[cfg(feature = "zncc")]
pub fn search_patch_zncc(
    gray: &[u8],
    template: &[u8; ROI_AREA],
    x0: i32,
    y0: i32,
    radius: i32,
    step: i32,
) -> Result<(f32, i32, i32), VisionError> {
    if gray.len() < IMAGE_PIXELS {
        return Err(VisionError::BufferTooSmall);
    }
    let radius = radius.max(0);
    let step = step.max(1);
    let max_x = IMAGE_WIDTH as i32 - ROI_SIZE as i32;
    let max_y = IMAGE_HEIGHT as i32 - ROI_SIZE as i32;
    let xmin = clamp_i32(x0 - radius, 0, max_x);
    let xmax = clamp_i32(x0 + radius, 0, max_x);
    let ymin = clamp_i32(y0 - radius, 0, max_y);
    let ymax = clamp_i32(y0 + radius, 0, max_y);
    if xmin > xmax || ymin > ymax {
        return Err(VisionError::SearchRange);
    }

    let n = ROI_AREA as f32;
    let mut t_sum = 0.0f32;
    let mut t_sq = 0.0f32;
    for &value in template {
        let v = f32::from(value);
        t_sum += v;
        t_sq += v * v;
    }
    let t_mean = t_sum / n;
    let t_var = (t_sq - n * t_mean * t_mean).max(0.0);
    if t_var < 1.0e-6 {
        return Err(VisionError::MatchFailed);
    }

    let mut best = -1.0f32;
    let mut best_x = x0;
    let mut best_y = y0;
    let mut y = ymin;
    while y <= ymax {
        let mut x = xmin;
        while x <= xmax {
            let mut sum = 0.0f32;
            let mut sq = 0.0f32;
            let mut cross = 0.0f32;
            for row in 0..ROI_SIZE {
                let src = (y as usize + row) * IMAGE_WIDTH + x as usize;
                let tpl = row * ROI_SIZE;
                for col in 0..ROI_SIZE {
                    let value = f32::from(gray[src + col]);
                    sum += value;
                    sq += value * value;
                    cross += value * f32::from(template[tpl + col]);
                }
            }
            let mean = sum / n;
            let var = (sq - n * mean * mean).max(0.0);
            let denom = libm::sqrtf(var * t_var);
            let score = if denom > 1.0e-6 {
                ((cross - n * mean * t_mean) / denom).clamp(-1.0, 1.0)
            } else {
                -1.0
            };
            if score > best {
                best = score;
                best_x = x;
                best_y = y;
                if score >= 0.999 {
                    return Ok((score, best_x, best_y));
                }
            }
            x += step;
        }
        y += step;
    }
    if best < -0.5 {
        return Err(VisionError::MatchFailed);
    }
    Ok((best, best_x, best_y))
}

/// Rounded pixel-to-millimetre conversion used by the protocol result.
#[inline]
pub fn pixel_to_mm_x(px: f32) -> f32 {
    px * PIXEL_TO_MM
}

/// Rounded pixel-to-millimetre conversion for Y (same scale as X).
#[inline]
pub fn pixel_to_mm_y(py: f32) -> f32 {
    py * PIXEL_TO_MM
}

#[inline]
pub fn round_pixels_to_i32(pixels: f32) -> i32 {
    round_i32(pixels)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn grayscale_conversion_known_values() {
        // Pure red (R=31, G=0, B=0) in RGB565.
        let mut rgb = [0u8; RGB565_FRAME_BYTES];
        rgb[0] = 0xF8;
        rgb[1] = 0x00;
        let mut gray = [0u8; IMAGE_PIXELS];
        rgb565_to_gray(&rgb, &mut gray).unwrap();
        // r=248, g=0, b=0 -> (77*248)>>8 = 74
        assert_eq!(gray[0], 74);

        rgb[0] = 0x07;
        rgb[1] = 0xE0; // green
        rgb565_to_gray(&rgb, &mut gray).unwrap();
        // g=252 -> (150*252)>>8 = 147
        assert_eq!(gray[0], 147);
    }

    #[test]
    fn grayscale_rect_matches_full_frame() {
        let mut rgb = [0u8; RGB565_FRAME_BYTES];
        for (index, byte) in rgb.iter_mut().enumerate() {
            *byte = (index * 7 + 3) as u8;
        }
        let mut full = [0u8; IMAGE_PIXELS];
        rgb565_to_gray(&rgb, &mut full).unwrap();

        let rect = Rect::new(20, 30, 20, 20);
        let mut partial = [0u8; IMAGE_PIXELS];
        rgb565_to_gray_rect(&rgb, &mut partial, rect).unwrap();

        for y in 30..50 {
            for x in 20..40 {
                assert_eq!(full[y * IMAGE_WIDTH + x], partial[y * IMAGE_WIDTH + x]);
            }
        }
        assert_eq!(partial[0], 0);
        assert_eq!(partial[IMAGE_PIXELS - 1], 0);
    }

    #[cfg(feature = "zncc")]
    #[test]
    fn zncc_survives_brightness_offset() {
        let mut base = [0u8; IMAGE_PIXELS];
        for y in 40..56 {
            for x in 40..56 {
                base[y * IMAGE_WIDTH + x] = ((x * 17 + y * 31) & 0xFF) as u8;
            }
        }
        let mut template = [0u8; ROI_AREA];
        copy_patch(&base, 40, 40, &mut template).unwrap();

        let mut bright = [0u8; IMAGE_PIXELS];
        for (dst, src) in bright.iter_mut().zip(base) {
            *dst = src.saturating_add(40);
        }
        let (score, x, y) = search_patch_zncc(&bright, &template, 40, 40, 4, 1).unwrap();
        assert!(score > 0.99, "score={score}");
        assert_eq!((x, y), (40, 40));
    }

    #[test]
    fn gradient_is_zero_on_flat_image_and_positive_on_edge() {
        let gray = [128u8; IMAGE_PIXELS];
        let mut grad = [0u8; IMAGE_PIXELS];
        gradient_magnitude(&gray, &mut grad).unwrap();
        assert!(grad.iter().all(|&v| v == 0));

        let mut gray = [0u8; IMAGE_PIXELS];
        for y in 0..IMAGE_HEIGHT {
            for x in 80..IMAGE_WIDTH {
                gray[y * IMAGE_WIDTH + x] = 255;
            }
        }
        gradient_magnitude(&gray, &mut grad).unwrap();
        assert!(grad[60 * IMAGE_WIDTH + 80] > 0);
    }

    #[test]
    fn roi_selection_prefers_textured_region() {
        let mut gray = [0u8; IMAGE_PIXELS];
        // Checkerboard in the middle-right; flat elsewhere.
        for y in 40..80 {
            for x in 96..128 {
                gray[y * IMAGE_WIDTH + x] = if (x / 4 + y / 4) % 2 == 0 { 0 } else { 255 };
            }
        }
        let mut grad = [0u8; IMAGE_PIXELS];
        gradient_magnitude(&gray, &mut grad).unwrap();
        let mut rois = [Roi::default(); ROI_MAX];
        let count = select_rois(&grad, Rect::full(), &mut rois).unwrap();
        assert!(count > 0);
        assert!(rois[..count].iter().any(|r| r.x >= 88 && r.y >= 32));
        assert!(rois[0].score >= rois[count - 1].score);
    }

    #[test]
    fn search_finds_shifted_patch() {
        let mut gray = [0u8; IMAGE_PIXELS];
        for y in 30..46 {
            for x in 30..46 {
                gray[y * IMAGE_WIDTH + x] = ((x * 7 + y * 13) % 255) as u8;
            }
        }
        let mut template = [0u8; ROI_AREA];
        copy_patch(&gray, 30, 30, &mut template).unwrap();

        // Move the patch by (+5, +3), preserving the template's relative
        // texture. A freshly generated pattern would not match the template.
        let mut moved = [0u8; IMAGE_PIXELS];
        for y in 0..ROI_SIZE {
            for x in 0..ROI_SIZE {
                moved[(33 + y) * IMAGE_WIDTH + (35 + x)] = template[y * ROI_SIZE + x];
            }
        }
        let (mad, x, y) = search_patch(&moved, &template, 30, 30, 8, 1).unwrap();
        assert!(mad < 1.0);
        assert_eq!((x, y), (35, 33));
    }
}
