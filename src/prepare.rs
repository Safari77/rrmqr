use std::{cmp, num::NonZeroUsize, sync::Arc};

use image::{GrayImage, RgbImage};
use lru::LruCache;

use crate::identify::{Point, match_capstones::CapStoneGroup};

const REGION_CACHE_CAP: NonZeroUsize = NonZeroUsize::MIN.saturating_add(250);

// ============================================================================
// CONFIGURATION
// ============================================================================

#[derive(Clone, Debug)]
pub struct PreparationConfig {
    /// 0-255 global threshold adjustment (positive makes image darker/more black)
    pub threshold_bias: i16,
    /// Weights for R, G, B channels [Red, Green, Blue]. Default [0.299, 0.587, 0.114]
    pub rgb_bias: [f32; 3],
    /// If true, stretches histogram to 0..255 (fixes low contrast 0x50 vs 0x52)
    pub contrast_stretch: bool,
    /// If true, uses imageproc's adaptive thresholding (slower but handles shadows)
    pub use_adaptive: bool,
    /// Block radius for adaptive / Wolf-Jolion thresholding (default ~50)
    pub adaptive_block_radius: u32,
    /// Constant subtracted from the mean or weighted mean (default ~10).
    /// Positive values make the result blacker (more strict).
    pub adaptive_threshold_delta: i32,
    /// If true, uses the Hybrid Binarizer (a local thresholding algorithm designed for
    /// high frequency images like QR codes). Takes precedence over `use_adaptive`.
    pub use_hybrid_binarizer: bool,
    /// If true, uses Wolf-Jolion local thresholding with integral images and barcode
    /// flat-region protection. Takes precedence over `use_hybrid_binarizer` and `use_adaptive`.
    pub use_wolf_jolion: bool,
    /// Wolf-Jolion contrast sensitivity parameter `k` (typically 0.3..0.5, default 0.5).
    pub wolf_jolion_k: f32,
}

impl Default for PreparationConfig {
    fn default() -> Self {
        Self {
            threshold_bias: 1,
            rgb_bias: [0.299, 0.587, 0.114],
            contrast_stretch: false,
            use_adaptive: false,
            adaptive_block_radius: 50,
            adaptive_threshold_delta: 10,
            use_hybrid_binarizer: false,
            use_wolf_jolion: false,
            wolf_jolion_k: 0.5,
        }
    }
}

// ============================================================================
// PREPARED IMAGE
// ============================================================================

/// An black-and-white image that can be mutated on search for QR codes
#[derive(Clone)]
pub struct PreparedImage<S> {
    buffer: S,
    cache: LruCache<u8, ColoredRegion>,
    /// Per-pixel binarization margin `|luma - threshold|` (`0..=255`) for soft-decision
    /// erasure marking, shared across clones via `Arc`.
    confidence: Option<Arc<[u8]>>,
    /// Global Otsu threshold used when binarizing with default global thresholding.
    /// Combined with `confidence` and `buffer`, this allows lossless grayscale
    /// reconstruction for local Wolf-Jolion fallback when global Otsu fails on
    /// unevenly illuminated or cylindrically shaded rMQR codes.
    global_threshold: Option<u8>,
}

pub trait ImageBuffer {
    fn width(&self) -> usize;
    fn height(&self) -> usize;
    fn get_pixel(&self, x: usize, y: usize) -> u8;
    fn set_pixel(&mut self, x: usize, y: usize, val: u8);
}

// Implement for standard image crate types
#[cfg(feature = "img")]
impl<
    T: image::GenericImage<Pixel = image::Luma<u8>> + image::GenericImageView<Pixel = image::Luma<u8>>,
> ImageBuffer for T
{
    #[inline]
    fn width(&self) -> usize {
        self.width() as usize
    }
    #[inline]
    fn height(&self) -> usize {
        self.height() as usize
    }
    #[inline]
    #[expect(
        clippy::cast_possible_truncation,
        reason = "image coordinates are bounded by u32 dimensions in GenericImageView"
    )]
    fn get_pixel(&self, x: usize, y: usize) -> u8 {
        self.get_pixel(x as u32, y as u32).0[0]
    }
    #[inline]
    #[expect(
        clippy::cast_possible_truncation,
        reason = "image coordinates are bounded by u32 dimensions in GenericImage"
    )]
    fn set_pixel(&mut self, x: usize, y: usize, val: u8) {
        self.put_pixel(x as u32, y as u32, image::Luma::<u8>::from([val; 1]));
    }
}

// Basic buffer implementation
#[derive(Clone, Debug)]
pub struct BasicImageBuffer {
    w: usize,
    h: usize,
    pixels: Box<[u8]>,
}

impl ImageBuffer for BasicImageBuffer {
    #[inline]
    fn width(&self) -> usize {
        self.w
    }
    #[inline]
    fn height(&self) -> usize {
        self.h
    }
    #[inline]
    fn get_pixel(&self, x: usize, y: usize) -> u8 {
        self.pixels.get((y * self.w) + x).copied().unwrap_or(0)
    }
    #[inline]
    fn set_pixel(&mut self, x: usize, y: usize, val: u8) {
        if let Some(slot) = self.pixels.get_mut((y * self.w) + x) {
            *slot = val;
        }
    }
}

#[derive(Debug, Clone, Copy, Eq, PartialEq)]
pub struct Row {
    pub left: usize,
    pub right: usize,
    pub y: usize,
}

#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub enum PixelColor {
    White,
    Black,
    CapStone,
    Alignment,
    Tmp1,
    Discarded(u8),
}

#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub enum ColoredRegion {
    Unclaimed { color: PixelColor, src_x: usize, src_y: usize, pixel_count: usize },
    CapStone,
    Alignment,
    Tmp1,
}

impl From<u8> for PixelColor {
    fn from(x: u8) -> Self {
        match x {
            0 => PixelColor::White,
            1 => PixelColor::Black,
            2 => PixelColor::CapStone,
            3 => PixelColor::Alignment,
            4 => PixelColor::Tmp1,
            x => PixelColor::Discarded(x - 5),
        }
    }
}
impl From<PixelColor> for u8 {
    fn from(c: PixelColor) -> Self {
        match c {
            PixelColor::White => 0,
            PixelColor::Black => 1,
            PixelColor::CapStone => 2,
            PixelColor::Alignment => 3,
            PixelColor::Tmp1 => 4,
            PixelColor::Discarded(x) => x + 5,
        }
    }
}
impl PartialEq<u8> for PixelColor {
    fn eq(&self, other: &u8) -> bool {
        let rep: u8 = (*self).into();
        rep == *other
    }
}

impl<F: FnMut(Row)> AreaFiller for F {
    fn update(&mut self, row: Row) {
        self(row)
    }
}
struct AreaCounter(usize);
impl AreaFiller for AreaCounter {
    fn update(&mut self, row: Row) {
        self.0 += row.right - row.left + 1;
    }
}

// ============================================================================
// IMPLEMENTATION
// ============================================================================

impl<S> PreparedImage<S>
where
    S: ImageBuffer,
{
    /// Prepare image with default settings
    pub fn prepare(buf: S) -> Self {
        Self::prepare_with_config(buf, PreparationConfig::default())
    }

    pub fn prepare_with_config(mut buf: S, config: PreparationConfig) -> Self {
        let w = buf.width();
        let h = buf.height();

        if config.contrast_stretch {
            Self::apply_contrast_stretch(&mut buf);
        }

        let prepared = if config.use_wolf_jolion {
            crate::debug_log!(
                "Using Wolf-Jolion Thresholding (radius={}, k={:.2})",
                config.adaptive_block_radius,
                config.wolf_jolion_k
            );
            Self::prepare_wolf_jolion(buf, w, h, config.adaptive_block_radius, config.wolf_jolion_k)
        } else if config.use_hybrid_binarizer {
            crate::debug_log!("Using Hybrid Binarizer");
            Self::prepare_hybrid(buf)
        } else if config.use_adaptive {
            crate::debug_log!("Using Adaptive Thresholding");
            Self::prepare_adaptive_custom(
                buf,
                w,
                h,
                config.adaptive_block_radius,
                config.adaptive_threshold_delta,
            )
        } else {
            let threshold = compute_otsu_threshold(&buf);
            let final_thresh = (threshold as i16 + config.threshold_bias).clamp(0, 255) as u8;
            crate::debug_log!("Using Global Threshold: {}", final_thresh);

            let mut conf = vec![255u8; w.saturating_mul(h)];
            for y in 0..h {
                let row_off = y * w;
                for x in 0..w {
                    let p = buf.get_pixel(x, y);
                    let fill = if p < final_thresh { PixelColor::Black } else { PixelColor::White };
                    buf.set_pixel(x, y, fill.into());
                    if let Some(slot) = conf.get_mut(row_off + x) {
                        *slot = p.abs_diff(final_thresh);
                    }
                }
            }
            PreparedImage {
                buffer: buf,
                cache: LruCache::new(REGION_CACHE_CAP),
                confidence: Some(Arc::from(conf)),
                global_threshold: Some(final_thresh),
            }
        };

        if crate::debug::is_debug_enabled() {
            prepared.save_debug_bitmap("bitmap.png");
        }

        prepared
    }

    /// Helper to save the binary state to a file for debugging
    pub fn save_debug_bitmap(&self, path: &str) {
        let (Ok(w), Ok(h)) = (u32::try_from(self.width()), u32::try_from(self.height())) else {
            return;
        };
        let mut img = image::GrayImage::new(w, h);
        for y in 0..h {
            for x in 0..w {
                let val = match self.get_pixel_at(x as usize, y as usize) {
                    PixelColor::Black => 0,
                    _ => 255,
                };
                img.put_pixel(x, y, image::Luma([val]));
            }
        }
        let _ = img.save(path);
        crate::debug_log!("Saved debug bitmap to {}", path);
    }

    /// Converts an RGB image to GrayImage using specific channel weights
    pub fn from_rgb(img: &RgbImage, config: PreparationConfig) -> GrayImage {
        let (w, h) = img.dimensions();
        let mut gray = GrayImage::new(w, h);

        let r_w = config.rgb_bias[0];
        let g_w = config.rgb_bias[1];
        let b_w = config.rgb_bias[2];

        for (x, y, pixel) in img.enumerate_pixels() {
            let [r, g, b] = pixel.0;
            let luma =
                (f32::from(r) * r_w + f32::from(g) * g_w + f32::from(b) * b_w).clamp(0.0, 255.0);
            #[expect(
                clippy::cast_possible_truncation,
                reason = "luma is clamped to 0.0..=255.0 before converting to u8"
            )]
            let val = luma as u8;
            gray.put_pixel(x, y, image::Luma([val]));
        }
        gray
    }

    fn apply_contrast_stretch(buf: &mut S) {
        let w = buf.width();
        let h = buf.height();
        let mut min = 255u8;
        let mut max = 0u8;

        for y in 0..h {
            for x in 0..w {
                let p = buf.get_pixel(x, y);
                if p < min {
                    min = p;
                }
                if p > max {
                    max = p;
                }
            }
        }

        let range = max - min;
        // Only stretch if the image is low contrast (< 50 intensity levels diff)
        if range < 200 && range > 0 {
            crate::debug_log!("Low contrast detected ({}-{}), stretching...", min, max);
            for y in 0..h {
                for x in 0..w {
                    let p = buf.get_pixel(x, y);
                    let scaled = u8::try_from(u32::from(p - min) * 255 / u32::from(range))
                        .unwrap_or(u8::MAX);
                    buf.set_pixel(x, y, scaled);
                }
            }
        }
    }

    fn prepare_adaptive_custom(mut buf: S, w: usize, h: usize, radius: u32, delta: i32) -> Self {
        let (Ok(w_u32), Ok(h_u32)) = (u32::try_from(w), u32::try_from(h)) else {
            return PreparedImage {
                buffer: buf,
                cache: LruCache::new(REGION_CACHE_CAP),
                confidence: None,
                global_threshold: None,
            };
        };
        // 1. Convert S to GrayImage for imageproc and record integral sum for confidence
        let mut gray_img = image::GrayImage::new(w_u32, h_u32);
        let stride = w + 1;
        let mut int_sum = vec![0u64; stride.saturating_mul(h + 1)];
        for (y_u32, y) in (0u32..).zip(0..h) {
            let mut row_acc = 0u64;
            let row_cur = (y + 1) * stride;
            let row_prev = y * stride;
            for (x_u32, x) in (0u32..).zip(0..w) {
                let p = buf.get_pixel(x, y);
                gray_img.put_pixel(x_u32, y_u32, image::Luma([p]));
                row_acc += u64::from(p);
                let above = int_sum.get(row_prev + x + 1).copied().unwrap_or(0);
                if let Some(slot) = int_sum.get_mut(row_cur + x + 1) {
                    *slot = row_acc + above;
                }
            }
        }

        // 2. Run ImageProc Adaptive Threshold with configurable delta
        let binary_img = imageproc::contrast::adaptive_threshold(&gray_img, radius, delta);

        // 3. Map back to PreparedImage buffer S and record local threshold margin
        // rqrr convention: 1 = Black, 0 = White
        // imageproc binary convention: 0 = Black, 255 = White
        let rad = radius as usize;
        let mut conf = vec![255u8; w.saturating_mul(h)];
        for (y_u32, y) in (0u32..).zip(0..h) {
            let y0 = y.saturating_sub(rad);
            let y1 = cmp::min(y + rad + 1, h);
            let row_off = y * w;
            for (x_u32, x) in (0u32..).zip(0..w) {
                let x0 = x.saturating_sub(rad);
                let x1 = cmp::min(x + rad + 1, w);
                let area = ((x1 - x0) * (y1 - y0)).max(1) as u64;
                let s = rect_sum(&int_sum, stride, x0, y0, x1, y1);
                let local_mean = i32::try_from(s / area).unwrap_or(128);
                let local_thresh = u8::try_from((local_mean - delta).clamp(0, 255)).unwrap_or(128);
                let orig = gray_img.get_pixel(x_u32, y_u32).0[0];
                if let Some(slot) = conf.get_mut(row_off + x) {
                    *slot = orig.abs_diff(local_thresh);
                }

                let pixel = binary_img.get_pixel(x_u32, y_u32).0[0];
                let val = u8::from(pixel == 0);
                buf.set_pixel(x, y, val);
            }
        }

        PreparedImage {
            buffer: buf,
            cache: LruCache::new(REGION_CACHE_CAP),
            confidence: Some(Arc::from(conf)),
            global_threshold: None,
        }
    }

    /// Wolf-Jolion local binarization computed in O(W*H) via summed-area tables
    /// (`sum` and `sum_sq`), with a barcode-safe flat-region guard that falls back to
    /// Otsu when local standard deviation is near zero so large dark modules and dark
    /// backgrounds are never hollowed out.
    fn prepare_wolf_jolion(mut buf: S, w: usize, h: usize, radius: u32, k: f32) -> Self {
        let total = w.saturating_mul(h);
        if total == 0 {
            return PreparedImage {
                buffer: buf,
                cache: LruCache::new(REGION_CACHE_CAP),
                confidence: None,
                global_threshold: None,
            };
        }

        let otsu = f64::from(compute_otsu_threshold(&buf));
        let stride = w + 1;
        let table_len = stride.saturating_mul(h + 1);
        let mut int_sum = vec![0u64; table_len];
        let mut int_sq = vec![0u64; table_len];
        let mut luma = vec![0u8; total];
        let mut min_i = 255u8;

        for y in 0..h {
            let mut row_s = 0u64;
            let mut row_sq = 0u64;
            let cur = (y + 1) * stride;
            let prev = y * stride;
            let row_off = y * w;
            for x in 0..w {
                let p = buf.get_pixel(x, y);
                if p < min_i {
                    min_i = p;
                }
                if let Some(slot) = luma.get_mut(row_off + x) {
                    *slot = p;
                }
                let p64 = u64::from(p);
                row_s += p64;
                row_sq += p64 * p64;
                let above_s = int_sum.get(prev + x + 1).copied().unwrap_or(0);
                let above_sq = int_sq.get(prev + x + 1).copied().unwrap_or(0);
                if let Some(slot) = int_sum.get_mut(cur + x + 1) {
                    *slot = row_s + above_s;
                }
                if let Some(slot) = int_sq.get_mut(cur + x + 1) {
                    *slot = row_sq + above_sq;
                }
            }
        }

        let rad = (radius as usize).max(4);
        let mut max_std = 0.0f64;

        // Pass 1: find global maximum local standard deviation R = max(s(x, y))
        for y in 0..h {
            let y0 = y.saturating_sub(rad);
            let y1 = cmp::min(y + rad + 1, h);
            for x in 0..w {
                let x0 = x.saturating_sub(rad);
                let x1 = cmp::min(x + rad + 1, w);
                let area = ((x1 - x0) * (y1 - y0)).max(1) as f64;
                let s = rect_sum(&int_sum, stride, x0, y0, x1, y1) as f64;
                let sq = rect_sum(&int_sq, stride, x0, y0, x1, y1) as f64;
                let mean = s / area;
                let var = (sq / area - mean * mean).max(0.0);
                let std = var.sqrt();
                if std > max_std {
                    max_std = std;
                }
            }
        }

        let k_f = f64::from(k.clamp(0.05, 0.95));
        let min_f = f64::from(min_i);
        let flat_std_limit = max_std * 0.08;
        let inv_max_std = if max_std > f64::EPSILON { 1.0 / max_std } else { 0.0 };
        let mut conf = vec![255u8; total];

        // Pass 2: compute Wolf-Jolion threshold per pixel and binarize
        for y in 0..h {
            let y0 = y.saturating_sub(rad);
            let y1 = cmp::min(y + rad + 1, h);
            let row_off = y * w;
            for x in 0..w {
                let x0 = x.saturating_sub(rad);
                let x1 = cmp::min(x + rad + 1, w);
                let area = ((x1 - x0) * (y1 - y0)).max(1) as f64;
                let s = rect_sum(&int_sum, stride, x0, y0, x1, y1) as f64;
                let sq = rect_sum(&int_sq, stride, x0, y0, x1, y1) as f64;
                let mean = s / area;
                let var = (sq / area - mean * mean).max(0.0);
                let std = var.sqrt();

                let thresh = if std <= flat_std_limit || max_std <= f64::EPSILON {
                    otsu
                } else {
                    let r = std * inv_max_std;
                    ((1.0 - k_f) * mean + k_f * min_f + k_f * r * (mean - min_f)).clamp(0.0, 255.0)
                };

                let p = luma.get(row_off + x).copied().unwrap_or(0);
                let val = u8::from(f64::from(p) < thresh);
                buf.set_pixel(x, y, val);
                #[expect(
                    clippy::cast_possible_truncation,
                    reason = "thresh is clamped to 0.0..=255.0 before rounding to u8"
                )]
                let thresh_u8 = thresh.round() as u8;
                if let Some(slot) = conf.get_mut(row_off + x) {
                    *slot = p.abs_diff(thresh_u8);
                }
            }
        }

        PreparedImage {
            buffer: buf,
            cache: LruCache::new(REGION_CACHE_CAP),
            confidence: Some(Arc::from(conf)),
            global_threshold: None,
        }
    }

    /// Implementation of the Hybrid Binarizer from ZXing.
    /// This uses a local thresholding algorithm with 8x8 blocks and smoothing.
    fn prepare_hybrid(mut buf: S) -> Self {
        const BLOCK_SIZE: usize = 8;
        const MIN_DYNAMIC_RANGE: u32 = 24;

        // Window size in ZXing C++ is 40. The smoothing radius calculation there is
        // R = WINDOW_SIZE / BLOCK_SIZE / 2; -> 40 / 8 / 2 = 2.
        const SMOOTHING_RADIUS: usize = 2;

        let w = buf.width();
        let h = buf.height();

        // 1. Calculate Block Thresholds
        let sub_width = w.div_ceil(BLOCK_SIZE);
        let sub_height = h.div_ceil(BLOCK_SIZE);

        // We use i32 for thresholds to allow summing in smoothing step without overflow
        // and to match C++ logic where 0 indicates "no contrast".
        let mut thresholds = vec![0i32; sub_width * sub_height];

        for y in 0..sub_height {
            let y_offset = cmp::min(y * BLOCK_SIZE, h.saturating_sub(BLOCK_SIZE));
            let y_limit = cmp::min(y_offset + BLOCK_SIZE, h);

            for x in 0..sub_width {
                let x_offset = cmp::min(x * BLOCK_SIZE, w.saturating_sub(BLOCK_SIZE));
                let x_limit = cmp::min(x_offset + BLOCK_SIZE, w);

                let mut min = 255u8;
                let mut max = 0u8;

                for yy in y_offset..y_limit {
                    for xx in x_offset..x_limit {
                        let pixel = buf.get_pixel(xx, yy);
                        if pixel < min {
                            min = pixel;
                        }
                        if pixel > max {
                            max = pixel;
                        }
                    }
                }

                if let Some(slot) = thresholds.get_mut(y * sub_width + x) {
                    if u32::from(max).saturating_sub(u32::from(min)) > MIN_DYNAMIC_RANGE {
                        *slot = (i32::from(max) + i32::from(min)) / 2;
                    } else {
                        *slot = 0;
                    }
                }
            }
        }

        // 2. Smooth Thresholds
        // Apply gaussian-like smoothing filter over all non-zero thresholds and
        // fill any remaining gaps with nearest neighbor.
        let mut smoothed = vec![0i32; sub_width * sub_height];
        let max_left = sub_width.saturating_sub(SMOOTHING_RADIUS + 1);
        let max_top = sub_height.saturating_sub(SMOOTHING_RADIUS + 1);

        for y in 0..sub_height {
            let top = y.min(max_top).max(SMOOTHING_RADIUS.min(max_top));
            let y_start = top.saturating_sub(SMOOTHING_RADIUS);
            let y_end = cmp::min(top + SMOOTHING_RADIUS, sub_height.saturating_sub(1));

            for x in 0..sub_width {
                let left = x.min(max_left).max(SMOOTHING_RADIUS.min(max_left));
                let x_start = left.saturating_sub(SMOOTHING_RADIUS);
                let x_end = cmp::min(left + SMOOTHING_RADIUS, sub_width.saturating_sub(1));

                let mut sum = thresholds.get(y * sub_width + x).copied().unwrap_or(0) * 2;
                let mut n = if sum > 0 { 2 } else { 0 };

                for ny in y_start..=y_end {
                    for nx in x_start..=x_end {
                        let val = thresholds.get(ny * sub_width + nx).copied().unwrap_or(0);
                        sum += val;
                        if val > 0 {
                            n += 1;
                        }
                    }
                }

                if let Some(slot) = smoothed.get_mut(y * sub_width + x) {
                    *slot = if n > 0 { sum / n } else { 0 };
                }
            }
        }

        // Flood fill any remaining gaps of (very large) no-contrast regions
        // Ported from C++: backfill 0s with the previous valid value.
        let mut last_valid_idx: Option<usize> = None;

        for i in 0..smoothed.len() {
            let val = smoothed.get(i).copied().unwrap_or(0);
            if val > 0 {
                if let Some(last) = last_valid_idx
                    && last != i.saturating_sub(1)
                    && let Some(gap) = smoothed.get_mut((last + 1)..i)
                {
                    gap.fill(val);
                }
                last_valid_idx = Some(i);
            }
        }

        // Fill tail
        if let Some(last) = last_valid_idx
            && let Some(&fill_val) = smoothed.get(last)
            && let Some(tail) = smoothed.get_mut((last + 1)..)
        {
            tail.fill(fill_val);
        }

        // 3. Apply Thresholds to create Binary Image
        let mut conf = vec![255u8; w.saturating_mul(h)];
        for y in 0..sub_height {
            let y_offset = cmp::min(y * BLOCK_SIZE, h.saturating_sub(BLOCK_SIZE));
            let y_limit = cmp::min(y_offset + BLOCK_SIZE, h);

            for x in 0..sub_width {
                let x_offset = cmp::min(x * BLOCK_SIZE, w.saturating_sub(BLOCK_SIZE));
                let x_limit = cmp::min(x_offset + BLOCK_SIZE, w);

                let threshold = u8::try_from(
                    smoothed.get(y * sub_width + x).copied().unwrap_or(0).clamp(0, 255),
                )
                .unwrap_or(0);

                for yy in y_offset..y_limit {
                    let row_off = yy * w;
                    for xx in x_offset..x_limit {
                        let p = buf.get_pixel(xx, yy);
                        // rqrr convention: 1 = Black, 0 = White
                        let val = if p <= threshold { 1 } else { 0 };
                        buf.set_pixel(xx, yy, val);
                        if let Some(slot) = conf.get_mut(row_off + xx) {
                            *slot = p.abs_diff(threshold);
                        }
                    }
                }
            }
        }

        PreparedImage {
            buffer: buf,
            cache: LruCache::new(REGION_CACHE_CAP),
            confidence: Some(Arc::from(conf)),
            global_threshold: None,
        }
    }
}

#[inline]
fn rect_sum(table: &[u64], stride: usize, x0: usize, y0: usize, x1: usize, y1: usize) -> u64 {
    let br = table.get(y1 * stride + x1).copied().unwrap_or(0);
    let tr = table.get(y0 * stride + x1).copied().unwrap_or(0);
    let bl = table.get(y1 * stride + x0).copied().unwrap_or(0);
    let tl = table.get(y0 * stride + x0).copied().unwrap_or(0);
    br.saturating_add(tl).saturating_sub(tr.saturating_add(bl))
}
pub trait AreaFiller {
    fn update(&mut self, row: Row);
}

/// Run fast flood-fill rMQR detection (standard capstones + Copy 1 format info) on a
/// single binarized `PreparedImage`, without expensive bridged/Copy-2 scanning.
fn detect_rmqr_fast_on_image<S: ImageBuffer + Clone>(
    img: &PreparedImage<S>,
) -> Vec<(Point, crate::rmqr_grid::RmqrGridLocation)> {
    let mut best: Vec<(Point, crate::rmqr_grid::RmqrGridLocation)> = Vec::new();
    let mut clone = img.clone();
    let caps = crate::capstones_from_image(&mut clone);
    let patterns = crate::rmqr_detect::find_rmqr_patterns(&mut clone, &caps);
    let regions = crate::rmqr_detect::match_rmqr_patterns(&clone, &patterns);
    locate_best_rmqr_regions(img, &regions, &mut best);
    best
}

/// Run full rMQR finder detection (standard flood-fill capstones, Copy-2 sub-finder
/// format recovery when Copy 1 is damaged, plus bridged/scratched fallback when empty
/// or low-fitness) on a single binarized `PreparedImage`.
fn detect_rmqr_best_on_image<S: ImageBuffer + Clone>(
    img: &PreparedImage<S>,
) -> Vec<(Point, crate::rmqr_grid::RmqrGridLocation)> {
    let mut best: Vec<(Point, crate::rmqr_grid::RmqrGridLocation)> = Vec::new();
    let mut clone = img.clone();
    let caps = crate::capstones_from_image(&mut clone);
    let patterns = crate::rmqr_detect::find_rmqr_patterns(&mut clone, &caps);
    let regions = crate::rmqr_detect::match_rmqr_patterns(&clone, &patterns);
    locate_best_rmqr_regions(img, &regions, &mut best);

    if best.is_empty() && !patterns.is_empty() {
        let sub_regions = crate::rmqr_detect::match_rmqr_patterns_via_sub_finder(img, &patterns);
        locate_best_rmqr_regions(img, &sub_regions, &mut best);
    }

    if best.is_empty() || best.iter().any(|(_, loc)| loc.fitness_ratio < 0.83) {
        let bridged = crate::detect::find_bridged_capstones(img);
        if !bridged.is_empty() {
            let mut bridged_clone = img.clone();
            let b_pat = crate::rmqr_detect::find_rmqr_patterns(&mut bridged_clone, &bridged);
            let b_reg = crate::rmqr_detect::match_rmqr_patterns(&bridged_clone, &b_pat);
            locate_best_rmqr_regions(img, &b_reg, &mut best);

            if best.is_empty() {
                let b_sub_reg = crate::rmqr_detect::match_rmqr_patterns_via_sub_finder(img, &b_pat);
                locate_best_rmqr_regions(img, &b_sub_reg, &mut best);
            }
        }
    }
    best
}

/// Fast integer 3x3 Gaussian blur (`[1,2,1; 2,4,2; 1,2,1] / 16`) with edge clamping.
/// Reduces per-pixel Gaussian sensor noise by ~2.7x while preserving module edges.
fn gaussian_blur_3x3(src: &[u8], w: usize, h: usize) -> Vec<u8> {
    if w == 0 || h == 0 {
        return Vec::new();
    }
    let mut out = vec![0u8; w.saturating_mul(h)];
    let px = |x: usize, y: usize| -> u32 {
        u32::from(src.get(y.saturating_mul(w).saturating_add(x)).copied().unwrap_or(0))
    };
    let max_x = w - 1;
    let max_y = h - 1;
    for y in 0..h {
        let ym = y.saturating_sub(1);
        let yp = (y + 1).min(max_y);
        let row_off = y * w;
        for x in 0..w {
            let xm = x.saturating_sub(1);
            let xp = (x + 1).min(max_x);
            let sum = px(xm, ym)
                + 2 * px(x, ym)
                + px(xp, ym)
                + 2 * px(xm, y)
                + 4 * px(x, y)
                + 2 * px(xp, y)
                + px(xm, yp)
                + 2 * px(x, yp)
                + px(xp, yp);
            let blurred = u8::try_from((sum + 8) >> 4).unwrap_or(255);
            if let Some(slot) = out.get_mut(row_off + x) {
                *slot = blurred;
            }
        }
    }
    out
}

fn locate_best_rmqr_regions<S: ImageBuffer>(
    img: &PreparedImage<S>,
    region_list: &[crate::rmqr_detect::RmqrRegion],
    best_per_finder: &mut Vec<(Point, crate::rmqr_grid::RmqrGridLocation)>,
) {
    for (i, region) in region_list.iter().enumerate() {
        let finder_center = region.main_finder.center;

        // If this physical finder already produced a high-confidence grid (>= 85%),
        // skip lower-priority alternative rotations for the same finder.
        if best_per_finder.iter().any(|(fc, loc)| {
            (fc.x - finder_center.x).abs() + (fc.y - finder_center.y).abs() < 10
                && loc.fitness_ratio >= 0.85
        }) {
            crate::debug_log!(
                "[rMQR-DEBUG] Skipping secondary region {} ({}x{}): finder already matched",
                i,
                region.width,
                region.height
            );
            continue;
        }

        crate::debug_log!(
            "[rMQR-DEBUG] Processing region {}: {}x{}",
            i,
            region.width,
            region.height
        );

        if let Some(grid_location) = crate::rmqr_grid::RmqrGridLocation::from_region(img, region) {
            crate::debug_log!(
                "[rMQR-DEBUG] Grid location {} created successfully (fitness={:.1}%)",
                i,
                grid_location.fitness_ratio * 100.0
            );

            if let Some((_, existing)) = best_per_finder.iter_mut().find(|(fc, _)| {
                (fc.x - finder_center.x).abs() + (fc.y - finder_center.y).abs() < 10
            }) {
                if grid_location.fitness_ratio > existing.fitness_ratio {
                    *existing = grid_location;
                }
            } else {
                best_per_finder.push((finder_center, grid_location));
            }
        } else {
            crate::debug_log!("[rMQR-DEBUG] Failed to create grid location for region {}", i);
        }
    }
}

/// Compute Otsu's threshold for optimal binarization
///
/// Otsu's method finds the threshold that minimizes the intra-class variance
/// (or equivalently, maximizes the inter-class variance) between black and white pixels.
/// This works well for bimodal histograms like QR codes.
fn compute_otsu_threshold<S: ImageBuffer>(buf: &S) -> u8 {
    let w = buf.width();
    let h = buf.height();
    let total_pixels = w * h;

    if total_pixels == 0 {
        return 128;
    }

    // Build histogram
    let mut histogram = [0u32; 256];
    for y in 0..h {
        for x in 0..w {
            let pixel = usize::from(buf.get_pixel(x, y));
            if let Some(bin) = histogram.get_mut(pixel) {
                *bin += 1;
            }
        }
    }

    // Compute total sum of all pixel values
    let mut sum_total: f64 = 0.0;
    for (i, &count) in histogram.iter().enumerate() {
        sum_total += (i as f64) * (count as f64);
    }

    let mut sum_background: f64 = 0.0;
    let mut weight_background: f64 = 0.0;
    let mut max_variance: f64 = 0.0;
    let mut best_threshold: u8 = 0;

    let total_pixels_f = total_pixels as f64;

    for (threshold, &count) in (0u8..=255).zip(histogram.iter()) {
        weight_background += count as f64;
        if weight_background == 0.0 {
            continue;
        }

        let weight_foreground = total_pixels_f - weight_background;
        if weight_foreground == 0.0 {
            break;
        }

        sum_background += f64::from(threshold) * f64::from(count);

        let mean_background = sum_background / weight_background;
        let mean_foreground = (sum_total - sum_background) / weight_foreground;

        // Calculate between-class variance
        let variance =
            weight_background * weight_foreground * (mean_background - mean_foreground).powi(2);

        if variance > max_variance {
            max_variance = variance;
            best_threshold = threshold;
        }
    }

    best_threshold
}

impl<S> PreparedImage<S>
where
    S: ImageBuffer,
{
    /// Group [CapStones](struct.CapStone.html) into [Grids](struct.Grid.html)
    /// that are likely QR codes
    ///
    /// Return a vector of Grids
    pub fn detect_grids(&mut self) -> Vec<crate::Grid<crate::identify::grid::RefGridImage<'_, S>>>
    where
        S: Clone,
    {
        crate::debug_log!("=== Starting grid detection ===");
        crate::debug::log_image_stats(self);

        let mut res = Vec::new();
        let stones = crate::capstones_from_image(self);
        crate::debug_log!("Found {} capstones in image", stones.len());

        let groups = self.find_groupings(stones);
        crate::debug_log!("Found {} capstone groups", groups.len());

        let locations: Vec<_> = groups
            .into_iter()
            .filter_map(|v| crate::SkewedGridLocation::from_group(self, v))
            .collect();
        crate::debug_log!("Converted to {} grid locations", locations.len());

        for (i, grid_location) in locations.into_iter().enumerate() {
            crate::debug_log!("Processing grid location {}: size={}", i, grid_location.grid_size);

            let bounds = [
                grid_location.c.map(0.0, 0.0),
                grid_location.c.map(grid_location.grid_size as f64 + 1.0, 0.0),
                grid_location.c.map(
                    grid_location.grid_size as f64 + 1.0,
                    grid_location.grid_size as f64 + 1.0,
                ),
                grid_location.c.map(0.0, grid_location.grid_size as f64 + 1.0),
            ];

            crate::debug_log!("Grid {} bounds:", i);
            crate::debug_log!("  Top-left: ({}, {})", bounds[0].x, bounds[0].y);
            crate::debug_log!("  Top-right: ({}, {})", bounds[1].x, bounds[1].y);
            crate::debug_log!("  Bottom-right: ({}, {})", bounds[2].x, bounds[2].y);
            crate::debug_log!("  Bottom-left: ({}, {})", bounds[3].x, bounds[3].y);

            let grid = grid_location.into_grid_image(self);
            res.push(crate::Grid { grid, bounds });
        }

        crate::debug_log!("Returning {} detected grids", res.len());
        res
    }

    /// Detect rMQR (Rectangular Micro QR) codes in the image
    ///
    /// Returns a vector of detected rMQR grids that can be decoded.
    ///
    /// ## Example
    ///
    /// ```rust,ignore
    /// let mut img = rqrr::PreparedImage::prepare(image);
    ///
    /// // Detect and decode rMQR codes
    /// for grid in img.detect_rmqr_grids() {
    ///     if let Ok((meta, content)) = grid.decode() {
    ///         println!("rMQR R{}x{}: {}", meta.version.height, meta.version.width, content);
    ///     }
    /// }
    /// ```
    ///
    /// ## Detecting Both QR and rMQR
    ///
    /// To detect both types, call each method separately and decode immediately:
    ///
    /// ```rust,ignore
    /// let mut img = rqrr::PreparedImage::prepare(image);
    ///
    /// // Detect and decode QR codes first
    /// let qr_results: Vec<_> = img.detect_grids()
    ///     .iter()
    ///     .filter_map(|g| g.decode().ok())
    ///     .collect();
    ///
    /// // Then detect and decode rMQR codes
    /// let rmqr_results: Vec<_> = img.detect_rmqr_grids()
    ///     .iter()
    ///     .filter_map(|g| g.decode().ok())
    ///     .collect();
    /// ```
    pub fn detect_rmqr_grids(
        &mut self,
    ) -> Vec<crate::RmqrGrid<crate::rmqr_grid::RmqrRefGridImage<'_, S>>>
    where
        S: Clone,
    {
        crate::debug_log!("[rMQR-DEBUG] === Starting rMQR detection ===");
        crate::debug::log_image_stats(self);

        let mut res = Vec::new();

        // Use a clone for capstone detection to avoid marking pixels in the original image
        // This allows detect_grids() to work correctly if called before or after this method
        let mut img_clone = self.clone();

        // First, detect capstones (7x7 finder patterns) - these are potential rMQR main finders
        let capstones = crate::capstones_from_image(&mut img_clone);
        crate::debug_log!(
            "[rMQR-DEBUG] Found {} capstones (potential main finders)",
            capstones.len()
        );

        // Find rMQR finder patterns (main finders from capstones + sub-finders)
        let patterns = crate::rmqr_detect::find_rmqr_patterns(&mut img_clone, &capstones);
        crate::debug_log!("[rMQR-DEBUG] Found {} total rMQR patterns", patterns.len());

        // Match patterns into complete rMQR regions
        let regions = crate::rmqr_detect::match_rmqr_patterns(&img_clone, &patterns);
        crate::debug_log!("[rMQR-DEBUG] Matched {} rMQR regions", regions.len());

        // Log detection results
        crate::rmqr_detect::log_rmqr_detection(&patterns, &regions);

        // Convert regions to grid locations, keeping at most one best-fitting grid per
        // physical 7x7 main finder so spurious 90-degree BCH ghost orientations cannot
        // emit phantom DataEcc candidates alongside a valid symbol.
        let mut best_per_finder: Vec<(Point, crate::rmqr_grid::RmqrGridLocation)> = Vec::new();
        locate_best_rmqr_regions(self, &regions, &mut best_per_finder);

        let low_fitness = |list: &[(Point, crate::rmqr_grid::RmqrGridLocation)]| -> bool {
            list.is_empty() || list.iter().any(|(_, loc)| loc.fitness_ratio < 0.83)
        };

        // Cost-ordered fallback cascade when default Otsu + flood-fill + Copy-1 finds no
        // grid or only a low-fitness grid (< 83%):
        //   1. Fast local Wolf-Jolion (flood-fill + Copy-1 only) — handles glare/shading
        //      on wide images in ~15ms without touching bridged/Copy-2 scanning.
        //   2. Copy-2 & bridged finder recovery on Otsu (for scratched/bridged finders
        //      under clean global contrast).
        //   3. Full Wolf-Jolion (with Copy-2 + bridged) and 3x3 Gaussian-denoised Otsu +
        //      Wolf-Jolion (for low-contrast noisy/scratched captures).
        if low_fitness(&best_per_finder) {
            let w = self.width();
            let h = self.height();
            let reconstructed_gray = if let (Some(thresh), Some(conf)) =
                (self.global_threshold, self.confidence.clone())
            {
                let mut pixels = vec![0u8; w.saturating_mul(h)];
                for y in 0..h {
                    let row_off = y * w;
                    for x in 0..w {
                        let is_black = self.buffer.get_pixel(x, y) != 0;
                        let c = conf.get(row_off + x).copied().unwrap_or(0);
                        let luma = if is_black {
                            thresh.saturating_sub(c)
                        } else {
                            thresh.saturating_add(c)
                        };
                        if let Some(slot) = pixels.get_mut(row_off + x) {
                            *slot = luma;
                        }
                    }
                }
                Some(pixels)
            } else {
                None
            };

            let mut adopted_img: Option<PreparedImage<BasicImageBuffer>> = None;
            let try_adopt =
                |label: &str,
                 cand_img: PreparedImage<BasicImageBuffer>,
                 cand_best: Vec<(Point, crate::rmqr_grid::RmqrGridLocation)>,
                 best_per_finder: &mut Vec<(Point, crate::rmqr_grid::RmqrGridLocation)>,
                 adopted_img: &mut Option<PreparedImage<BasicImageBuffer>>| {
                    let cur_min = best_per_finder
                        .iter()
                        .map(|(_, loc)| loc.fitness_ratio)
                        .fold(f64::INFINITY, f64::min);
                    let cand_min = cand_best
                        .iter()
                        .map(|(_, loc)| loc.fitness_ratio)
                        .fold(f64::INFINITY, f64::min);
                    let adopt = !cand_best.is_empty()
                        && (best_per_finder.is_empty()
                            || cand_best.len() > best_per_finder.len()
                            || (cand_best.len() == best_per_finder.len()
                                && cand_min > cur_min + 0.04));
                    if adopt {
                        crate::debug_log!(
                            "[rMQR-DEBUG] {} fallback adopted {} rMQR grids (min fitness {:.1}% -> {:.1}%)",
                            label,
                            cand_best.len(),
                            if cur_min.is_finite() { cur_min * 100.0 } else { 0.0 },
                            cand_min * 100.0
                        );
                        *best_per_finder = cand_best;
                        *adopted_img = Some(cand_img);
                    }
                };

            // Stage 1: Fast local Wolf-Jolion (flood-fill + Copy-1 only)
            let wj_img = reconstructed_gray.as_ref().map(|pixels| {
                let raw_buf = BasicImageBuffer { w, h, pixels: pixels.clone().into_boxed_slice() };
                PreparedImage::prepare_wolf_jolion(raw_buf, w, h, 50, 0.5)
            });
            if let Some(ref wj) = wj_img {
                let wj_fast = detect_rmqr_fast_on_image(wj);
                try_adopt(
                    "Wolf-Jolion",
                    wj.clone(),
                    wj_fast,
                    &mut best_per_finder,
                    &mut adopted_img,
                );
            }

            // Stage 2: Copy-2 and bridged finder recovery on Otsu
            if low_fitness(&best_per_finder) {
                let mut otsu_best = best_per_finder.clone();
                if otsu_best.is_empty() && !patterns.is_empty() {
                    let sub_regions =
                        crate::rmqr_detect::match_rmqr_patterns_via_sub_finder(self, &patterns);
                    locate_best_rmqr_regions(self, &sub_regions, &mut otsu_best);
                }
                if low_fitness(&otsu_best) {
                    let bridged_caps = crate::detect::find_bridged_capstones(self);
                    if !bridged_caps.is_empty() {
                        crate::debug_log!(
                            "[rMQR-DEBUG] Bridged fallback found {} capstones",
                            bridged_caps.len()
                        );
                        let mut bridged_clone = self.clone();
                        let bridged_patterns = crate::rmqr_detect::find_rmqr_patterns(
                            &mut bridged_clone,
                            &bridged_caps,
                        );
                        let bridged_regions = crate::rmqr_detect::match_rmqr_patterns(
                            &bridged_clone,
                            &bridged_patterns,
                        );
                        crate::debug_log!(
                            "[rMQR-DEBUG] Bridged fallback matched {} rMQR regions",
                            bridged_regions.len()
                        );
                        locate_best_rmqr_regions(self, &bridged_regions, &mut otsu_best);

                        if otsu_best.is_empty() {
                            let b_sub_regions =
                                crate::rmqr_detect::match_rmqr_patterns_via_sub_finder(
                                    self,
                                    &bridged_patterns,
                                );
                            locate_best_rmqr_regions(self, &b_sub_regions, &mut otsu_best);
                        }
                    }
                }
                let cur_min = best_per_finder
                    .iter()
                    .map(|(_, loc)| loc.fitness_ratio)
                    .fold(f64::INFINITY, f64::min);
                let otsu_min = otsu_best
                    .iter()
                    .map(|(_, loc)| loc.fitness_ratio)
                    .fold(f64::INFINITY, f64::min);
                let adopt_otsu = !otsu_best.is_empty()
                    && (best_per_finder.is_empty()
                        || otsu_best.len() > best_per_finder.len()
                        || (otsu_best.len() == best_per_finder.len() && otsu_min > cur_min + 0.04));
                if adopt_otsu {
                    best_per_finder = otsu_best;
                    adopted_img = None;
                }
            }

            // Stage 3: Full bridged/Copy-2 on Wolf-Jolion + 3x3 Gaussian-denoised Otsu & Wolf-Jolion
            if low_fitness(&best_per_finder) {
                if let Some(wj) = wj_img {
                    let wj_full = detect_rmqr_best_on_image(&wj);
                    try_adopt(
                        "Wolf-Jolion-Full",
                        wj,
                        wj_full,
                        &mut best_per_finder,
                        &mut adopted_img,
                    );
                }

                if low_fitness(&best_per_finder)
                    && let Some(pixels) = reconstructed_gray
                {
                    let smoothed = gaussian_blur_3x3(&pixels, w, h);
                    let smooth_otsu_buf =
                        BasicImageBuffer { w, h, pixels: smoothed.clone().into_boxed_slice() };
                    let smooth_otsu = PreparedImage::prepare(smooth_otsu_buf);
                    let smooth_otsu_best = detect_rmqr_best_on_image(&smooth_otsu);
                    try_adopt(
                        "Denoised-Otsu",
                        smooth_otsu,
                        smooth_otsu_best,
                        &mut best_per_finder,
                        &mut adopted_img,
                    );

                    if low_fitness(&best_per_finder) {
                        let smooth_wj_buf =
                            BasicImageBuffer { w, h, pixels: smoothed.into_boxed_slice() };
                        let smooth_wj =
                            PreparedImage::prepare_wolf_jolion(smooth_wj_buf, w, h, 40, 0.45);
                        let smooth_wj_best = detect_rmqr_best_on_image(&smooth_wj);
                        try_adopt(
                            "Denoised-Wolf-Jolion",
                            smooth_wj,
                            smooth_wj_best,
                            &mut best_per_finder,
                            &mut adopted_img,
                        );
                    }
                }
            }

            if let Some(best_img) = adopted_img {
                for y in 0..h {
                    for x in 0..w {
                        self.buffer.set_pixel(x, y, best_img.buffer.get_pixel(x, y));
                    }
                }
                self.cache.clear();
                self.confidence = best_img.confidence;
                self.global_threshold = best_img.global_threshold;
            }
        }

        for (i, (_, grid_location)) in best_per_finder.into_iter().enumerate() {
            let bounds = grid_location.corners;

            crate::debug_log!("[rMQR-DEBUG] Grid {} bounds:", i);
            crate::debug_log!("  Top-left: ({}, {})", bounds[0].x, bounds[0].y);
            crate::debug_log!("  Top-right: ({}, {})", bounds[1].x, bounds[1].y);
            crate::debug_log!("  Bottom-right: ({}, {})", bounds[2].x, bounds[2].y);
            crate::debug_log!("  Bottom-left: ({}, {})", bounds[3].x, bounds[3].y);

            let grid = grid_location.into_grid_image(self);
            res.push(crate::RmqrGrid { grid, bounds });
        }

        crate::debug_log!("[rMQR-DEBUG] Returning {} detected rMQR grids", res.len());
        res
    }

    /// Find CapStones that form a grid
    ///
    /// By trying to match up the relative perspective of 3
    /// [CapStones](struct.CapStone.html) along with other criteria we can find the
    /// CapStones that corner the same QR code.
    fn find_groupings(&mut self, capstones: Vec<crate::CapStone>) -> Vec<CapStoneGroup>
    where
        S: Clone,
    {
        crate::debug_log!("=== Finding capstone groupings ===");
        crate::debug::log_capstones(&capstones);

        let mut used_capstones = Vec::new();
        let mut groups = Vec::new();
        for idx in 0..capstones.len() {
            if used_capstones.contains(&idx) {
                crate::debug_log!("Skipping capstone {} (already used)", idx);
                continue;
            }
            crate::debug_log!("Processing capstone {} as potential center (B)", idx);

            let pairs = crate::identify::find_and_rank_possible_neighbors(&capstones, idx);
            crate::debug_log!("Found {} potential neighbor pairs", pairs.len());

            for pair in pairs {
                if used_capstones.contains(&pair.0) || used_capstones.contains(&pair.1) {
                    crate::debug_log!(
                        "  Skipping pair ({}, {}) - contains used capstone",
                        pair.0,
                        pair.1
                    );
                    continue;
                }

                let (Some(c0), Some(c1), Some(c2)) =
                    (capstones.get(pair.0), capstones.get(idx), capstones.get(pair.1))
                else {
                    continue;
                };
                let group_under_test = CapStoneGroup(c0.clone(), c1.clone(), c2.clone());

                crate::debug::log_capstone_group(&group_under_test, idx, pair);

                // Confirm that this group has the other requirements of a QR code.
                // A copy of the input image is used to not contaminate the
                // original on an incorrect set of CapStones
                let mut image_copy = self.clone();
                if crate::SkewedGridLocation::from_group(&mut image_copy, group_under_test.clone())
                    .is_none()
                {
                    crate::debug_log!(
                        "  Group ({}, {}, {}) REJECTED - failed grid location",
                        pair.0,
                        idx,
                        pair.1
                    );
                    continue;
                }
                // This is a viable set, save this grouping
                crate::debug_log!("  Group ({}, {}, {}) ACCEPTED!", pair.0, idx, pair.1);
                groups.push(group_under_test);
                used_capstones.push(pair.0);
                used_capstones.push(idx);
                used_capstones.push(pair.1);
            }
        }

        crate::debug_log!("Found {} valid QR code groupings", groups.len());
        groups
    }

    pub fn without_preparation(buf: S) -> Self {
        for y in 0..buf.height() {
            for x in 0..buf.width() {
                assert!(buf.get_pixel(x, y) < 2);
            }
        }

        PreparedImage {
            buffer: buf,
            cache: LruCache::new(REGION_CACHE_CAP),
            confidence: None,
            global_threshold: None,
        }
    }

    /// Return the binarization confidence margin (`|luma - threshold|` in `0..=255`) for `(x, y)`.
    /// Returns `255` when no grayscale confidence map was captured (e.g. pure binary bitmaps).
    #[inline]
    pub(crate) fn get_pixel_confidence(&self, x: usize, y: usize) -> u8 {
        self.confidence
            .as_ref()
            .and_then(|c| c.get(y.saturating_mul(self.width()).saturating_add(x)))
            .copied()
            .unwrap_or(255)
    }

    /// Return the width of the image
    pub fn width(&self) -> usize {
        self.buffer.width()
    }

    /// Return the height of the image
    pub fn height(&self) -> usize {
        self.buffer.height()
    }

    #[inline]
    pub(crate) fn get_region(&mut self, (x, y): (usize, usize)) -> ColoredRegion {
        let pixel = self.buffer.get_pixel(x, y);

        // Fast path for most common cases
        match pixel {
            0 => {
                debug_assert!(false, "Tried to color white patch");
                ColoredRegion::Tmp1
            }
            1 => {
                // Black pixel - need to flood fill and cache
                let cache_fill = self.cache.len();
                let reg_idx = if cache_fill == self.cache.cap().get() {
                    if let Some((c, reg)) = self.cache.pop_lru() {
                        if let ColoredRegion::Unclaimed { src_x, src_y, color, .. } = reg {
                            let _ = self.flood_fill(
                                src_x,
                                src_y,
                                color.into(),
                                PixelColor::Black.into(),
                                |_| (),
                            );
                        }
                        c
                    } else {
                        0
                    }
                } else {
                    u8::try_from(cache_fill).unwrap_or(0)
                };
                let next_reg_color = PixelColor::Discarded(reg_idx);
                let counter = self.repaint_and_apply((x, y), next_reg_color, AreaCounter(0));
                let new_reg = ColoredRegion::Unclaimed {
                    color: next_reg_color,
                    src_x: x,
                    src_y: y,
                    pixel_count: counter.0,
                };
                self.cache.put(reg_idx, new_reg);
                new_reg
            }
            2 => ColoredRegion::CapStone,
            3 => ColoredRegion::Alignment,
            4 => ColoredRegion::Tmp1,
            r => {
                // Discarded - lookup in cache
                let reg_idx = r - 5;
                self.cache.get(&reg_idx).copied().unwrap_or(ColoredRegion::Tmp1)
            }
        }
    }

    pub(crate) fn repaint_and_apply<F>(
        &mut self,
        (x, y): (usize, usize),
        target_color: PixelColor,
        fill: F,
    ) -> F
    where
        F: AreaFiller,
    {
        let src = self.buffer.get_pixel(x, y);
        if PixelColor::White == src || target_color == src {
            debug_assert!(false, "Cannot repaint with white or same color");
            return fill;
        }

        self.flood_fill(x, y, src, target_color.into(), fill)
    }

    #[inline]
    pub fn get_pixel_at_point(&self, p: Point) -> PixelColor {
        let x = usize::try_from(p.x).unwrap_or(0).min(self.width().saturating_sub(1));
        let y = usize::try_from(p.y).unwrap_or(0).min(self.height().saturating_sub(1));
        self.buffer.get_pixel(x, y).into()
    }

    /// Returns the raw pixel byte (0=White, 1=Black, etc.)
    /// bypassing the PixelColor enum conversion overhead.
    #[inline(always)]
    pub fn get_pixel_byte(&self, x: usize, y: usize) -> u8 {
        self.buffer.get_pixel(x, y)
    }

    #[inline(always)]
    pub fn get_pixel_at(&self, x: usize, y: usize) -> PixelColor {
        self.buffer.get_pixel(x, y).into()
    }

    #[cfg(feature = "img")]
    pub fn write_state_to(&self, p: &str) {
        let (Ok(w), Ok(h)) = (u32::try_from(self.width()), u32::try_from(self.height())) else {
            return;
        };
        let mut dyn_img = image::RgbImage::new(w, h);
        const COLORS: [[u8; 3]; 8] = [
            [255, 0, 0],
            [0, 255, 0],
            [0, 0, 255],
            [255, 255, 0],
            [255, 0, 255],
            [0, 255, 255],
            [128, 128, 128],
            [128, 0, 128],
        ];
        for (y_u32, y) in (0u32..).zip(0..self.height()) {
            for (x_u32, x) in (0u32..).zip(0..self.width()) {
                let px = self.buffer.get_pixel(x, y);
                dyn_img.get_pixel_mut(x_u32, y_u32).0 = if px == 0 {
                    [255, 255, 255]
                } else if px == 1 {
                    [0, 0, 0]
                } else {
                    let i = usize::from((px - 2) % 8);
                    COLORS.get(i).copied().unwrap_or([0, 0, 0])
                }
            }
        }
        let _ = dyn_img.save(p);
    }

    fn flood_fill<F>(&mut self, x: usize, y: usize, from: u8, to: u8, mut fill: F) -> F
    where
        F: AreaFiller,
    {
        assert_ne!(from, to);
        let w = self.width();
        let mut queue = Vec::new();
        queue.push((x, y));

        while let Some((x, y)) = queue.pop() {
            // Bail early in case there is nothing to fill
            if self.buffer.get_pixel(x, y) == to || self.buffer.get_pixel(x, y) != from {
                continue;
            }

            let mut left = x;
            let mut right = x;

            while left > 0 && self.buffer.get_pixel(left - 1, y) == from {
                left -= 1;
            }
            while right < w - 1 && self.buffer.get_pixel(right + 1, y) == from {
                right += 1
            }

            /* Fill the extent */
            for idx in left..=right {
                self.buffer.set_pixel(idx, y, to);
            }

            fill.update(Row { left, right, y });

            /* Seed new flood-fills */
            if y > 0 {
                let mut seeded_previous = false;
                for x in left..=right {
                    let p = self.buffer.get_pixel(x, y - 1);
                    if p == from {
                        if !seeded_previous {
                            queue.push((x, y - 1));
                        }
                        seeded_previous = true;
                    } else {
                        seeded_previous = false;
                    }
                }
            }
            if y < self.height() - 1 {
                let mut seeded_previous = false;
                for x in left..=right {
                    let p = self.buffer.get_pixel(x, y + 1);
                    if p == from {
                        if !seeded_previous {
                            queue.push((x, y + 1));
                        }
                        seeded_previous = true;
                    } else {
                        seeded_previous = false;
                    }
                }
            }
        }
        fill
    }
}

impl PreparedImage<BasicImageBuffer> {
    /// Given a function with binary output, generate a searchable image
    ///
    /// If the given function returns `true` the matching pixel will be 'black'.
    pub fn prepare_from_bitmap<F>(w: usize, h: usize, mut fill: F) -> Self
    where
        F: FnMut(usize, usize) -> bool,
    {
        let Some(capacity) = w.checked_mul(h) else {
            return PreparedImage::without_preparation(BasicImageBuffer {
                w: 0,
                h: 0,
                pixels: Box::new([]),
            });
        };
        let mut pixels = Vec::with_capacity(capacity);

        for y in 0..h {
            for x in 0..w {
                let col = if fill(x, y) { PixelColor::Black } else { PixelColor::White };
                pixels.push(col.into())
            }
        }
        let pixels = pixels.into_boxed_slice();
        let buffer = BasicImageBuffer { w, h, pixels };
        PreparedImage::without_preparation(buffer)
    }

    /// Given a byte valued function, generate a searchable image
    ///
    /// The values returned by the function are interpreted as luminance. i.e. a
    /// value of 0 is black, 255 is white.
    pub fn prepare_from_greyscale<F>(w: usize, h: usize, mut fill: F) -> Self
    where
        F: FnMut(usize, usize) -> u8,
    {
        let Some(capacity) = w.checked_mul(h) else {
            return PreparedImage::without_preparation(BasicImageBuffer {
                w: 0,
                h: 0,
                pixels: Box::new([]),
            });
        };
        let mut data = Vec::with_capacity(capacity);
        for y in 0..h {
            for x in 0..w {
                data.push(fill(x, y));
            }
        }
        let pixels = data.into_boxed_slice();
        let buffer = BasicImageBuffer { w, h, pixels };
        PreparedImage::prepare(buffer)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn img_from_array(array: [[u8; 3]; 3]) -> PreparedImage<BasicImageBuffer> {
        let mut pixels = Vec::new();
        for col in array.iter() {
            for item in col.iter() {
                if *item == 0 { pixels.push(0) } else { pixels.push(1) }
            }
        }
        let buffer = BasicImageBuffer { w: 3, h: 3, pixels: pixels.into_boxed_slice() };

        PreparedImage {
            buffer,
            cache: LruCache::new(REGION_CACHE_CAP),
            confidence: None,
            global_threshold: None,
        }
    }

    #[test]
    fn test_flood_fill_full() {
        let mut test_full = img_from_array([[1, 1, 1], [1, 1, 1], [1, 1, 1]]);

        test_full.flood_fill(0, 0, 1, 2, &mut |_| ());

        for x in 0..3 {
            for y in 0..3 {
                assert_eq!(test_full.get_pixel_at(x, y), 2);
            }
        }
    }

    #[test]
    fn test_flood_fill_single() {
        let mut test_single = img_from_array([[1, 0, 1], [0, 1, 0], [1, 0, 1]]);

        test_single.flood_fill(1, 1, 1, 2, &mut |_| ());

        for x in 0..3 {
            for y in 0..3 {
                if x == 1 && y == 1 {
                    assert_eq!(test_single.get_pixel_at(x, y), 2);
                } else {
                    let col = if (x + y) % 2 == 0 { 1 } else { 0 };
                    assert_eq!(test_single.get_pixel_at(x, y), col);
                }
            }
        }
    }

    #[test]
    fn test_flood_fill_ring() {
        let mut test_ring = img_from_array([[1, 1, 1], [1, 0, 1], [1, 1, 1]]);

        test_ring.flood_fill(0, 0, 1, 2, &mut |_| ());

        for x in 0..3 {
            for y in 0..3 {
                if x == 1 && y == 1 {
                    assert_eq!(test_ring.get_pixel_at(x, y), 0);
                } else {
                    assert_eq!(test_ring.get_pixel_at(x, y), 2);
                }
            }
        }
    }

    #[test]
    fn test_flood_fill_u() {
        let mut test_u = img_from_array([[1, 0, 1], [1, 0, 1], [1, 1, 1]]);

        test_u.flood_fill(0, 0, 1, 2, &mut |_| ());

        for x in 0..3 {
            for y in 0..3 {
                if x == 1 && (y == 0 || y == 1) {
                    assert_eq!(test_u.get_pixel_at(x, y), 0);
                } else {
                    assert_eq!(test_u.get_pixel_at(x, y), 2);
                }
            }
        }
    }

    #[test]
    fn test_flood_fill_empty() {
        let mut test_empty = img_from_array([[0, 0, 0], [0, 0, 0], [0, 0, 0]]);

        test_empty.flood_fill(1, 1, 1, 2, &mut |_| ());

        for x in 0..3 {
            for y in 0..3 {
                assert_eq!(test_empty.get_pixel_at(x, y), 0)
            }
        }
    }

    #[test]
    fn test_get_region() {
        let mut test_u = img_from_array([[1, 0, 1], [1, 0, 1], [1, 1, 1]]);

        let reg = test_u.get_region((0, 0));
        assert!(
            matches!(reg, ColoredRegion::Unclaimed { .. }),
            "Expected Region::Unclaimed, got {:?}",
            reg
        );
        let ColoredRegion::Unclaimed { color, src_x, src_y, pixel_count } = reg else {
            return;
        };
        assert_eq!(0, src_x);
        assert_eq!(0, src_y);
        assert_eq!(7, pixel_count);
        for x in 0..3 {
            for y in 0..3 {
                if x == 1 && (y == 0 || y == 1) {
                    assert_eq!(PixelColor::White, test_u.get_pixel_at(x, y));
                } else {
                    assert_eq!(color, test_u.get_pixel_at(x, y));
                }
            }
        }
    }

    #[test]
    fn test_otsu_threshold_separates_clusters() {
        let mut pixels = Vec::new();

        for v in [15u8, 18, 20, 22, 25] {
            pixels.extend(std::iter::repeat_n(v, 20));
        }

        for v in [180u8, 190, 200, 210, 220] {
            pixels.extend(std::iter::repeat_n(v, 20));
        }

        let buffer = BasicImageBuffer { w: pixels.len(), h: 1, pixels: pixels.into_boxed_slice() };

        let threshold = compute_otsu_threshold(&buffer);

        // Semantic correctness
        for &p in buffer.pixels.iter() {
            if p <= 25 {
                assert!(p <= threshold);
            } else {
                assert!(p > threshold);
            }
        }
    }
}
