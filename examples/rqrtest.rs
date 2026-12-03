#[path = "../tests/common/ground_truth.rs"]
mod ground_truth;

use std::{
    collections::HashMap,
    error::Error,
    path::{Path, PathBuf},
    str::FromStr,
    time::Instant,
};

use clap::{ArgGroup, Parser};
use ground_truth::{
    GroundTruthDecodeOutcome, GroundTruthManifest, GroundTruthSample, LocalizationError,
    evaluate_localization, max_polyline_bow, try_decode_with_ground_truth,
};
use image::{ImageReader, Rgb, RgbImage};
use rrmqr::{
    DeQRError, PreparedImage,
    prepare::{BasicImageBuffer, PreparationConfig},
};

/// Parsed rotation schedule from `--rotate` (`ANGLE`, `START-END`, or `START-END,STEP`).
#[derive(Debug, Clone)]
struct RotationSpec {
    angles: Vec<f64>,
}

impl FromStr for RotationSpec {
    type Err = String;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        let trimmed = s.trim();
        if let Some((range_part, step_part)) = trimmed.split_once(',') {
            let step: f64 = step_part
                .trim()
                .parse()
                .map_err(|_| format!("invalid rotation step '{step_part}'"))?;
            if !step.is_finite() || step <= 0.0 {
                return Err("rotation step must be a positive finite number".into());
            }
            let (start, end) = parse_angle_range(range_part)?;
            Ok(Self { angles: build_angle_list(start, end, step) })
        } else if let Some((start_str, end_str)) = split_angle_range(trimmed) {
            let start: f64 =
                start_str.parse().map_err(|_| format!("invalid start angle '{start_str}'"))?;
            let end: f64 = end_str.parse().map_err(|_| format!("invalid end angle '{end_str}'"))?;
            if !start.is_finite() || !end.is_finite() || end <= start {
                return Err("rotation range must satisfy start < end".into());
            }
            Ok(Self { angles: build_angle_list(start, end, 1.0) })
        } else {
            let angle: f64 =
                trimmed.parse().map_err(|_| format!("invalid rotation angle '{trimmed}'"))?;
            if !angle.is_finite() {
                return Err("rotation angle must be finite".into());
            }
            Ok(Self { angles: vec![angle] })
        }
    }
}

fn split_angle_range(s: &str) -> Option<(&str, &str)> {
    // Allow a leading '-' on negative start angles by searching after index 0.
    let bytes = s.as_bytes();
    let dash_pos = bytes.iter().enumerate().skip(1).find_map(|(i, &b)| (b == b'-').then_some(i))?;
    Some((s.get(..dash_pos)?.trim(), s.get(dash_pos + 1..)?.trim()))
}

fn parse_angle_range(s: &str) -> Result<(f64, f64), String> {
    let (start_str, end_str) =
        split_angle_range(s.trim()).ok_or_else(|| format!("expected START-END range in '{s}'"))?;
    let start: f64 = start_str.parse().map_err(|_| format!("invalid start angle '{start_str}'"))?;
    let end: f64 = end_str.parse().map_err(|_| format!("invalid end angle '{end_str}'"))?;
    if !start.is_finite() || !end.is_finite() || end <= start {
        return Err("rotation range must satisfy start < end".into());
    }
    Ok((start, end))
}

fn build_angle_list(start: f64, end: f64, step: f64) -> Vec<f64> {
    let mut angles = Vec::new();
    let eps = step * 1e-6;
    let mut k = 0u64;
    loop {
        let a = start + (k as f64) * step;
        if a >= end - eps {
            break;
        }
        angles.push(a);
        k += 1;
    }
    angles
}

/// Rotate an RGB image clockwise by `degrees` onto a canvas expanded to hold the full
/// rotated bounding box plus a border pad, filled with the source image's corner color.
fn rotate_rgb_padded(src: &RgbImage, degrees: f64) -> RgbImage {
    let sw = src.width();
    let sh = src.height();
    let sw_f = f64::from(sw);
    let sh_f = f64::from(sh);

    // Sample the 4 corners and pick the brightest-or-darkest majority background color.
    let bg = if sw > 0 && sh > 0 {
        let corners = [
            src.get_pixel(0, 0).0,
            src.get_pixel(sw - 1, 0).0,
            src.get_pixel(0, sh - 1).0,
            src.get_pixel(sw - 1, sh - 1).0,
        ];
        let dark_corners = corners
            .iter()
            .filter(|c| (u16::from(c[0]) + u16::from(c[1]) + u16::from(c[2])) < 384)
            .count();
        if dark_corners >= 3 { Rgb([0, 0, 0]) } else { Rgb([255, 255, 255]) }
    } else {
        Rgb([255, 255, 255])
    };

    let rad = degrees.to_radians();
    let cos = rad.cos();
    let sin = rad.sin();
    let abs_cos = cos.abs();
    let abs_sin = sin.abs();

    // Extra border guarantees the rotated symbol never clips or touches the frame edge.
    let pad = 32.0;
    let rot_w = sw_f * abs_cos + sh_f * abs_sin;
    let rot_h = sw_f * abs_sin + sh_f * abs_cos;
    #[expect(
        clippy::cast_possible_truncation,
        reason = "padded rotated image dimensions are positive and bounded"
    )]
    let dst_w = (rot_w + 2.0 * pad).ceil().max(1.0) as u32;
    #[expect(
        clippy::cast_possible_truncation,
        reason = "padded rotated image dimensions are positive and bounded"
    )]
    let dst_h = (rot_h + 2.0 * pad).ceil().max(1.0) as u32;

    let mut dst = RgbImage::from_pixel(dst_w, dst_h, bg);
    if sw == 0 || sh == 0 {
        return dst;
    }

    let src_cx = (sw_f - 1.0) * 0.5;
    let src_cy = (sh_f - 1.0) * 0.5;
    let dst_cx = (f64::from(dst_w) - 1.0) * 0.5;
    let dst_cy = (f64::from(dst_h) - 1.0) * 0.5;
    let max_sx = sw_f - 1.0;
    let max_sy = sh_f - 1.0;

    for y in 0..dst_h {
        let dy = f64::from(y) - dst_cy;
        for x in 0..dst_w {
            let dx = f64::from(x) - dst_cx;
            // Inverse clockwise rotation by `degrees`:
            // sx =  dx * cos + dy * sin + src_cx
            // sy = -dx * sin + dy * cos + src_cy
            let sx = dx * cos + dy * sin + src_cx;
            let sy = -dx * sin + dy * cos + src_cy;

            if sx < 0.0 || sy < 0.0 || sx > max_sx || sy > max_sy {
                continue;
            }

            #[expect(
                clippy::cast_possible_truncation,
                reason = "sx and sy are bounds-checked within [0, max_sx/max_sy]"
            )]
            let x0 = sx.floor() as u32;
            #[expect(
                clippy::cast_possible_truncation,
                reason = "sx and sy are bounds-checked within [0, max_sx/max_sy]"
            )]
            let y0 = sy.floor() as u32;
            let x1 = (x0 + 1).min(sw - 1);
            let y1 = (y0 + 1).min(sh - 1);

            let fx = sx - f64::from(x0);
            let fy = sy - f64::from(y0);
            let w00 = (1.0 - fx) * (1.0 - fy);
            let w10 = fx * (1.0 - fy);
            let w01 = (1.0 - fx) * fy;
            let w11 = fx * fy;

            let [r00, g00, b00] = src.get_pixel(x0, y0).0;
            let [r10, g10, b10] = src.get_pixel(x1, y0).0;
            let [r01, g01, b01] = src.get_pixel(x0, y1).0;
            let [r11, g11, b11] = src.get_pixel(x1, y1).0;

            let blend = |c00: u8, c10: u8, c01: u8, c11: u8| -> u8 {
                let v = f64::from(c00) * w00
                    + f64::from(c10) * w10
                    + f64::from(c01) * w01
                    + f64::from(c11) * w11;
                #[expect(
                    clippy::cast_possible_truncation,
                    reason = "interpolated channel is clamped to [0, 255]"
                )]
                let byte = v.round().clamp(0.0, 255.0) as u8;
                byte
            };
            dst.put_pixel(
                x,
                y,
                Rgb([
                    blend(r00, r10, r01, r11),
                    blend(g00, g10, g01, g11),
                    blend(b00, b10, b01, b11),
                ]),
            );
        }
    }

    dst
}

#[derive(Parser, Debug)]
#[command(author, version, about, long_about = None)]
#[command(group(
    ArgGroup::new("binarizer")
        .args(["use_hybrid_binarizer", "use_adaptive", "use_wolf_jolion"])
        .required(false)
        .multiple(false)
))]
struct Args {
    /// One or more image files to decode (optional when `--ground-truth` is supplied)
    #[arg(value_name = "FILE")]
    files: Vec<PathBuf>,

    /// Path to `ground_truth.json` generated by `tests/sweep_rmqr.py`.
    /// When omitted, a sibling `ground_truth.json` in each image's directory is auto-loaded if present.
    #[arg(long, value_name = "JSON")]
    ground_truth: Option<PathBuf>,

    /// Expected decoded payload text (if set, decoded content must match)
    #[arg(long, value_name = "TEXT", conflicts_with = "expected_file")]
    expected: Option<String>,

    /// Path to a text file containing the exact expected decoded payload
    #[arg(long, value_name = "TXT", conflicts_with = "expected")]
    expected_file: Option<PathBuf>,

    #[arg(short, long, default_value_t = 1)]
    loops: u32,

    /// Disable debug logging for faster performance
    #[arg(long)]
    nodebug: bool,

    /// Enable standard QR code decoding (default: true if rmqr not specified)
    #[arg(long)]
    qr: bool,

    /// Enable rMQR code decoding (default: true if qr not specified)
    #[arg(long)]
    rmqr: bool,

    /// Threshold bias
    #[arg(short, long, default_value_t = 1, allow_hyphen_values = true)]
    threshold_bias: i16,

    /// RGB luminance bias weights (three floats in range 0.0–1.0)
    /// Example: --rgb-bias 0.299 0.587 0.114
    #[arg(
        long,
        value_name = "R G B",
        num_args = 3,
        value_parser = clap::value_parser!(f32)
    )]
    rgb_bias: Option<[f32; 3]>,

    /// Contrast stretch for low-contrast images
    #[arg(long, default_value_t = false)]
    contrast_stretch: bool,

    /// Use HybridBinarizer
    #[arg(long, default_value_t = false)]
    use_hybrid_binarizer: bool,

    /// Use adaptive thresholding
    #[arg(long, default_value_t = false)]
    use_adaptive: bool,

    /// Use Wolf-Jolion local thresholding
    #[arg(long, default_value_t = false)]
    use_wolf_jolion: bool,

    /// Wolf-Jolion sensitivity parameter k (0.05..0.95)
    #[arg(long, default_value_t = 0.5)]
    wolf_k: f32,

    /// Adaptive block radius
    #[arg(short = 'r', long, default_value_t = 50)]
    adaptive_block_radius: u32,

    /// Adaptive threshold delta
    #[arg(short = 'd', long, default_value_t = 10, allow_hyphen_values = true)]
    adaptive_threshold_delta: i32,

    /// Rotate image across a range/step before decoding (e.g. `0-360,5` or `45`)
    #[arg(long, value_name = "SPEC")]
    rotate: Option<RotationSpec>,
}

#[derive(Debug, Default)]
struct DecodeOutcome {
    qr_decoded: usize,
    rmqr_decoded: usize,
    best_localization: Option<LocalizationError>,
}

struct FailedRmqrCandidate {
    index: usize,
    error: DeQRError,
    fitness_ratio: f64,
    strip_count: usize,
    localization: Option<LocalizationError>,
}

struct GroundTruthContext<'a> {
    manifest: &'a GroundTruthManifest,
    sample: &'a GroundTruthSample,
}

#[derive(Default)]
struct LocalizationAccumulator {
    count: usize,
    corner_mean_sum: f64,
    corner_max_worst: f64,
    worst_corner_file: String,
    top_edge_mean_sum: f64,
    top_edge_max_worst: f64,
    bottom_edge_mean_sum: f64,
    bottom_edge_max_worst: f64,
}

impl LocalizationAccumulator {
    fn record(&mut self, label: &str, err: LocalizationError) {
        self.count += 1;
        self.corner_mean_sum += err.corner_mean_px;
        if err.corner_max_px > self.corner_max_worst {
            self.corner_max_worst = err.corner_max_px;
            self.worst_corner_file.clear();
            self.worst_corner_file.push_str(label);
        }
        self.top_edge_mean_sum += err.top_edge_mean_px;
        if err.top_edge_max_px > self.top_edge_max_worst {
            self.top_edge_max_worst = err.top_edge_max_px;
        }
        self.bottom_edge_mean_sum += err.bottom_edge_mean_px;
        if err.bottom_edge_max_px > self.bottom_edge_max_worst {
            self.bottom_edge_max_worst = err.bottom_edge_max_px;
        }
    }

    fn print_summary(&self) {
        if self.count == 0 {
            return;
        }
        let n = self.count as f64;
        println!(
            "Localization summary ({} samples): corner mean={:.2}px (max={:.2}px in {}), top_edge mean={:.2}px (max={:.2}px), bottom_edge mean={:.2}px (max={:.2}px)",
            self.count,
            self.corner_mean_sum / n,
            self.corner_max_worst,
            self.worst_corner_file,
            self.top_edge_mean_sum / n,
            self.top_edge_max_worst,
            self.bottom_edge_mean_sum / n,
            self.bottom_edge_max_worst,
        );
    }
}

fn print_rmqr_failure_diagnostics<S: rrmqr::prepare::ImageBuffer>(
    prepared_img: &PreparedImage<S>,
    gt: &GroundTruthContext<'_>,
    failed_candidates: &[FailedRmqrCandidate],
    prefix: &str,
) {
    let s = gt.sample;
    let p = &s.params;
    let top_bow = max_polyline_bow(&s.top_edge);
    let bottom_bow = max_polyline_bow(&s.bottom_edge);

    let ecc_suffix =
        gt.manifest.ecc_level.as_deref().map_or_else(String::new, |ecc| format!(", ECC={ecc}"));
    eprintln!(
        "{prefix}[ground-truth #{}{ecc_suffix}] {} ({}x{}), in_bounds={}, visible_on_cylinder={}",
        s.id, s.filename, s.width, s.height, s.in_bounds, s.visible_on_cylinder
    );
    eprintln!(
        "{prefix}  params: radius={}, yaw={}°, pitch={}°, roll={}°, blur={}, quality={}, downscale={}, ink_bleed={}px",
        p.radius_ratio,
        p.yaw_deg,
        p.pitch_deg,
        p.roll_deg,
        p.blur_sigma,
        p.jpeg_quality,
        p.downscale,
        p.ink_bleed_px
    );
    eprintln!(
        "{prefix}  corners: TL=({:.2}, {:.2}) TR=({:.2}, {:.2}) BR=({:.2}, {:.2}) BL=({:.2}, {:.2}) | edge bow: top={:.2}px bottom={:.2}px",
        s.corners[0][0],
        s.corners[0][1],
        s.corners[1][0],
        s.corners[1][1],
        s.corners[2][0],
        s.corners[2][1],
        s.corners[3][0],
        s.corners[3][1],
        top_bow,
        bottom_bow
    );

    for cand in failed_candidates {
        if let Some(loc) = cand.localization {
            eprintln!(
                "{prefix}  candidate #{} failed ({:?}, fitness={:.1}%, strips={}): corner err mean={:.2}px max={:.2}px [TL={:.2}, TR={:.2}, BR={:.2}, BL={:.2}], top_edge max={:.2}px, bottom_edge max={:.2}px",
                cand.index + 1,
                cand.error,
                cand.fitness_ratio * 100.0,
                cand.strip_count,
                loc.corner_mean_px,
                loc.corner_max_px,
                loc.corner_errors[0],
                loc.corner_errors[1],
                loc.corner_errors[2],
                loc.corner_errors[3],
                loc.top_edge_max_px,
                loc.bottom_edge_max_px,
            );
        }
    }

    match try_decode_with_ground_truth(prepared_img, gt.manifest, s) {
        GroundTruthDecodeOutcome::Decoded { version_height, version_width, content } => {
            eprintln!(
                "{prefix}  ground-truth check: DECODED R{}x{} ({:?}) -> image is decodable; failure is in finder/grid localization",
                version_height, version_width, content
            );
        }
        GroundTruthDecodeOutcome::Failed { last_error } => {
            eprintln!(
                "{prefix}  ground-truth check: FAILED ({:?}) -> failure is in binarization, distortion, or visibility",
                last_error
            );
        }
    }
}

struct DecodeOptions<'a> {
    config: &'a PreparationConfig,
    run_qr: bool,
    run_rmqr: bool,
    loops: u32,
    expected: Option<&'a str>,
}

fn decode_once(
    rgb: &RgbImage,
    opts: &DecodeOptions<'_>,
    prefix: &str,
    gt: Option<&GroundTruthContext<'_>>,
) -> DecodeOutcome {
    let gray_img = PreparedImage::<BasicImageBuffer>::from_rgb(rgb, opts.config.clone());
    let mut outcome = DecodeOutcome::default();

    if opts.run_qr {
        let mut prepared_img =
            PreparedImage::prepare_with_config(gray_img.clone(), opts.config.clone());

        for i in 0..opts.loops {
            let grids = prepared_img.detect_grids();

            if i == 0 {
                if grids.is_empty() {
                    println!("{prefix}No QR codes detected.");
                } else {
                    for (idx, grid) in grids.into_iter().enumerate() {
                        match grid.decode() {
                            Ok((_meta, content)) => {
                                println!("{prefix}Found QR Code #{}: {}", idx + 1, content);
                                if opts.expected.is_none_or(|exp| exp == content) {
                                    outcome.qr_decoded += 1;
                                } else if let Some(exp) = opts.expected {
                                    eprintln!(
                                        "{prefix}QR Code #{} payload mismatch: expected {:?}, got {:?}",
                                        idx + 1,
                                        exp,
                                        content
                                    );
                                }
                            }
                            Err(e) => {
                                if e != DeQRError::FormatEcc {
                                    eprintln!(
                                        "{prefix}Failed to decode QR candidate #{}: {:?}",
                                        idx + 1,
                                        e
                                    );
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    if opts.run_qr && opts.run_rmqr && prefix.is_empty() {
        println!("\n\n");
    }

    if opts.run_rmqr {
        let mut prepared_img = PreparedImage::prepare_with_config(gray_img, opts.config.clone());
        let mut failed_candidates = Vec::new();

        for i in 0..opts.loops {
            let grids = prepared_img.detect_rmqr_grids();

            if i == 0 {
                if grids.is_empty() {
                    println!("{prefix}No rMQR codes detected.");
                } else {
                    for (idx, grid) in grids.into_iter().enumerate() {
                        let loc_err = gt.map(|g| {
                            evaluate_localization(
                                &grid.grid.grid,
                                g.sample,
                                &g.manifest.coordinate_system,
                            )
                        });
                        match grid.decode() {
                            Ok((meta, content)) => {
                                println!("{prefix}Found rMQR Code #{}: {}", idx + 1, content);
                                let ecc_ok = gt
                                    .and_then(|g| g.manifest.expected_ecc_code())
                                    .is_none_or(|exp_ecc| exp_ecc == meta.ecc_level);
                                if !ecc_ok
                                    && let Some(exp_label) =
                                        gt.and_then(|g| g.manifest.ecc_level.as_deref())
                                {
                                    let got_label = if meta.ecc_level == 1 { "H" } else { "M" };
                                    eprintln!(
                                        "{prefix}rMQR Code #{} ECC mismatch: expected {}, got {}",
                                        idx + 1,
                                        exp_label,
                                        got_label
                                    );
                                }
                                if opts.expected.is_none_or(|exp| exp == content) && ecc_ok {
                                    outcome.rmqr_decoded += 1;
                                    if let Some(err) = loc_err {
                                        let replace = outcome.best_localization.is_none_or(|cur| {
                                            err.corner_mean_px < cur.corner_mean_px
                                        });
                                        if replace {
                                            outcome.best_localization = Some(err);
                                        }
                                    }
                                } else if let Some(exp) = opts.expected
                                    && exp != content
                                {
                                    eprintln!(
                                        "{prefix}rMQR Code #{} payload mismatch: expected {:?}, got {:?}",
                                        idx + 1,
                                        exp,
                                        content
                                    );
                                }
                            }
                            Err(e) => {
                                if e != DeQRError::FormatEcc {
                                    eprintln!(
                                        "{prefix}Failed to decode rMQR candidate #{}: {:?}",
                                        idx + 1,
                                        e
                                    );
                                }
                                failed_candidates.push(FailedRmqrCandidate {
                                    index: idx,
                                    error: e,
                                    fitness_ratio: grid.grid.grid.fitness_ratio(),
                                    strip_count: grid.grid.grid.strip_count(),
                                    localization: loc_err,
                                });
                            }
                        }
                    }
                }
            }
        }

        if let Some(gt_ctx) = gt {
            if let Some(err) = outcome.best_localization {
                let ecc_suffix = gt_ctx
                    .manifest
                    .ecc_level
                    .as_deref()
                    .map_or_else(String::new, |ecc| format!(", ECC={ecc}"));
                println!(
                    "{prefix}Ground truth (#{}{ecc_suffix}): corner err mean={:.2}px max={:.2}px, top_edge mean={:.2}px max={:.2}px, bottom_edge mean={:.2}px max={:.2}px",
                    gt_ctx.sample.id,
                    err.corner_mean_px,
                    err.corner_max_px,
                    err.top_edge_mean_px,
                    err.top_edge_max_px,
                    err.bottom_edge_mean_px,
                    err.bottom_edge_max_px,
                );
            } else if outcome.rmqr_decoded == 0 {
                print_rmqr_failure_diagnostics(&prepared_img, gt_ctx, &failed_candidates, prefix);
            }
        }
    }

    outcome
}

fn display_label(path: &Path) -> String {
    path.file_name()
        .and_then(|n| n.to_str())
        .map_or_else(|| path.display().to_string(), str::to_owned)
}

fn lookup_auto_manifest<'a>(
    cache: &'a mut HashMap<PathBuf, Option<GroundTruthManifest>>,
    image_path: &Path,
) -> Option<&'a GroundTruthManifest> {
    let dir = image_path.parent().unwrap_or_else(|| Path::new(".")).to_path_buf();
    cache
        .entry(dir.clone())
        .or_insert_with(|| {
            let candidate = dir.join("ground_truth.json");
            if !candidate.is_file() {
                return None;
            }
            match GroundTruthManifest::load(&candidate) {
                Ok(manifest) => Some(manifest),
                Err(err) => {
                    eprintln!("Warning: {err}");
                    None
                }
            }
        })
        .as_ref()
}

fn main() -> Result<(), Box<dyn Error>> {
    let args = Args::parse();

    if args.nodebug {
        rrmqr::debug::disable_debug();
    }
    if let Some(bias) = args.rgb_bias
        && bias.iter().any(|&v| !(0.0..=1.0).contains(&v))
    {
        return Err("rgb-bias values must be between 0.0 and 1.0".into());
    }

    let explicit_manifest = match &args.ground_truth {
        Some(path) => Some(GroundTruthManifest::load(path)?),
        None => None,
    };

    let input_files: Vec<PathBuf> = if !args.files.is_empty() {
        args.files.clone()
    } else if let (Some(manifest_path), Some(manifest)) = (&args.ground_truth, &explicit_manifest) {
        let base_dir = manifest_path.parent().unwrap_or_else(|| Path::new("."));
        manifest.samples.iter().map(|s| base_dir.join(&s.filename)).collect()
    } else {
        return Err("provide at least one FILE or --ground-truth <JSON>".into());
    };

    if input_files.is_empty() {
        return Err("no input files found".into());
    }

    // Determine execution mode:
    // If no specific flag is provided, enable both; otherwise enable only the requested ones.
    let (run_qr, run_rmqr) =
        if !args.qr && !args.rmqr { (true, true) } else { (args.qr, args.rmqr) };

    let config = PreparationConfig {
        threshold_bias: args.threshold_bias,
        rgb_bias: args.rgb_bias.unwrap_or([0.299, 0.587, 0.114]),
        contrast_stretch: args.contrast_stretch,
        use_hybrid_binarizer: args.use_hybrid_binarizer,
        use_adaptive: args.use_adaptive,
        use_wolf_jolion: args.use_wolf_jolion,
        wolf_jolion_k: args.wolf_k,
        adaptive_block_radius: args.adaptive_block_radius,
        adaptive_threshold_delta: args.adaptive_threshold_delta,
    };

    let expected_payload = match (&args.expected, &args.expected_file) {
        (Some(text), _) => Some(text.clone()),
        (_, Some(path)) => Some(std::fs::read_to_string(path).map_err(|e| {
            format!("failed to read expected payload file '{}': {e}", path.display())
        })?),
        (None, None) => None,
    };

    let decode_opts = DecodeOptions {
        config: &config,
        run_qr,
        run_rmqr,
        loops: args.loops,
        expected: expected_payload.as_deref(),
    };

    let multi_file = input_files.len() > 1;
    if multi_file {
        println!(
            "Processing {} files (loops={}, QR={}, rMQR={})...",
            input_files.len(),
            args.loops,
            run_qr,
            run_rmqr
        );
        println!("---");
    }

    let mut auto_manifests: HashMap<PathBuf, Option<GroundTruthManifest>> = HashMap::new();
    let mut loc_summary = LocalizationAccumulator::default();
    let mut files_passed = 0usize;
    let mut failed_files: Vec<String> = Vec::new();
    let mut total_rotations_failed = 0usize;
    let mut total_rotations_run = 0usize;

    let start_time = Instant::now();

    for file_path in &input_files {
        let label = display_label(file_path);
        let file_prefix = if multi_file { format!("[{label}] ") } else { String::new() };

        if !multi_file {
            println!("Loading image from: {:?}", file_path);
        }

        let img = match ImageReader::open(file_path)
            .map_err(|e| format!("failed to open '{}': {e}", file_path.display()))
            .and_then(|reader| {
                reader
                    .decode()
                    .map_err(|e| format!("failed to decode image '{}': {e}", file_path.display()))
            }) {
            Ok(img) => img,
            Err(err) => {
                if !multi_file {
                    return Err(err.into());
                }
                eprintln!("{file_prefix}{err}");
                failed_files.push(label);
                continue;
            }
        };

        let rgb = img.to_rgb8();
        if !multi_file {
            println!("Image loaded. Starting decode loop ({} iterations)...", args.loops);
            println!("Modes enabled: QR={}, rMQR={}", run_qr, run_rmqr);
            println!("---");
        }

        let manifest_ref = explicit_manifest
            .as_ref()
            .or_else(|| lookup_auto_manifest(&mut auto_manifests, file_path));
        let gt_ctx = manifest_ref.and_then(|m| {
            m.find_sample_for_path(file_path).map(|s| GroundTruthContext { manifest: m, sample: s })
        });

        if let Some(ref rot_spec) = args.rotate {
            let mut passed = 0usize;
            let mut failed_angles = Vec::new();
            for &angle in &rot_spec.angles {
                let rotated = rotate_rgb_padded(&rgb, angle);
                let prefix = if multi_file {
                    format!("[{label} rot {angle:>5.1}°] ")
                } else {
                    format!("[rot {angle:>5.1}°] ")
                };
                let outcome = decode_once(&rotated, &decode_opts, &prefix, None);
                if outcome.qr_decoded + outcome.rmqr_decoded > 0 {
                    passed += 1;
                } else {
                    failed_angles.push(angle);
                }
            }
            total_rotations_run += rot_spec.angles.len();
            total_rotations_failed += failed_angles.len();

            if !multi_file {
                println!("---");
            }
            println!(
                "{file_prefix}Rotation summary: {}/{} succeeded, {} failed",
                passed,
                rot_spec.angles.len(),
                failed_angles.len()
            );
            if failed_angles.is_empty() {
                files_passed += 1;
            } else {
                println!("{file_prefix}Failed angles: {failed_angles:?}");
                failed_files.push(label);
            }
        } else {
            let outcome = decode_once(&rgb, &decode_opts, &file_prefix, gt_ctx.as_ref());
            if let Some(err) = outcome.best_localization {
                loc_summary.record(&label, err);
            }
            if outcome.qr_decoded + outcome.rmqr_decoded > 0 {
                files_passed += 1;
            } else {
                failed_files.push(label);
            }
        }
    }

    let duration = start_time.elapsed();

    if multi_file {
        println!("---");
        println!(
            "Batch summary: {}/{} files decoded, {} failed (elapsed: {:?})",
            files_passed,
            input_files.len(),
            failed_files.len(),
            duration
        );
        loc_summary.print_summary();
        if !failed_files.is_empty() {
            println!("Failed files: {failed_files:?}");
            return Err(format!(
                "{}/{} files failed to decode",
                failed_files.len(),
                input_files.len()
            )
            .into());
        }
    } else if args.rotate.is_some() && total_rotations_failed > 0 {
        return Err(format!(
            "{total_rotations_failed}/{total_rotations_run} rotations failed to decode"
        )
        .into());
    } else if expected_payload.is_some() && files_passed == 0 {
        return Err("failed to decode expected payload".into());
    }

    if args.loops > 1 {
        let total_decodes =
            u32::try_from(input_files.len()).unwrap_or(u32::MAX).saturating_mul(args.loops).max(1);
        println!("---");
        println!("Performance Analysis:");
        println!("Total time: {:?}", duration);
        println!("Average time per decode: {:?}", duration / total_decodes);
    }

    Ok(())
}
