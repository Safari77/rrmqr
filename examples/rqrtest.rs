use std::{error::Error, path::PathBuf, str::FromStr, time::Instant};

use clap::{ArgGroup, Parser};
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
    #[arg(value_name = "FILE")]
    file: PathBuf,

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
    #[arg(short, long, default_value_t = 1)]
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
    #[arg(short = 'd', long, default_value_t = 10)]
    adaptive_threshold_delta: i32,

    /// Rotate image across a range/step before decoding (e.g. `0-360,5` or `45`)
    #[arg(long, value_name = "SPEC")]
    rotate: Option<RotationSpec>,
}

fn decode_once(
    rgb: &RgbImage,
    config: &PreparationConfig,
    run_qr: bool,
    run_rmqr: bool,
    loops: u32,
    prefix: &str,
) -> (usize, usize) {
    let gray_img = PreparedImage::<BasicImageBuffer>::from_rgb(rgb, config.clone());
    let mut qr_decoded = 0usize;
    let mut rmqr_decoded = 0usize;

    if run_qr {
        let mut prepared_img = PreparedImage::prepare_with_config(gray_img.clone(), config.clone());

        for i in 0..loops {
            let grids = prepared_img.detect_grids();

            if i == 0 {
                if grids.is_empty() {
                    println!("{prefix}No QR codes detected.");
                } else {
                    for (idx, grid) in grids.into_iter().enumerate() {
                        match grid.decode() {
                            Ok((_meta, content)) => {
                                qr_decoded += 1;
                                println!("{prefix}Found QR Code #{}: {}", idx + 1, content);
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

    if run_qr && run_rmqr && prefix.is_empty() {
        println!("\n\n");
    }

    if run_rmqr {
        let mut prepared_img = PreparedImage::prepare_with_config(gray_img, config.clone());

        for i in 0..loops {
            let grids = prepared_img.detect_rmqr_grids();

            if i == 0 {
                if grids.is_empty() {
                    println!("{prefix}No rMQR codes detected.");
                } else {
                    for (idx, grid) in grids.into_iter().enumerate() {
                        match grid.decode() {
                            Ok((_meta, content)) => {
                                rmqr_decoded += 1;
                                println!("{prefix}Found rMQR Code #{}: {}", idx + 1, content);
                            }
                            Err(e) => {
                                if e != DeQRError::FormatEcc {
                                    eprintln!(
                                        "{prefix}Failed to decode rMQR candidate #{}: {:?}",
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

    (qr_decoded, rmqr_decoded)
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

    // Determine execution mode
    // If no specific flag is provided, enable both.
    // If at least one is provided, enable only the specified ones.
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

    println!("Loading image from: {:?}", args.file);
    let img = ImageReader::open(&args.file)?.decode()?;
    let rgb = img.to_rgb8();
    println!("Image loaded. Starting decode loop ({} iterations)...", args.loops);
    println!("Modes enabled: QR={}, rMQR={}", run_qr, run_rmqr);
    println!("---");

    let start_time = Instant::now();

    if let Some(ref rot_spec) = args.rotate {
        let mut passed = 0usize;
        let mut failed_angles = Vec::new();
        for &angle in &rot_spec.angles {
            let rotated = rotate_rgb_padded(&rgb, angle);
            let prefix = format!("[rot {angle:>5.1}°] ");
            let (qr_ok, rmqr_ok) =
                decode_once(&rotated, &config, run_qr, run_rmqr, args.loops, &prefix);
            if qr_ok + rmqr_ok > 0 {
                passed += 1;
            } else {
                failed_angles.push(angle);
            }
        }
        println!("---");
        println!(
            "Rotation summary: {}/{} succeeded, {} failed",
            passed,
            rot_spec.angles.len(),
            failed_angles.len()
        );
        if !failed_angles.is_empty() {
            println!("Failed angles: {failed_angles:?}");
            return Err(format!(
                "{}/{} rotations failed to decode",
                failed_angles.len(),
                rot_spec.angles.len()
            )
            .into());
        }
    } else {
        decode_once(&rgb, &config, run_qr, run_rmqr, args.loops, "");
    }

    let duration = start_time.elapsed();

    if args.loops > 1 {
        println!("---");
        println!("Performance Analysis:");
        println!("Total time: {:?}", duration);
        println!("Average time per decode: {:?}", duration / args.loops);
    }

    Ok(())
}
