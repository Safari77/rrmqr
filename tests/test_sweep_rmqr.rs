#![cfg(feature = "img")]

#[path = "common/ground_truth.rs"]
mod ground_truth;

use std::{
    error::Error,
    fs,
    path::{Path, PathBuf},
    process::Command,
    sync::atomic::{AtomicU64, Ordering},
};

use ground_truth::{
    GroundTruthDecodeOutcome, GroundTruthManifest, evaluate_localization, max_polyline_bow,
    try_decode_with_ground_truth,
};
use rrmqr::PreparedImage;

static TEMP_DIR_COUNTER: AtomicU64 = AtomicU64::new(0);

struct TempDirGuard {
    path: PathBuf,
}

impl TempDirGuard {
    fn new(prefix: &str) -> Result<Self, Box<dyn Error>> {
        let seq = TEMP_DIR_COUNTER.fetch_add(1, Ordering::Relaxed);
        let pid = std::process::id();
        let dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("target")
            .join("tmp")
            .join(format!("{prefix}_{pid}_{seq}"));
        fs::create_dir_all(&dir)?;
        Ok(Self { path: dir })
    }

    fn path(&self) -> &Path {
        &self.path
    }
}

impl Drop for TempDirGuard {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.path);
    }
}

fn python_has_sweep_deps() -> bool {
    Command::new("python3").args(["-c", "import cv2, numpy"]).status().is_ok_and(|s| s.success())
}

#[test]
fn test_ground_truth_manifest_parse_and_geometry_helpers() -> Result<(), Box<dyn Error>> {
    // Arrange
    let sample_json = r#"{
      "source_image": "rmqr_v11_H.png",
      "ecc_level": "H",
      "source_size": [660, 340],
      "quiet_zone_px": 60.0,
      "corner_order": ["top_left_finder", "top_right", "bottom_right", "bottom_left"],
      "coordinate_system": "opencv_pixel_center",
      "samples": [
        {
          "id": 14,
          "filename": "rmqr_0014.jpg",
          "width": 392,
          "height": 152,
          "in_bounds": true,
          "visible_on_cylinder": true,
          "params": {
            "radius_ratio": 0.75,
            "yaw_deg": 20.0,
            "pitch_deg": 15.0,
            "roll_deg": 0.0,
            "blur_sigma": 1.0,
            "jpeg_quality": 60,
            "downscale": 0.5,
            "ink_bleed_px": 1
          },
          "corners": [
            [61.482, 41.915],
            [318.024, 52.311],
            [314.661, 108.774],
            [54.819, 104.208]
          ],
          "top_edge": [
            [61.482, 41.915],
            [190.0, 42.0],
            [318.024, 52.311]
          ],
          "bottom_edge": [
            [54.819, 104.208],
            [185.0, 108.0],
            [314.661, 108.774]
          ]
        }
      ]
    }"#;

    // Act
    let manifest = GroundTruthManifest::parse_json(sample_json)?;
    let sample = manifest
        .find_sample_for_path(Path::new("/tmp/suite/rmqr_0014.jpg"))
        .ok_or("sample rmqr_0014.jpg not found")?;
    let candidates = manifest.candidate_versions();
    let best_version = candidates.first().ok_or("empty version list")?;

    // Assert
    assert_eq!(manifest.source_image, "rmqr_v11_H.png");
    assert_eq!(manifest.ecc_level.as_deref(), Some("H"));
    assert_eq!(manifest.expected_ecc_code(), Some(1));
    assert_eq!(manifest.source_size, [660, 340]);
    assert_eq!(sample.id, 14);
    assert_eq!(sample.width, 392);
    assert_eq!(sample.height, 152);
    assert!(sample.in_bounds);
    assert!(sample.visible_on_cylinder);
    assert_eq!(sample.params.jpeg_quality, 60);
    assert_eq!(best_version.height, 11);
    assert_eq!(best_version.width, 27);
    assert!(max_polyline_bow(&sample.top_edge) > 4.0);
    assert!(max_polyline_bow(&sample.bottom_edge) > 1.0);

    Ok(())
}

fn resolve_sweep_input(repo_root: &Path) -> Result<(PathBuf, PathBuf), Box<dyn Error>> {
    let versions_dir = repo_root.join("tests/data/rmqr_versions");
    let raw = std::env::var("SWEEP_RMQR_FILE").unwrap_or_else(|_| "rmqr_v11_H.png".to_owned());
    let stem = raw.strip_suffix(".txt").or_else(|| raw.strip_suffix(".png")).unwrap_or(&raw);

    let candidates = [
        PathBuf::from(&raw),
        repo_root.join(&raw),
        PathBuf::from(format!("{stem}.png")),
        repo_root.join(format!("{stem}.png")),
        versions_dir.join(&raw),
        versions_dir.join(format!("{stem}.png")),
    ];

    let source_png = candidates
        .into_iter()
        .find(|p| p.is_file() && p.extension().and_then(|e| e.to_str()) == Some("png"))
        .ok_or_else(|| {
            format!(
                "sweep test image not found for SWEEP_RMQR_FILE='{raw}' (checked directly and in {})",
                versions_dir.display()
            )
        })?;

    let expected_txt = source_png.with_extension("txt");
    if !expected_txt.is_file() {
        return Err(format!("expected payload file not found: {}", expected_txt.display()).into());
    }

    Ok((source_png, expected_txt))
}

#[test]
fn test_sweep_rmqr_v11_200_samples_decode_and_localize() -> Result<(), Box<dyn Error>> {
    if !python_has_sweep_deps() {
        eprintln!("Skipping sweep_rmqr.py test: python3 with cv2 and numpy not available");
        return Ok(());
    }

    // Arrange
    rrmqr::debug::disable_debug();
    let repo_root = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let script = repo_root.join("tests/sweep_rmqr.py");
    let (source_png, expected_txt) = resolve_sweep_input(&repo_root)?;
    let expected_payload = fs::read_to_string(&expected_txt)?;
    let tmp_dir = TempDirGuard::new("sweep_rmqr")?;

    let output = Command::new("python3")
        .arg(&script)
        .args([
            "--quiet-zone-px",
            "60",
            "--radii",
            "0,1.5,0.9,0.65",
            "--yaws",
            "-30,-15,0,15,30",
            "--pitches",
            "-20,0,20",
            "--rolls",
            "-10,0,10",
            "--blurs",
            "0,0.8,1.6,2.4",
            "--qualities",
            "95,70,45,25",
            "--max-samples",
            "200",
        ])
        .arg(&source_png)
        .arg(tmp_dir.path())
        .output()?;

    assert!(
        output.status.success(),
        "sweep_rmqr.py failed (status={:?}):\nstdout: {}\nstderr: {}",
        output.status,
        String::from_utf8_lossy(&output.stdout),
        String::from_utf8_lossy(&output.stderr)
    );

    let manifest = GroundTruthManifest::load(&tmp_dir.path().join("ground_truth.json"))?;
    assert_eq!(manifest.samples.len(), 200);

    // Act
    let mut corner_mean_sum = 0.0f64;
    let mut worst_corner_err = 0.0f64;
    let mut top_edge_mean_sum = 0.0f64;
    let mut bottom_edge_mean_sum = 0.0f64;
    let mut checked_gt_curved_decode = false;
    let mut failures = Vec::new();

    for sample in &manifest.samples {
        let img_path = tmp_dir.path().join(&sample.filename);
        let luma = image::open(&img_path)?.to_luma8();
        let mut prepared = PreparedImage::prepare(luma);

        let mut matched_loc = None;
        {
            let grids = prepared.detect_rmqr_grids();
            for grid in &grids {
                if let Ok((meta, content)) = grid.decode()
                    && content == expected_payload
                    && manifest.expected_ecc_code().is_none_or(|e| e == meta.ecc_level)
                {
                    let err =
                        evaluate_localization(&grid.grid.grid, sample, &manifest.coordinate_system);
                    let replace = matched_loc.is_none_or(|cur: ground_truth::LocalizationError| {
                        err.corner_mean_px < cur.corner_mean_px
                    });
                    if replace {
                        matched_loc = Some(err);
                    }
                }
            }
        }

        // Verify the ground-truth curved-surface sampler itself decodes a curved sample.
        if !checked_gt_curved_decode && sample.params.radius_ratio > 0.0 {
            let gt_outcome = try_decode_with_ground_truth(&prepared, &manifest, sample);
            match gt_outcome {
                GroundTruthDecodeOutcome::Decoded { content, .. } => {
                    assert_eq!(content, expected_payload);
                    checked_gt_curved_decode = true;
                }
                GroundTruthDecodeOutcome::Failed { last_error } => {
                    return Err(format!(
                        "ground-truth decode failed on curved sample #{}: {:?}",
                        sample.id, last_error
                    )
                    .into());
                }
            }
        }

        if let Some(err) = matched_loc {
            corner_mean_sum += err.corner_mean_px;
            worst_corner_err = worst_corner_err.max(err.corner_max_px);
            top_edge_mean_sum += err.top_edge_mean_px;
            bottom_edge_mean_sum += err.bottom_edge_mean_px;
        } else {
            let gt_outcome = try_decode_with_ground_truth(&prepared, &manifest, sample);
            failures.push(format!(
                "#{} {} (radius={}, yaw={}, pitch={}, roll={}, blur={}, q={}, gt_decode={:?})",
                sample.id,
                sample.filename,
                sample.params.radius_ratio,
                sample.params.yaw_deg,
                sample.params.pitch_deg,
                sample.params.roll_deg,
                sample.params.blur_sigma,
                sample.params.jpeg_quality,
                gt_outcome,
            ));
        }
    }

    // Assert
    assert!(checked_gt_curved_decode, "expected at least one curved sample in sweep");
    assert!(
        failures.is_empty(),
        "{}/{} sweep samples failed to decode:\n{}",
        failures.len(),
        manifest.samples.len(),
        failures.join("\n")
    );

    let n = manifest.samples.len() as f64;
    let avg_corner_err = corner_mean_sum / n;
    let avg_top_err = top_edge_mean_sum / n;
    let avg_bottom_err = bottom_edge_mean_sum / n;
    assert!(
        avg_corner_err < 3.0,
        "average corner localization error too high: {avg_corner_err:.2}px"
    );
    assert!(
        manifest.samples.iter().all(|s| s.in_bounds),
        "expected all sweep samples to remain in bounds"
    );
    assert!(avg_top_err < 2.0, "average top-edge error too high: {avg_top_err:.2}px");
    assert!(avg_bottom_err < 2.0, "average bottom-edge error too high: {avg_bottom_err:.2}px");
    let _ = worst_corner_err;

    Ok(())
}

#[test]
fn test_sweep_rmqr_wide_v27_curved_tilt_blur_jpeg() -> Result<(), Box<dyn Error>> {
    if !python_has_sweep_deps() {
        eprintln!("Skipping sweep_rmqr.py test: python3 with cv2 and numpy not available");
        return Ok(());
    }

    // Arrange
    rrmqr::debug::disable_debug();
    let repo_root = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let script = repo_root.join("tests/sweep_rmqr.py");
    let source_png = repo_root.join("tests/data/rmqr_versions/rmqr_v27_M.png");
    let expected_payload =
        fs::read_to_string(repo_root.join("tests/data/rmqr_versions/rmqr_v27_M.txt"))?;
    let tmp_dir = TempDirGuard::new("sweep_rmqr_wide_v27")?;

    let output = Command::new("python3")
        .arg(&script)
        .args([
            "--quiet-zone-px",
            "60",
            "--radii",
            "0,1.5,0.9,0.65",
            "--yaws",
            "-30,-15,0,15,30",
            "--pitches",
            "-20,0,20",
            "--rolls",
            "-10,0,10",
            "--blurs",
            "0,0.8,1.6,2.4",
            "--qualities",
            "95,70,45,25",
            "--max-samples",
            "24",
        ])
        .arg(&source_png)
        .arg(tmp_dir.path())
        .output()?;

    assert!(
        output.status.success(),
        "sweep_rmqr.py failed (status={:?}):\nstdout: {}\nstderr: {}",
        output.status,
        String::from_utf8_lossy(&output.stdout),
        String::from_utf8_lossy(&output.stderr)
    );

    let manifest = GroundTruthManifest::load(&tmp_dir.path().join("ground_truth.json"))?;
    assert_eq!(manifest.samples.len(), 24);
    assert_eq!(manifest.ecc_level.as_deref(), Some("M"));
    assert_eq!(manifest.expected_ecc_code(), Some(0));
    assert!(
        manifest.samples.iter().all(|s| s.in_bounds),
        "expected all wide rolled sweep samples to remain in bounds"
    );

    // Act
    let mut top_edge_mean_sum = 0.0f64;
    let mut bottom_edge_mean_sum = 0.0f64;
    let mut failures = Vec::new();

    for sample in &manifest.samples {
        let img_path = tmp_dir.path().join(&sample.filename);
        let luma = image::open(&img_path)?.to_luma8();
        let mut prepared = PreparedImage::prepare(luma);

        let mut matched_loc = None;
        {
            let grids = prepared.detect_rmqr_grids();
            for grid in &grids {
                if let Ok((meta, content)) = grid.decode()
                    && content == expected_payload
                    && manifest.expected_ecc_code().is_none_or(|e| e == meta.ecc_level)
                {
                    let err =
                        evaluate_localization(&grid.grid.grid, sample, &manifest.coordinate_system);
                    let replace = matched_loc.is_none_or(|cur: ground_truth::LocalizationError| {
                        err.corner_mean_px < cur.corner_mean_px
                    });
                    if replace {
                        matched_loc = Some(err);
                    }
                }
            }
        }

        if let Some(err) = matched_loc {
            top_edge_mean_sum += err.top_edge_mean_px;
            bottom_edge_mean_sum += err.bottom_edge_mean_px;
        } else {
            let gt_outcome = try_decode_with_ground_truth(&prepared, &manifest, sample);
            failures.push(format!(
                "#{} {} (radius={}, yaw={}, pitch={}, roll={}, blur={}, q={}, gt_decode={:?})",
                sample.id,
                sample.filename,
                sample.params.radius_ratio,
                sample.params.yaw_deg,
                sample.params.pitch_deg,
                sample.params.roll_deg,
                sample.params.blur_sigma,
                sample.params.jpeg_quality,
                gt_outcome,
            ));
        }
    }

    // Assert
    assert!(
        failures.is_empty(),
        "{}/{} wide v27 sweep samples failed to decode:\n{}",
        failures.len(),
        manifest.samples.len(),
        failures.join("\n")
    );

    let n = manifest.samples.len() as f64;
    assert!(top_edge_mean_sum / n < 2.0, "wide v27 average top-edge error too high");
    assert!(bottom_edge_mean_sum / n < 2.0, "wide v27 average bottom-edge error too high");

    Ok(())
}

#[test]
fn test_sweep_rmqr_wide_v27_diagonal_rolls_glare_noise() -> Result<(), Box<dyn Error>> {
    if !python_has_sweep_deps() {
        eprintln!("Skipping sweep_rmqr.py test: python3 with cv2 and numpy not available");
        return Ok(());
    }

    // Arrange: cover diagonal rolls (135°, 225°), extreme yaw (±30°), pitch (±20°),
    // cylindrical curvature (0.65), heavy blur (2.4), glare (40), and Gaussian noise (10).
    rrmqr::debug::disable_debug();
    let repo_root = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let script = repo_root.join("tests/sweep_rmqr.py");
    let source_png = repo_root.join("tests/data/rmqr_versions/rmqr_v27_H.png");
    let expected_payload =
        fs::read_to_string(repo_root.join("tests/data/rmqr_versions/rmqr_v27_H.txt"))?;
    let tmp_dir = TempDirGuard::new("sweep_rmqr_wide_v27_diag")?;

    let output = Command::new("python3")
        .arg(&script)
        .args([
            "--quiet-zone-px",
            "60",
            "--radii",
            "0,0.65",
            "--yaws",
            "-30,30",
            "--pitches",
            "-20,0,20",
            "--rolls",
            "135,225",
            "--blurs",
            "0.8,2.4",
            "--qualities",
            "70,25",
            "--noise",
            "10",
            "--glare",
            "40",
            "--max-samples",
            "16",
        ])
        .arg(&source_png)
        .arg(tmp_dir.path())
        .output()?;

    assert!(
        output.status.success(),
        "sweep_rmqr.py failed (status={:?}):\nstdout: {}\nstderr: {}",
        output.status,
        String::from_utf8_lossy(&output.stdout),
        String::from_utf8_lossy(&output.stderr)
    );

    let manifest = GroundTruthManifest::load(&tmp_dir.path().join("ground_truth.json"))?;
    assert_eq!(manifest.samples.len(), 16);
    assert_eq!(manifest.ecc_level.as_deref(), Some("H"));
    assert_eq!(manifest.expected_ecc_code(), Some(1));

    // Act
    let mut failures = Vec::new();
    for sample in &manifest.samples {
        let img_path = tmp_dir.path().join(&sample.filename);
        let luma = image::open(&img_path)?.to_luma8();
        let mut prepared = PreparedImage::prepare(luma);

        let mut decoded = false;
        for grid in prepared.detect_rmqr_grids() {
            if let Ok((meta, content)) = grid.decode()
                && content == expected_payload
                && manifest.expected_ecc_code().is_none_or(|e| e == meta.ecc_level)
            {
                decoded = true;
                break;
            }
        }

        if !decoded {
            let gt_outcome = try_decode_with_ground_truth(&prepared, &manifest, sample);
            failures.push(format!(
                "#{} {} (radius={}, yaw={}, pitch={}, roll={}, blur={}, q={}, gt_decode={:?})",
                sample.id,
                sample.filename,
                sample.params.radius_ratio,
                sample.params.yaw_deg,
                sample.params.pitch_deg,
                sample.params.roll_deg,
                sample.params.blur_sigma,
                sample.params.jpeg_quality,
                gt_outcome,
            ));
        }
    }

    // Assert
    assert!(
        failures.is_empty(),
        "{}/{} wide diagonal v27 samples failed to decode:\n{}",
        failures.len(),
        manifest.samples.len(),
        failures.join("\n")
    );

    Ok(())
}
