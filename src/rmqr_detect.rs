//! rMQR (Rectangular Micro QR Code) finder pattern detection
use crate::{
    geometry::Perspective,
    identify::Point,
    prepare::{ImageBuffer, PreparedImage},
    rmqr_version_db::{RMQR_VERSION_DATA, correct_rmqr_format_pattern, extract_format_data},
};

// ============================================================================
// CONFIGURABLE PARAMETERS
// ============================================================================

/// An rMQR finder pattern detected in an image
#[derive(Debug, Clone)]
pub struct RmqrFinderPattern {
    /// The 4 corners of the finder pattern
    pub corners: [Point; 4],
    /// The center point of the finder pattern
    pub center: Point,
    /// The local perspective of the pattern (maps 0.0..7.0 to the 7x7 finder extent)
    pub c: Perspective,
    /// Whether this is the main finder (true) or sub-finder (false)
    pub is_main_finder: bool,
    /// Estimated module size
    pub module_size: f64,
}

/// An rMQR finder sub-pattern (bottom-right corner)
#[derive(Debug, Clone)]
pub struct RmqrSubPattern {
    /// The 4 corners of the sub-pattern
    pub corners: [Point; 4],
    /// The center point
    pub center: Point,
    /// Estimated module size
    pub module_size: f64,
}

/// A detected rMQR code region
#[derive(Debug, Clone)]
pub struct RmqrRegion {
    /// Main finder pattern (top-left)
    pub main_finder: RmqrFinderPattern,
    /// Sub finder pattern (bottom-right)
    pub sub_finder: Option<RmqrSubPattern>,
    /// Estimated corners of the entire rMQR code [TL, TR, BR, BL]
    pub corners: [Point; 4],
    /// Estimated width in modules
    pub width: usize,
    /// Estimated height in modules
    pub height: usize,
}

pub fn find_rmqr_patterns<S>(
    _img: &mut PreparedImage<S>,
    capstones: &[crate::CapStone],
) -> Vec<RmqrFinderPattern>
where
    S: ImageBuffer,
{
    let mut results = Vec::new();

    crate::debug_log!(
        "[rMQR] Using {} capstones as potential main finder patterns",
        capstones.len()
    );

    for cap in capstones {
        let outer = finder_outer_corners(&cap.corners);
        // Recalculate perspective to ensure it maps 0..7, 0..7 to the continuous outer corners.
        let c = Perspective::create_f64(&outer, 7.0, 7.0).unwrap_or_else(|| cap.c.clone());

        // Recalculate center based on this 7x7 mapping
        let p_center = c.map(3.5, 3.5);
        let center = Point { x: p_center.x, y: p_center.y };

        let width_px = (outer[1].0 - outer[0].0).hypot(outer[1].1 - outer[0].1);
        let height_px = (outer[3].0 - outer[0].0).hypot(outer[3].1 - outer[0].1);
        let mod_size = ((width_px + height_px) / 2.0) / 7.0;

        let main_finder = RmqrFinderPattern {
            corners: cap.corners,
            center,
            c,
            is_main_finder: true,
            module_size: mod_size,
        };
        results.push(main_finder);
    }

    results
}

pub fn match_rmqr_patterns<S>(
    img: &PreparedImage<S>,
    patterns: &[RmqrFinderPattern],
) -> Vec<RmqrRegion>
where
    S: ImageBuffer,
{
    let mut regions = Vec::new();

    for main in patterns {
        if !main.is_main_finder {
            continue;
        }

        crate::debug_log!(
            "[rMQR Detect] Processing finder at ({},{}) with corners: TL({},{}), TR({},{}), BR({},{}), BL({},{})",
            main.center.x,
            main.center.y,
            main.corners[0].x,
            main.corners[0].y,
            main.corners[1].x,
            main.corners[1].y,
            main.corners[2].x,
            main.corners[2].y,
            main.corners[3].x,
            main.corners[3].y
        );

        // 1. Probe Format Info in all 4 rotations
        let candidates = probe_format_info_multidir(img, main);

        if candidates.is_empty() {
            crate::debug_log!(
                "[rMQR] No valid format info found around capstone at ({},{})",
                main.center.x,
                main.center.y
            );
        }

        for (width, height, rotation_idx) in candidates {
            crate::debug_log!(
                "[rMQR] Main Finder implies Version: {}x{} (Rotation: {})",
                width,
                height,
                rotation_idx
            );

            // 2. Compute the correctly-oriented perspective for this rotation
            // The finder corners are [TL, TR, BR, BL] in the ORIGINAL image orientation.
            // After rotation, we need to map these to the rMQR coordinate system.
            //
            // rMQR coordinate system after rotation:
            // - (0, 0) is top-left of the code
            // - X increases to the right (width direction)
            // - Y increases downward (height direction)

            let rotated_corners = get_rotated_corners(&main.corners, rotation_idx);

            crate::debug_log!(
                "[rMQR Detect] Rotated corners (rot={}): TL({},{}), TR({},{}), BR({},{}), BL({},{})",
                rotation_idx,
                rotated_corners[0].x,
                rotated_corners[0].y,
                rotated_corners[1].x,
                rotated_corners[1].y,
                rotated_corners[2].x,
                rotated_corners[2].y,
                rotated_corners[3].x,
                rotated_corners[3].y
            );

            let outer = finder_outer_corners(&rotated_corners);

            // Unit vector in X direction (per module)
            let ux = (outer[1].0 - outer[0].0) / 7.0;
            let uy = (outer[1].1 - outer[0].1) / 7.0;

            // Unit vector in Y direction (per module)
            let vx = (outer[3].0 - outer[0].0) / 7.0;
            let vy = (outer[3].1 - outer[0].1) / 7.0;

            if ux.hypot(uy) < f64::EPSILON || vx.hypot(vy) < f64::EPSILON {
                crate::debug_log!(
                    "[rMQR Detect] Degenerate finder vectors for rotation {}",
                    rotation_idx
                );
                continue;
            }

            crate::debug_log!(
                "[rMQR Detect] Unit vectors: u=({:.3}, {:.3}), v=({:.3}, {:.3})",
                ux,
                uy,
                vx,
                vy
            );

            // Extrapolate to full grid corners using noise-damped projective transform
            // from the 7x7 finder (falls back smoothly to affine on tiny finders where
            // pixel quantization dominates projective terms).
            let width_f = width as f64;
            let height_f = height as f64;
            let (origin_x, origin_y) = outer[0];
            let init_persp = damped_finder_perspective(&outer, width, height);

            let map_corner_affine = |u: f64, v: f64| -> (f64, f64) {
                (origin_x + u * ux + v * vx, origin_y + u * uy + v * vy)
            };
            let map_corner_proj = |u: f64, v: f64| -> (f64, f64) {
                if let Some(ref p) = init_persp { p.map_f64(u, v) } else { map_corner_affine(u, v) }
            };

            // Validate corners are reasonable: on wide foreshortened diagonal symbols
            // (e.g. 139-module rMQR at yaw ±30°, roll 45°/135°/225°), damped extrapolation
            // from the 7x7 main finder can overshoot the image border by up to ~35% of the
            // symbol width even when the real foreshortened far end lies inside the frame.
            // Scale the corner margin with symbol width while requiring the symbol midpoint
            // to lie inside the image bounds. If `init_persp` over-expands due to noisy
            // negative `g` on a scratched finder, fall back to affine corner projection.
            let img_w = i32::try_from(img.width()).unwrap_or(i32::MAX);
            let img_h = i32::try_from(img.height()).unwrap_or(i32::MAX);
            let margin = trunc_to_i32(main.module_size * (width_f * 0.40).max(10.0));

            let make_and_validate = |quad_f: [(f64, f64); 4]| -> Option<[Point; 4]> {
                let mid_x = (quad_f[0].0 + quad_f[1].0 + quad_f[2].0 + quad_f[3].0) * 0.25;
                let mid_y = (quad_f[0].1 + quad_f[1].1 + quad_f[2].1 + quad_f[3].1) * 0.25;
                let midpoint_in_bounds = mid_x >= 0.0
                    && mid_x <= img.width() as f64
                    && mid_y >= 0.0
                    && mid_y <= img.height() as f64;
                if !midpoint_in_bounds {
                    return None;
                }
                let pts = [
                    Point { x: round_to_i32(quad_f[0].0), y: round_to_i32(quad_f[0].1) },
                    Point { x: round_to_i32(quad_f[1].0), y: round_to_i32(quad_f[1].1) },
                    Point { x: round_to_i32(quad_f[2].0), y: round_to_i32(quad_f[2].1) },
                    Point { x: round_to_i32(quad_f[3].0), y: round_to_i32(quad_f[3].1) },
                ];
                let ok = pts.iter().all(|c| {
                    c.x >= -margin
                        && c.x <= img_w.saturating_add(margin)
                        && c.y >= -margin
                        && c.y <= img_h.saturating_add(margin)
                });
                ok.then_some(pts)
            };

            let proj_quad_f = [
                map_corner_proj(0.0, 0.0),
                map_corner_proj(width_f, 0.0),
                map_corner_proj(width_f, height_f),
                map_corner_proj(0.0, height_f),
            ];
            let affine_quad_f = [
                map_corner_affine(0.0, 0.0),
                map_corner_affine(width_f, 0.0),
                map_corner_affine(width_f, height_f),
                map_corner_affine(0.0, height_f),
            ];

            let (corners, use_affine) = if let Some(pts) = make_and_validate(proj_quad_f) {
                (pts, false)
            } else if let Some(pts) = make_and_validate(affine_quad_f) {
                (pts, true)
            } else {
                crate::debug_log!(
                    "[rMQR] Rotation {} produces invalid corners, skipping",
                    rotation_idx
                );
                continue;
            };

            crate::debug_log!(
                "[rMQR] Corners for rotation {}: TL({},{}), TR({},{}), BR({},{}), BL({},{})",
                rotation_idx,
                corners[0].x,
                corners[0].y,
                corners[1].x,
                corners[1].y,
                corners[2].x,
                corners[2].y,
                corners[3].x,
                corners[3].y
            );

            // 4. Predict Sub-Finder Location using the same transform
            // Sub-finder is near bottom-right, centered around (width - 2.5, height - 2.5)
            let (sub_x, sub_y) = if use_affine {
                map_corner_affine(width_f - 2.5, height_f - 2.5)
            } else {
                map_corner_proj(width_f - 2.5, height_f - 2.5)
            };

            crate::debug_log!("[rMQR] Sub-finder Estimation: ({:.2}, {:.2})", sub_x, sub_y);
            let virtual_sub = create_virtual_sub_pattern(sub_x, sub_y, main.module_size);

            let rot_persp =
                Perspective::create_f64(&outer, 7.0, 7.0).unwrap_or_else(|| main.c.clone());
            let rot_center = rot_persp.map(3.5, 3.5);
            let rotated_main = RmqrFinderPattern {
                corners: rotated_corners,
                center: rot_center,
                c: rot_persp,
                is_main_finder: true,
                module_size: main.module_size,
            };

            let region = RmqrRegion {
                main_finder: rotated_main,
                sub_finder: Some(virtual_sub),
                corners,
                width,
                height,
            };
            regions.push(region);
        }
    }

    deduplicate_regions(regions)
}

/// Fallback region matcher that recovers the rMQR version from **Copy 2** of the
/// 18-bit format information located adjacent to the 5x5 sub-finder (ISO/IEC 23941).
///
/// Invoked only when Copy 1 (next to the 7x7 main finder) fails to produce a valid
/// grid — e.g. when scratches, glare, or shadows damage `>= 4` bits of Copy 1 while
/// the sub-finder and Copy 2 remain readable.
pub(crate) fn match_rmqr_patterns_via_sub_finder<S>(
    img: &PreparedImage<S>,
    patterns: &[RmqrFinderPattern],
) -> Vec<RmqrRegion>
where
    S: ImageBuffer,
{
    // Exact ISO/IEC 23941 Copy-2 bit offsets `(du, dv)` relative to the 5x5 sub-finder
    // center `(W - 2.5, H - 2.5)`, matching `read_format_from_sub_finder` bit order.
    const SUB_FORMAT_OFFSETS: [(f64, f64); 18] = [
        (0.0, -3.0),
        (-1.0, -3.0),
        (-2.0, -3.0),
        (-3.0, 1.0),
        (-3.0, 0.0),
        (-3.0, -1.0),
        (-3.0, -2.0),
        (-3.0, -3.0),
        (-4.0, 1.0),
        (-4.0, 0.0),
        (-4.0, -1.0),
        (-4.0, -2.0),
        (-4.0, -3.0),
        (-5.0, 1.0),
        (-5.0, 0.0),
        (-5.0, -1.0),
        (-5.0, -2.0),
        (-5.0, -3.0),
    ];

    let img_w = img.width() as f64;
    let img_h = img.height() as f64;
    let img_w_i32 = i32::try_from(img.width()).unwrap_or(i32::MAX);
    let img_h_i32 = i32::try_from(img.height()).unwrap_or(i32::MAX);
    let mut regions: Vec<RmqrRegion> = Vec::new();

    // Cap to top 4 candidate main finders (already quality-ranked by bridged detector)
    // so worst-case Copy-2 scanning stays fast even on heavily cluttered/scratched images.
    for main in patterns.iter().filter(|p| p.is_main_finder).take(4) {
        for rot in 0..4usize {
            let rotated_corners = get_rotated_corners(&main.corners, rot);
            let outer = finder_outer_corners(&rotated_corners);
            let ux = (outer[1].0 - outer[0].0) / 7.0;
            let uy = (outer[1].1 - outer[0].1) / 7.0;
            let vx = (outer[3].0 - outer[0].0) / 7.0;
            let vy = (outer[3].1 - outer[0].1) / 7.0;
            let ms = (ux.hypot(uy) + vx.hypot(vy)) * 0.5;
            if ms < 2.0 {
                continue;
            }
            let det = ux * vy - uy * vx;
            if det.abs() < f64::EPSILON {
                continue;
            }

            // Skip rotations pointing immediately off-canvas (even minimum width 27 won't fit).
            let min_sub_x = outer[0].0 + 18.0 * ux + 4.5 * vx;
            let min_sub_y = outer[0].1 + 18.0 * uy + 4.5 * vy;
            if min_sub_x < 0.0 || min_sub_y < 0.0 || min_sub_x >= img_w || min_sub_y >= img_h {
                continue;
            }

            // Skip quiet-zone rotations: require at least a few dark pixels in the
            // symbol body directly to the right of the main finder (`u in 8..13, v in 0..6`).
            let mut body_dark = 0u32;
            for col in 8..=12 {
                for row in 0..=5 {
                    let px = outer[0].0 + (col as f64 + 0.5) * ux + (row as f64 + 0.5) * vx;
                    let py = outer[0].1 + (col as f64 + 0.5) * uy + (row as f64 + 0.5) * vy;
                    if get_pixel_safe(img, px, py) != 0 {
                        body_dark += 1;
                    }
                }
            }
            if body_dark < 3 {
                continue;
            }

            // Scan the `+u` corridor for candidate 5x5 sub-finders across scales.
            #[derive(Clone, Copy)]
            struct SubHit {
                score: f64,
                x: f64,
                y: f64,
                su: (f64, f64),
                sv: (f64, f64),
            }
            let mut sub_hits: Vec<SubHit> = Vec::new();
            for scale in [1.0f64, 0.78, 0.65, 1.25] {
                let su = (ux * scale, uy * scale);
                let sv = (vx * scale, vy * scale);
                let scaled_ms = ms * scale;
                if scaled_ms < 2.0 {
                    continue;
                }
                let mut iu = 36i32; // u = 18.0 ..= 145.0 in 0.5-module steps
                while iu <= 290 {
                    let u = f64::from(iu) * 0.5;
                    let mut iv = 7i32; // v = 3.5 ..= 16.5 in 0.5-module steps
                    while iv <= 33 {
                        let v = f64::from(iv) * 0.5;
                        let px = outer[0].0 + u * ux + v * vx;
                        let py = outer[0].1 + u * uy + v * vy;
                        if px >= 0.0
                            && py >= 0.0
                            && px < img_w
                            && py < img_h
                            && get_pixel_safe(img, px, py) != 0
                        {
                            let s = crate::rmqr_grid::score_sub_finder_fast(
                                img, px, py, su, sv, scaled_ms,
                            );
                            if s >= 0.78 {
                                sub_hits.push(SubHit { score: s, x: px, y: py, su, sv });
                            }
                        }
                        iv += 1;
                    }
                    iu += 1;
                }
                if sub_hits.iter().any(|h| h.score >= 0.94) {
                    break;
                }
            }

            sub_hits.sort_by(|a, b| b.score.total_cmp(&a.score));
            let min_sep = ms * 3.0;
            let mut peaks: Vec<SubHit> = Vec::with_capacity(6);
            for hit in sub_hits {
                if peaks.iter().any(|p| (hit.x - p.x).hypot(hit.y - p.y) < min_sep) {
                    continue;
                }
                peaks.push(hit);
                if peaks.len() >= 6 {
                    break;
                }
            }

            // Probe Copy 2 next to each matched 5x5 sub-finder peak.
            for peak in peaks {
                let (cx, cy) = crate::rmqr_grid::find_black_centroid_oriented(
                    img, peak.x, peak.y, peak.su, peak.sv,
                );

                let read_copy2 = |su: (f64, f64), sv: (f64, f64), ox: f64, oy: f64| -> u32 {
                    let mut bits = 0u32;
                    for &(du, dv) in &SUB_FORMAT_OFFSETS {
                        let bu = du + ox;
                        let bv = dv + oy;
                        let mut black = 0u32;
                        for &(su_off, sv_off) in
                            &[(0.0, 0.0), (-0.2, 0.0), (0.2, 0.0), (0.0, -0.2), (0.0, 0.2)]
                        {
                            let px = cx + (bu + su_off) * su.0 + (bv + sv_off) * sv.0;
                            let py = cy + (bu + su_off) * su.1 + (bv + sv_off) * sv.1;
                            black += u32::from(get_pixel_safe(img, px, py) != 0);
                        }
                        bits = (bits << 1) | u32::from(black >= 3);
                    }
                    bits
                };

                let mut matched_versions: Vec<(u32, f64, usize, usize)> = Vec::new();
                let dx = cx - outer[0].0;
                let dy = cy - outer[0].1;
                let u_est = (dx * vy - dy * vx) / det;
                let v_est = (ux * dy - uy * dx) / det;
                if u_est <= 10.0 || v_est <= 2.0 {
                    continue;
                }

                let geom_err = |w: usize, h: usize| -> f64 {
                    let uw = (w as f64 - 2.5).max(1.0);
                    let vh = (h as f64 - 2.5).max(1.0);
                    (u_est / uw).ln().abs() + (v_est / vh).ln().abs()
                };

                // Probe both isotropic and anisotropic `u`-scale adjustments to handle
                // cylindrical/yaw foreshortening at the right edge across Copy 2 (`du = -5..0`).
                const SCALE_PAIRS: [(f64, f64); 7] = [
                    (1.0, 1.0),
                    (0.85, 1.0),
                    (0.72, 1.0),
                    (1.15, 1.0),
                    (0.90, 0.90),
                    (1.10, 1.10),
                    (0.80, 1.10),
                ];
                for &(su_adj, sv_adj) in &SCALE_PAIRS {
                    let su = (peak.su.0 * su_adj, peak.su.1 * su_adj);
                    let sv = (peak.sv.0 * sv_adj, peak.sv.1 * sv_adj);
                    for &(ox, oy) in
                        &[(0.0, 0.0), (-0.25, 0.0), (0.25, 0.0), (0.0, -0.25), (0.0, 0.25)]
                    {
                        let raw_bits = read_copy2(su, sv, ox, oy);
                        if let Some(corrected) = correct_rmqr_format_pattern(raw_bits, true) {
                            let dist = (raw_bits ^ corrected).count_ones();
                            if dist <= 3 {
                                let data_val = extract_format_data(corrected, true);
                                let v_idx = (data_val & 0x1F) as usize;
                                if let Some(info) = RMQR_VERSION_DATA.get(v_idx) {
                                    let ge = geom_err(info.width, info.height);
                                    if let Some(existing) = matched_versions
                                        .iter_mut()
                                        .find(|(_, _, w, h)| *w == info.width && *h == info.height)
                                    {
                                        if dist < existing.0 {
                                            existing.0 = dist;
                                        }
                                    } else {
                                        matched_versions.push((dist, ge, info.width, info.height));
                                    }
                                }
                            }
                        }
                    }
                    if matched_versions.iter().any(|&(d, _, _, _)| d == 0) {
                        break;
                    }
                }

                // If Copy 2 also suffered heavy scratch damage (no dist <= 1 match) on a
                // high-confidence 5x5 sub-finder, add the 2 geometrically closest `(W, H)`
                // versions by `(u_est, v_est)` log-ratio distance for structural verification.
                if peak.score >= 0.80 && !matched_versions.iter().any(|&(d, _, _, _)| d <= 1) {
                    let mut by_geom: Vec<(f64, usize, usize)> = RMQR_VERSION_DATA
                        .iter()
                        .map(|info| (geom_err(info.width, info.height), info.width, info.height))
                        .collect();
                    by_geom.sort_by(|a, b| a.0.total_cmp(&b.0));
                    for (ge, w, h) in by_geom.into_iter().take(2) {
                        if !matched_versions.iter().any(|&(_, _, ew, eh)| ew == w && eh == h) {
                            matched_versions.push((4, ge, w, h));
                        }
                    }
                }

                matched_versions.sort_by(|a, b| a.0.cmp(&b.0).then_with(|| a.1.total_cmp(&b.1)));

                for (dist, _, width, height) in matched_versions.into_iter().take(3) {
                    let width_f = width as f64;
                    let height_f = height as f64;
                    if !(width_f * 0.45..=width_f * 1.85).contains(&u_est)
                        || !(height_f * 0.35..=height_f * 2.0).contains(&v_est)
                    {
                        continue;
                    }

                    crate::debug_log!(
                        "[rMQR] Copy-2 sub-finder recovery matched {}x{} (rot={}, dist={}, sub=({:.1},{:.1}), score={:.3})",
                        width,
                        height,
                        rot,
                        dist,
                        cx,
                        cy,
                        peak.score
                    );

                    let margin = trunc_to_i32(ms * (width_f * 0.40).max(10.0));
                    let corners = [
                        Point { x: round_to_i32(outer[0].0), y: round_to_i32(outer[0].1) },
                        Point {
                            x: round_to_i32(outer[0].0 + width_f * ux),
                            y: round_to_i32(outer[0].1 + width_f * uy),
                        },
                        Point {
                            x: round_to_i32(outer[0].0 + width_f * ux + height_f * vx),
                            y: round_to_i32(outer[0].1 + width_f * uy + height_f * vy),
                        },
                        Point {
                            x: round_to_i32(outer[0].0 + height_f * vx),
                            y: round_to_i32(outer[0].1 + height_f * vy),
                        },
                    ];
                    let ok = corners.iter().all(|c| {
                        c.x >= -margin
                            && c.x <= img_w_i32.saturating_add(margin)
                            && c.y >= -margin
                            && c.y <= img_h_i32.saturating_add(margin)
                    });
                    if !ok {
                        continue;
                    }

                    let rot_persp =
                        Perspective::create_f64(&outer, 7.0, 7.0).unwrap_or_else(|| main.c.clone());
                    let rot_center = rot_persp.map(3.5, 3.5);
                    let rotated_main = RmqrFinderPattern {
                        corners: rotated_corners,
                        center: rot_center,
                        c: rot_persp,
                        is_main_finder: true,
                        module_size: ms,
                    };
                    let virtual_sub = create_virtual_sub_pattern(cx, cy, ms);
                    regions.push(RmqrRegion {
                        main_finder: rotated_main,
                        sub_finder: Some(virtual_sub),
                        corners,
                        width,
                        height,
                    });
                }
            }
        }
    }

    deduplicate_regions(regions)
}

/// Probe format info in all 4 rotations, return (width, height, rotation_index) for valid ones
fn probe_format_info_multidir<S>(
    img: &PreparedImage<S>,
    finder: &RmqrFinderPattern,
) -> Vec<(usize, usize, usize)>
where
    S: ImageBuffer,
{
    const PROBE_SEQUENCE: [(usize, usize); 18] = [
        (11, 3),
        (11, 2),
        (11, 1),
        (10, 5),
        (10, 4),
        (10, 3),
        (10, 2),
        (10, 1),
        (9, 5),
        (9, 4),
        (9, 3),
        (9, 2),
        (9, 1),
        (8, 5),
        (8, 4),
        (8, 3),
        (8, 2),
        (8, 1),
    ];

    let mut candidates: Vec<(usize, usize, usize, u32)> = Vec::new();

    for rotation in 0..4 {
        let rot_corners = get_rotated_corners(&finder.corners, rotation);
        let outer = finder_outer_corners(&rot_corners);

        // Unit vectors per module (finder is 7x7)
        let ux = (outer[1].0 - outer[0].0) / 7.0;
        let uy = (outer[1].1 - outer[0].1) / 7.0;
        let vx = (outer[3].0 - outer[0].0) / 7.0;
        let vy = (outer[3].1 - outer[0].1) / 7.0;
        let (origin_x, origin_y) = outer[0];

        // Sample using projective mapping when the 7x7 homography is well-conditioned
        // across the adjacent format region (cols 0..12, rows 0..6), and fall back to
        // linear extrapolation if projective sampling yields no match.
        let proj_persp = damped_finder_perspective(&outer, 12, 6);
        let sample_bits = |use_proj: bool| -> (u32, (f64, f64), (f64, f64)) {
            let mut bits = 0u32;
            let mut first_pos = (0.0, 0.0);
            let mut last_pos = (0.0, 0.0);
            for (i, &(col, row)) in PROBE_SEQUENCE.iter().enumerate() {
                let tx = col as f64 + 0.5;
                let ty = row as f64 + 0.5;
                let (px, py) = if use_proj && let Some(ref c) = proj_persp {
                    c.map_f64(tx, ty)
                } else {
                    (origin_x + tx * ux + ty * vx, origin_y + tx * uy + ty * vy)
                };
                if i == 0 {
                    first_pos = (px, py);
                }
                if i == PROBE_SEQUENCE.len() - 1 {
                    last_pos = (px, py);
                }
                let val = get_pixel_safe(img, px, py);
                bits = (bits << 1) | val;
            }
            (bits, first_pos, last_pos)
        };

        let (proj_bits, first_probe_pos, last_probe_pos) = sample_bits(proj_persp.is_some());

        crate::debug_log!(
            "[rMQR] Rot {}: First(11,3)@({:.1},{:.1}) Last(8,1)@({:.1},{:.1}) Bits:{:05X} u=({:.2},{:.2}) v=({:.2},{:.2})",
            rotation,
            first_probe_pos.0,
            first_probe_pos.1,
            last_probe_pos.0,
            last_probe_pos.1,
            proj_bits,
            ux,
            uy,
            vx,
            vy
        );

        let mut push_match = |raw_bits: u32, label: &str| -> Option<u32> {
            if let Some(corrected) = correct_rmqr_format_pattern(raw_bits, false) {
                let data = extract_format_data(corrected, false);
                let version_idx = (data & 0x1F) as usize;
                let hamming = (raw_bits ^ corrected).count_ones();
                if let Some(info) = RMQR_VERSION_DATA.get(version_idx) {
                    if let Some(existing) = candidates
                        .iter_mut()
                        .find(|c| c.0 == info.width && c.1 == info.height && c.2 == rotation)
                    {
                        existing.3 = existing.3.min(hamming);
                    } else {
                        crate::debug_log!(
                            "[rMQR] Rot {} ({}) matched version {} ({}x{}), raw={:05X} corrected={:05X} (dist={})",
                            rotation,
                            label,
                            version_idx,
                            info.width,
                            info.height,
                            raw_bits,
                            corrected,
                            hamming
                        );
                        candidates.push((info.width, info.height, rotation, hamming));
                    }
                    return Some(hamming);
                }
            }
            None
        };

        let mut best_rot_dist =
            push_match(proj_bits, if proj_persp.is_some() { "proj" } else { "linear" });

        // If projective sampling found no exact/1-bit match, also check linear extrapolation
        if proj_persp.is_some() && best_rot_dist.is_none_or(|d| d >= 2) {
            let (lin_bits, _, _) = sample_bits(false);
            if lin_bits != proj_bits
                && let Some(d) = push_match(lin_bits, "linear-fallback")
            {
                best_rot_dist = Some(best_rot_dist.map_or(d, |cur| cur.min(d)));
            }
        }

        // Under heavy blur or ink gain, the 7x7 finder outer corners expand slightly,
        // overestimating `(ux, uy)` and shifting the adjacent format columns (8..11)
        // by ~0.3-0.5 modules (which can miss completely or hit a dist=2/3 false BCH match).
        // When the separator column (col 7) is predominantly white, retry with small
        // scale/offset adjustments and 5-point majority voting.
        if best_rot_dist.is_none_or(|d| d >= 2) {
            let sep_white = (1..6)
                .filter(|&row| {
                    let tx = 7.5;
                    let ty = row as f64 + 0.5;
                    let px = origin_x + tx * ux + ty * vx;
                    let py = origin_y + tx * uy + ty * vy;
                    get_pixel_safe(img, px, py) == 0
                })
                .count();

            if sep_white >= 3 {
                const OFFSETS_5: [(f64, f64); 5] =
                    [(0.0, 0.0), (-0.20, 0.0), (0.20, 0.0), (0.0, -0.20), (0.0, 0.20)];
                let mut best_fallback: Option<(u32, u32)> = None; // (hamming, raw_bits)

                for &u_scale in &[0.94f64, 1.0, 1.06, 0.88, 1.12] {
                    for &du_off in &[-0.35f64, 0.0, 0.35] {
                        for &dv_off in &[-0.35f64, 0.0, 0.35] {
                            let mut bits = 0u32;
                            for &(col, row) in &PROBE_SEQUENCE {
                                let tx = (col as f64 + 0.5) * u_scale + du_off;
                                let ty = (row as f64 + 0.5) + dv_off;
                                let mut dark = 0u32;
                                for &(ou, ov) in &OFFSETS_5 {
                                    let px = origin_x + (tx + ou) * ux + (ty + ov) * vx;
                                    let py = origin_y + (tx + ou) * uy + (ty + ov) * vy;
                                    dark += get_pixel_safe(img, px, py);
                                }
                                bits = (bits << 1) | u32::from(dark >= 3);
                            }
                            if let Some(corrected) = correct_rmqr_format_pattern(bits, false) {
                                let hamming = (bits ^ corrected).count_ones();
                                if hamming <= 2 && best_fallback.is_none_or(|(h, _)| hamming < h) {
                                    best_fallback = Some((hamming, bits));
                                }
                            }
                        }
                    }
                }

                if let Some((h, best_bits)) = best_fallback
                    && best_rot_dist.is_none_or(|d| h < d)
                {
                    let _ = push_match(best_bits, "shifted-fallback");
                }
            }
        }
    }

    // Prioritize exact (0-error) format matches ahead of higher-distance BCH matches.
    candidates.sort_by_key(|&(_, _, _, dist)| dist);
    candidates.into_iter().map(|(w, h, rot, _)| (w, h, rot)).collect()
}

/// Build a perspective transform from the 7x7 finder outer corners `[TL, TR, BR, BL]`
/// with Wiener shrinkage on its projective terms `(c[6], c[7])`.
///
/// On large finders with real perspective foreshortening, the projective signal exceeds
/// pixel quantization noise and is preserved almost untouched. On small finders (e.g.
/// 2-3 px/module), corner quantization noise is smoothly damped toward affine so
/// long-range extrapolation (up to 139 modules) cannot blow up near a singularity.
pub(crate) fn damped_finder_perspective(
    outer: &[(f64, f64); 4],
    width: usize,
    height: usize,
) -> Option<Perspective> {
    let raw = Perspective::create_f64(outer, 7.0, 7.0)?;

    let u_finder_px = (outer[1].0 - outer[0].0).hypot(outer[1].1 - outer[0].1);
    let v_finder_px = (outer[3].0 - outer[0].0).hypot(outer[3].1 - outer[0].1);
    if u_finder_px < 1.0 || v_finder_px < 1.0 {
        return None;
    }

    // Corner quantization noise (~1.5px) relative to finder edge length, plus
    // leverage amplification when extrapolating across a wide/tall symbol.
    let width_f = width as f64;
    let height_f = height as f64;
    let sigma_u = 1.5 / u_finder_px;
    let sigma_v = 1.5 / v_finder_px;
    let far_noise_u = sigma_u * (width_f / 7.0);
    let far_noise_v = sigma_v * (height_f / 7.0);

    let p_u = raw.0[6] * 7.0;
    let p_v = raw.0[7] * 7.0;
    let snr_u = (p_u * p_u) / (p_u * p_u + (1.5 * sigma_u).powi(2));
    let snr_v = (p_v * p_v) / (p_v * p_v + (1.5 * sigma_v).powi(2));
    let far_damp_u = 1.0 / (1.0 + (far_noise_u / 0.25).powi(2));
    let far_damp_v = 1.0 / (1.0 + (far_noise_v / 0.25).powi(2));
    let w_u = snr_u * far_damp_u;
    let w_v = snr_v * far_damp_v;

    let mut g = (p_u * w_u) / 7.0;
    let mut h = (p_v * w_v) / 7.0;

    // Ensure full-symbol corner denominators stay safely bounded within [0.35, 3.0]
    let max_g_pos = 1.8 / width_f.max(1.0);
    let max_g_neg = -0.55 / width_f.max(1.0);
    let max_h_pos = 1.8 / height_f.max(1.0);
    let max_h_neg = -0.55 / height_f.max(1.0);
    g = g.clamp(max_g_neg, max_g_pos);
    h = h.clamp(max_h_neg, max_h_pos);

    let d_br = 1.0 + g * width_f + h * height_f;
    if !(0.35..=3.2).contains(&d_br) {
        let scale = 0.5;
        g *= scale;
        h *= scale;
    }

    // Exact homography passing through outer[0]=(0,0), outer[1]=(7,0), outer[3]=(0,7)
    // with projective denominator 1 + g*u + h*v.
    let (x0, y0) = outer[0];
    let (x1, y1) = outer[1];
    let (x3, y3) = outer[3];
    let d1 = 1.0 + 7.0 * g;
    let d3 = 1.0 + 7.0 * h;

    Some(Perspective([
        (x1 * d1 - x0) / 7.0,
        (x3 * d3 - x0) / 7.0,
        x0,
        (y1 * d1 - y0) / 7.0,
        (y3 * d3 - y0) / 7.0,
        y0,
        g,
        h,
    ]))
}

/// Convert inclusive pixel-index corners `[TL, TR, BR, BL]` of the 7x7 finder
/// into continuous outer-boundary coordinates in pixel space.
///
/// Capstone corners are reported as inclusive integer pixel indices of the extreme
/// dark pixels. Each pixel `(ix, iy)` spans `[ix, ix + 1) x [iy, iy + 1)` with
/// center `(ix + 0.5, iy + 0.5)`, which is inset by 0.5px from the outer edge of
/// the finder along both local axes. Expanding outward by 0.5px along each corner's
/// adjacent edges recovers the exact 7-module span even under shear and perspective.
pub(crate) fn finder_outer_corners(corners: &[Point; 4]) -> [(f64, f64); 4] {
    let c = corners.map(|p| (f64::from(p.x) + 0.5, f64::from(p.y) + 0.5));
    let unit = |a: (f64, f64), b: (f64, f64)| -> (f64, f64) {
        let dx = b.0 - a.0;
        let dy = b.1 - a.1;
        let len = dx.hypot(dy);
        if len > f64::EPSILON { (dx / len, dy / len) } else { (0.0, 0.0) }
    };

    let top = unit(c[0], c[1]);
    let bot = unit(c[3], c[2]);
    let left = unit(c[0], c[3]);
    let right = unit(c[1], c[2]);

    [
        (c[0].0 - 0.5 * top.0 - 0.5 * left.0, c[0].1 - 0.5 * top.1 - 0.5 * left.1),
        (c[1].0 + 0.5 * top.0 - 0.5 * right.0, c[1].1 + 0.5 * top.1 - 0.5 * right.1),
        (c[2].0 + 0.5 * bot.0 + 0.5 * right.0, c[2].1 + 0.5 * bot.1 + 0.5 * right.1),
        (c[3].0 - 0.5 * bot.0 + 0.5 * left.0, c[3].1 - 0.5 * bot.1 + 0.5 * left.1),
    ]
}

/// Rotate the corner array to match different orientations
/// corners input: [TL, TR, BR, BL] in original image
///
/// The rotation reorders corners so that after rotation:
/// - corners[0] is the new top-left
/// - corners[1] is the new top-right
/// - etc.
fn get_rotated_corners(corners: &[Point; 4], rotation: usize) -> [Point; 4] {
    match rotation {
        0 => [corners[0], corners[1], corners[2], corners[3]],
        1 => [corners[3], corners[0], corners[1], corners[2]], // 90° CW
        2 => [corners[2], corners[3], corners[0], corners[1]], // 180°
        3 => [corners[1], corners[2], corners[3], corners[0]], // 270° CW (90° CCW)
        _ => *corners,
    }
}

#[inline]
#[expect(
    clippy::cast_possible_truncation,
    reason = "image-space coordinates and margins are bounded within i32 range"
)]
fn round_to_i32(v: f64) -> i32 {
    v.round() as i32
}

#[inline]
#[expect(
    clippy::cast_possible_truncation,
    reason = "image-space margins are bounded within i32 range"
)]
fn trunc_to_i32(v: f64) -> i32 {
    v as i32
}

#[inline]
#[expect(
    clippy::cast_possible_truncation,
    reason = "caller checks non-negative bounds before indexing image pixels"
)]
fn trunc_nonneg_to_usize(v: f64) -> usize {
    v as usize
}

fn get_pixel_safe<S>(img: &PreparedImage<S>, x: f64, y: f64) -> u32
where
    S: ImageBuffer,
{
    if x < 0.0 || y < 0.0 {
        return 0;
    }
    let ix = trunc_nonneg_to_usize(x);
    let iy = trunc_nonneg_to_usize(y);
    if ix >= img.width() || iy >= img.height() {
        return 0;
    }
    if img.get_pixel_byte(ix, iy) != 0 { 1 } else { 0 }
}

fn create_virtual_sub_pattern(x: f64, y: f64, ms: f64) -> RmqrSubPattern {
    let half_sz = round_to_i32(ms * 2.5);
    let cx = round_to_i32(x);
    let cy = round_to_i32(y);

    let corners = [
        Point { x: cx - half_sz, y: cy - half_sz },
        Point { x: cx + half_sz, y: cy - half_sz },
        Point { x: cx + half_sz, y: cy + half_sz },
        Point { x: cx - half_sz, y: cy + half_sz },
    ];

    RmqrSubPattern { corners, center: Point { x: cx, y: cy }, module_size: ms }
}

fn deduplicate_regions(regions: Vec<RmqrRegion>) -> Vec<RmqrRegion> {
    let mut unique = Vec::new();
    for r in regions {
        let is_dup = unique.iter().any(|u: &RmqrRegion| {
            let dist = (r.main_finder.center.x - u.main_finder.center.x).abs()
                + (r.main_finder.center.y - u.main_finder.center.y).abs();
            dist < 10 && r.width == u.width && r.height == u.height
        });
        if !is_dup {
            unique.push(r);
        }
    }
    unique
}

pub fn log_rmqr_detection(patterns: &[RmqrFinderPattern], regions: &[RmqrRegion]) {
    if !crate::debug::is_debug_enabled() {
        return;
    }
    crate::debug_log!(
        "[rMQR] Detection summary: {} patterns, {} regions",
        patterns.len(),
        regions.len()
    );
}
