//! rMQR (Rectangular Micro QR Code) grid handling
//!
//! This module implements pattern-following grid construction.
//! Key principles:
//! - Geometry First: All decoding failures start as geometry failures
//! - Pattern Following: Timing patterns are ground truth, grid derived from them
//! - Piecewise Affine: Wide symbols divided into bands, each with own affine transform
//! - Grayscale Sampling: Binarize only after module sampling

use crate::{
    geometry::Perspective,
    identify::Point,
    prepare::{ImageBuffer, PreparedImage},
    rmqr_decode::RectBitGrid,
    rmqr_detect::{RmqrRegion, damped_finder_perspective, finder_outer_corners},
    rmqr_version_db::get_alignment_positions,
};

// ============================================================================
// CONFIGURABLE PARAMETERS
// ============================================================================

/// Minimum module size in pixels below which we use enhanced sampling
const MIN_MODULE_SIZE_FOR_SIMPLE_SAMPLE: f64 = 15.0;

/// Symbol-space offset for cross sampling inside a module
const SAMPLE_SYMBOL_OFFSET: f64 = 0.22;

/// Band width in modules for piecewise affine grid
const BAND_WIDTH_MODULES: usize = 3;

/// Sub-finder search tolerance multiplier for module size
const SUB_FINDER_SEARCH_RANGE_MODULES: f64 = 8.0;

/// Sub-finder acceptance threshold
const SUB_FINDER_ACCEPTANCE_THRESHOLD: f64 = 0.7;

/// Score threshold above which single-scale sub-finder search is already confident
const SUB_FINDER_HIGH_CONFIDENCE: f64 = 0.88;

/// Minimum normalized structural fitness required to accept a located rMQR grid.
/// Phantom format-probe candidates (e.g. quiet-zone background edges matching BCH
/// within distance 3) typically score below 0.55, while real codes score above 0.75.
const MIN_STRUCTURAL_FITNESS_RATIO: f64 = 0.62;

// ============================================================================
// DATA STRUCTURES
// ============================================================================

/// Local 4-point homography for a column strip `[col_start, col_end]` bounded by
/// detected top/bottom 3x3 alignment pattern pairs (or outer symbol edges).
#[derive(Debug, Clone)]
pub(crate) struct StripHomography {
    pub(crate) col_start: f64,
    pub(crate) col_end: f64,
    pub(crate) v_top: f64,
    pub(crate) perspective: Perspective,
}

impl StripHomography {
    #[inline]
    fn map(&self, u: f64, v: f64) -> (f64, f64) {
        self.perspective.map_f64(u - self.col_start, v - self.v_top)
    }
}

/// A located rMQR grid in an image
#[derive(Debug, Clone)]
pub struct RmqrGridLocation {
    pub width: usize,
    pub height: usize,
    pub perspective: Perspective,
    pub corners: [Point; 4],
    /// Timing column centers extracted from the image (x coordinates in image space)
    pub timing_centers: Vec<f64>,
    /// Module size estimate
    pub module_size: f64,
    /// Band affine transforms for piecewise sampling
    pub bands: Vec<BandTransform>,
    /// Alignment-pattern-anchored piecewise homographies (empty on narrow symbols)
    pub(crate) strips: Vec<StripHomography>,
    /// Normalized structural fitness in `0.0..=1.0` for candidate ranking/filtering
    pub(crate) fitness_ratio: f64,
}

/// Affine transform for a vertical band of the symbol
#[derive(Debug, Clone)]
pub struct BandTransform {
    /// Starting column in symbol space (inclusive)
    pub col_start: usize,
    /// Ending column in symbol space (exclusive)
    pub col_end: usize,
    /// Origin in image space (top-left of band)
    pub origin_x: f64,
    pub origin_y: f64,
    /// Unit vectors for column and row directions
    pub ux: f64,
    pub uy: f64,
    pub vx: f64,
    pub vy: f64,
}

impl BandTransform {
    /// Map symbol coordinates (col, row) to image coordinates (x, y)
    #[inline]
    pub fn map(&self, col: f64, row: f64) -> (f64, f64) {
        let local_col = col - self.col_start as f64;
        let x = self.origin_x + local_col * self.ux + row * self.vx;
        let y = self.origin_y + local_col * self.uy + row * self.vy;
        (x, y)
    }
}

// ============================================================================
// GRID LOCATION CREATION
// ============================================================================

impl RmqrGridLocation {
    /// Create grid using pattern-following landmark matching and corner-based
    /// projective optimization.
    pub fn from_region<S>(img: &PreparedImage<S>, region: &RmqrRegion) -> Option<Self>
    where
        S: ImageBuffer,
    {
        crate::debug_log!(
            "[rMQR Grid] Creating grid {}x{} using PATTERN-FOLLOWING",
            region.width,
            region.height
        );

        let finder_center = region.main_finder.center;
        crate::debug_log!(
            "[rMQR Grid] Main finder center: ({}, {})",
            finder_center.x,
            finder_center.y
        );

        let width_f = region.width as f64;
        let height_f = region.height as f64;
        if width_f <= 0.0 || height_f <= 0.0 {
            return None;
        }

        // STEP 1: Build initial sub-pixel corners and perspective from the rotated 7x7 finder.
        let finder_outer = finder_outer_corners(&region.main_finder.corners);
        let init_persp = damped_finder_perspective(&finder_outer, region.width, region.height)
            .or_else(|| Perspective::create(&region.corners, width_f, height_f))?;

        // Estimate finder module size from the 7x7 outer edges
        let finder_ux = (finder_outer[1].0 - finder_outer[0].0) / 7.0;
        let finder_uy = (finder_outer[1].1 - finder_outer[0].1) / 7.0;
        let finder_vx = (finder_outer[3].0 - finder_outer[0].0) / 7.0;
        let finder_vy = (finder_outer[3].1 - finder_outer[0].1) / 7.0;
        let module_size_est = (finder_ux.hypot(finder_uy) + finder_vx.hypot(finder_vy)) * 0.5;
        if module_size_est <= f64::EPSILON {
            return None;
        }

        // STEP 2: Predict sub-finder center and local Jacobian basis at (W - 2.5, H - 2.5).
        let sub_u = width_f - 2.5;
        let sub_v = height_f - 2.5;
        let affine_sub = (
            finder_outer[0].0 + sub_u * finder_ux + sub_v * finder_vx,
            finder_outer[0].1 + sub_u * finder_uy + sub_v * finder_vy,
        );
        let affine_corners = [
            finder_outer[0],
            (finder_outer[0].0 + width_f * finder_ux, finder_outer[0].1 + width_f * finder_uy),
            (
                finder_outer[0].0 + width_f * finder_ux + height_f * finder_vx,
                finder_outer[0].1 + width_f * finder_uy + height_f * finder_vy,
            ),
            (finder_outer[0].0 + height_f * finder_vx, finder_outer[0].1 + height_f * finder_vy),
        ];

        let (mut sub_est_x, mut sub_est_y) = init_persp.map_f64(sub_u, sub_v);
        let sub_pu = init_persp.map_f64(sub_u + 1.0, sub_v);
        let sub_pv = init_persp.map_f64(sub_u, sub_v + 1.0);
        let mut sub_ux = sub_pu.0 - sub_est_x;
        let mut sub_uy = sub_pu.1 - sub_est_y;
        let mut sub_vx = sub_pv.0 - sub_est_x;
        let mut sub_vy = sub_pv.1 - sub_est_y;

        // Guard against projective blow-up (e.g. noisy negative `g` on a scratched 7x7 finder
        // throwing `sub_est` outside the image or inflating the local Jacobian > 1.8x): fall
        // back to the region's verified sub-finder hint (when in bounds) or the affine estimate.
        let img_w_f = img.width() as f64;
        let img_h_f = img.height() as f64;
        let sub_local_ms = (sub_ux.hypot(sub_uy) + sub_vx.hypot(sub_vy)) * 0.5;
        let persp_blown_up = sub_est_x < 0.0
            || sub_est_y < 0.0
            || sub_est_x >= img_w_f
            || sub_est_y >= img_h_f
            || sub_local_ms > module_size_est * 1.8;

        let init_corners = if persp_blown_up {
            let hint_sub = region.sub_finder.as_ref().and_then(|sf| {
                let sx = f64::from(sf.center.x);
                let sy = f64::from(sf.center.y);
                (sx >= 0.0 && sy >= 0.0 && sx < img_w_f && sy < img_h_f).then_some((sx, sy))
            });
            let fallback_sub = hint_sub.unwrap_or(affine_sub);
            sub_est_x = fallback_sub.0;
            sub_est_y = fallback_sub.1;
            sub_ux = finder_ux;
            sub_uy = finder_uy;
            sub_vx = finder_vx;
            sub_vy = finder_vy;
            affine_corners
        } else {
            [
                init_persp.map_f64(0.0, 0.0),
                init_persp.map_f64(width_f, 0.0),
                init_persp.map_f64(width_f, height_f),
                init_persp.map_f64(0.0, height_f),
            ]
        };

        crate::debug_log!("[rMQR Grid] Module size estimate from finder: {:.2}px", module_size_est);
        crate::debug_log!(
            "[rMQR Grid] Region corners: TL({:.1},{:.1}), TR({:.1},{:.1}), BR({:.1},{:.1}), BL({:.1},{:.1})",
            init_corners[0].0,
            init_corners[0].1,
            init_corners[1].0,
            init_corners[1].1,
            init_corners[2].0,
            init_corners[2].1,
            init_corners[3].0,
            init_corners[3].1
        );

        crate::debug_log!(
            "[rMQR Grid] Estimated sub-finder position: ({:.1}, {:.1}), local u=({:.2},{:.2}), v=({:.2},{:.2})",
            sub_est_x,
            sub_est_y,
            sub_ux,
            sub_uy,
            sub_vx,
            sub_vy
        );

        let found_sub = search_for_sub_finder_center(
            img,
            &SubFinderSearchParams {
                finder_origin: finder_outer[0],
                est: (sub_est_x, sub_est_y),
                affine_est: affine_sub,
                sub_u: (sub_ux, sub_uy),
                sub_v: (sub_vx, sub_vy),
                finder_u: (finder_ux, finder_uy),
                finder_v: (finder_vx, finder_vy),
                symbol_width: region.width,
            },
        );

        let actual_sub_center = found_sub.map_or((sub_est_x, sub_est_y), |m| m.center);
        crate::debug_log!(
            "[rMQR Grid] Actual sub-finder center: ({:.1}, {:.1}) (matched={})",
            actual_sub_center.0,
            actual_sub_center.1,
            found_sub.is_some()
        );

        // STEP 3: Build candidate 4-corner quads and pick the best by structural fitness.
        let pattern = build_rmqr_fitness_pattern(region.width, region.height);
        let multi_sample = module_size_est >= 3.0;
        let samples_per_cell = if multi_sample { 5 } else { 1 };
        let max_possible: i32 = pattern.iter().map(|c| c.weight.abs() * samples_per_cell).sum();

        let mut candidates: Vec<[(f64, f64); 4]> = Vec::with_capacity(8);
        candidates.push(init_corners);

        if let Some(sub_match) = found_sub {
            let sub_center = sub_match.center;
            // Hypothesis A: Exact 4-point projective homography through F0, F1, F3 and sub-finder S.
            if let Some(proj_corners) = corners_from_three_and_sub(
                finder_outer[0],
                finder_outer[1],
                finder_outer[3],
                7.0,
                7.0,
                sub_center,
                region.width,
                region.height,
            ) {
                candidates.push(proj_corners);
            }

            // Hypothesis B: Similarity transform (rotate + scale) around TL so sub_est maps to S.
            if let Some(sim_corners) =
                corners_by_similarity_to_sub(&init_corners, (sub_est_x, sub_est_y), sub_center)
            {
                candidates.push(sim_corners);
            }

            // Hypothesis C: Pure right-edge translation shift (exact for horizontal shear).
            let shift_x = sub_center.0 - sub_est_x;
            let shift_y = sub_center.1 - sub_est_y;
            candidates.push([
                init_corners[0],
                (init_corners[1].0 + shift_x, init_corners[1].1 + shift_y),
                (init_corners[2].0 + shift_x, init_corners[2].1 + shift_y),
                init_corners[3],
            ]);

            // Hypothesis D: Estimate TR directly from the sub-finder by stepping up the right
            // edge using the matched local axes, then solve from (TL, TR, BL, S).
            let tr_from_sub = (
                sub_center.0 + 2.5 * sub_match.u_vec.0 - sub_v * sub_match.v_vec.0,
                sub_center.1 + 2.5 * sub_match.u_vec.1 - sub_v * sub_match.v_vec.1,
            );
            if let Some(quad) = corners_from_three_and_sub(
                init_corners[0],
                tr_from_sub,
                init_corners[3],
                width_f,
                height_f,
                sub_center,
                region.width,
                region.height,
            ) {
                candidates.push(quad);
            }
        }

        let eval_quad = |quad: [(f64, f64); 4]| -> Option<i32> {
            let p = Perspective::create_f64(&quad, width_f, height_f)?;
            if !is_valid_symbol_perspective(&p, width_f, height_f) {
                return None;
            }
            Some(rmqr_fitness(img, &p, &pattern, multi_sample))
        };

        let mut best_corners = init_corners;
        let mut best_fitness = i32::MIN;
        for cand in candidates {
            if let Some(score) = eval_quad(cand)
                && score > best_fitness
            {
                best_fitness = score;
                best_corners = cand;
            }
        }

        // STEP 3b: If structural fitness is still below 92% (e.g. heavy keystone or wide
        // perspective where TR and BR drift independently), locate the Top-Right corner
        // finder bracket (`┐`) directly using the exact right-edge vector from candidate
        // TR to the already-located sub-finder `S`, and solve from (TL, TR, BL, S).
        struct TrRescueQuad {
            score: i32,
            bracket_rank: usize,
            quad: [(f64, f64); 4],
        }
        let mut tr_rescue_quads: Vec<TrRescueQuad> = Vec::new();
        if let Some(sub_match) = found_sub
            && max_possible > 0
            && f64::from(best_fitness) < f64::from(max_possible) * 0.92
        {
            let sub_center = sub_match.center;
            let right_u = sub_match.u_vec;
            let right_v = sub_match.v_vec;
            let tr_from_sub = (
                sub_center.0 + 2.5 * right_u.0 - sub_v * right_v.0,
                sub_center.1 + 2.5 * right_u.1 - sub_v * right_v.1,
            );

            let tr_cands = search_for_tr_corner_candidates(
                img,
                tr_from_sub,
                best_corners[1],
                right_u,
                right_v,
                sub_center,
                region.width,
                region.height,
            );
            crate::debug_log!(
                "[rMQR Grid] TR search from ({:.1},{:.1})..({:.1},{:.1}) found {} cands (best_fitness={}/{})",
                tr_from_sub.0,
                tr_from_sub.1,
                best_corners[1].0,
                best_corners[1].1,
                tr_cands.len(),
                best_fitness,
                max_possible
            );

            for (bracket_rank, tr_cand) in tr_cands.into_iter().enumerate() {
                let quad_opt = corners_from_three_and_sub(
                    init_corners[0],
                    tr_cand,
                    init_corners[3],
                    width_f,
                    height_f,
                    sub_center,
                    region.width,
                    region.height,
                );
                if let Some(quad) = quad_opt
                    && let Some(score) = eval_quad(quad)
                {
                    crate::debug_log!(
                        "[rMQR Grid]   TR cand #{} ({:.1},{:.1}) -> BR({:.1},{:.1}) score={}",
                        bracket_rank,
                        tr_cand.0,
                        tr_cand.1,
                        quad[2].0,
                        quad[2].1,
                        score
                    );
                    tr_rescue_quads.push(TrRescueQuad { score, bracket_rank, quad });
                    if score > best_fitness {
                        best_fitness = score;
                        best_corners = quad;
                    }
                }
            }
        }

        // STEP 4: Corner-based perspective/shear optimization against all fixed rMQR patterns.
        let (mut refined_corners_f64, mut final_score) = jiggle_rmqr_corners(
            img,
            best_corners,
            region.width,
            region.height,
            module_size_est,
            &pattern,
            multi_sample,
        );

        // Preserve top TR-bracket-ranked un-jiggled quads for wide curved symbols where
        // global planar fitness can be out of phase across 100+ modules even for exact corners.
        let mut top_bracket_quads: Vec<[(f64, f64); 4]> = Vec::new();
        for entry in &tr_rescue_quads {
            if entry.bracket_rank < 2 {
                top_bracket_quads.push(entry.quad);
            }
        }

        // If the primary jiggle still stalled below 85% (e.g. trapped in a period-2 timing
        // local minimum on a wide scratched or keystoned code), also jiggle the top
        // planar-scored AND top TR-bracket-ranked rescue quads.
        if max_possible > 0
            && f64::from(final_score) < f64::from(max_possible) * 0.85
            && !tr_rescue_quads.is_empty()
        {
            tr_rescue_quads.sort_by_key(|a| std::cmp::Reverse(a.score));
            let mut jiggle_pool: Vec<[(f64, f64); 4]> = Vec::with_capacity(4);
            for entry in tr_rescue_quads.iter().take(2) {
                jiggle_pool.push(entry.quad);
            }
            for &quad in &top_bracket_quads {
                let already = jiggle_pool
                    .iter()
                    .any(|q| (q[1].0 - quad[1].0).hypot(q[1].1 - quad[1].1) < 4.0);
                if !already {
                    jiggle_pool.push(quad);
                }
            }

            for rescue_quad in jiggle_pool {
                let (cand_corners, cand_score) = jiggle_rmqr_corners(
                    img,
                    rescue_quad,
                    region.width,
                    region.height,
                    module_size_est,
                    &pattern,
                    multi_sample,
                );
                if cand_score > final_score {
                    final_score = cand_score;
                    refined_corners_f64 = cand_corners;
                }
            }
        }

        let mut fitness_ratio =
            if max_possible > 0 { f64::from(final_score) / f64::from(max_possible) } else { 0.0 };

        let has_alignments = !get_alignment_positions(region.width).is_empty();
        // On wide curved symbols (e.g. R15x139 wrapped on a cylinder), planar fitness of
        // the true corners can be ~20-35% before alignment strips absorb the curvature.
        let pre_strip_min_fitness =
            if has_alignments { 0.15 } else { MIN_STRUCTURAL_FITNESS_RATIO };
        if fitness_ratio < pre_strip_min_fitness {
            crate::debug_log!(
                "[rMQR Grid] Rejecting low-fitness region {}x{}: fitness={}/{} ({:.1}% < {:.1}%)",
                region.width,
                region.height,
                final_score,
                max_possible,
                fitness_ratio * 100.0,
                pre_strip_min_fitness * 100.0
            );
            return None;
        }

        let mut perspective = match Perspective::create_f64(&refined_corners_f64, width_f, height_f)
        {
            Some(p) => p,
            None => {
                crate::debug_log!("[rMQR Grid] Failed to create perspective from refined corners");
                return None;
            }
        };

        let measure_ms = |p: &Perspective| -> f64 {
            let mapped_finder = p.map_f64(3.5, 3.5);
            let mapped_sub = p.map_f64(sub_u, sub_v);
            let pixel_dist = (mapped_sub.0 - mapped_finder.0).hypot(mapped_sub.1 - mapped_finder.1);
            let module_dist = (sub_u - 3.5).hypot(sub_v - 3.5);
            if module_dist > 0.0 { pixel_dist / module_dist } else { module_size_est }
        };

        let mut module_size = measure_ms(&perspective);
        crate::debug_log!("[rMQR Grid] Measured module size (avg): {:.2}px", module_size);

        // STEP 5: Fit alignment-pattern-anchored piecewise homographies on wide symbols
        // (W >= 43) to absorb lens distortion, curved surfaces, and long-range drift.
        let eval_strips_ratio = |strips_cand: &[StripHomography], p: &Perspective| -> f64 {
            if strips_cand.is_empty() || max_possible <= 0 {
                return 0.0;
            }
            let mesh_score = strip_structural_fitness(
                img,
                f64::NEG_INFINITY,
                f64::INFINITY,
                &pattern,
                multi_sample,
                |u, v| map_with_strips_or_persp(strips_cand, p, u, v),
            );
            f64::from(mesh_score) / f64::from(max_possible)
        };

        let mut strips = build_alignment_strips(
            img,
            region.width,
            region.height,
            &perspective,
            module_size,
            &pattern,
            multi_sample,
        );

        let primary_mesh_ratio = eval_strips_ratio(&strips, &perspective);
        if primary_mesh_ratio > fitness_ratio {
            crate::debug_log!(
                "[rMQR Grid] Alignment mesh improved overall fitness: {:.1}% -> {:.1}%",
                fitness_ratio * 100.0,
                primary_mesh_ratio * 100.0
            );
            fitness_ratio = primary_mesh_ratio;
        }

        // On strongly curved wide symbols, planar jiggle can drag TR off the true corner
        // bracket while chasing a global planar local minimum (and on 5-strip symbols,
        // 4 good strips + 1 drifted end strip can still reach ~89% overall fitness).
        // Also test alignment meshes seeded from the top un-jiggled TR-bracket-anchored
        // quads whenever fitness is below 96% and keep the best mesh.
        if has_alignments && fitness_ratio < 0.96 && !top_bracket_quads.is_empty() {
            for cand_quad in top_bracket_quads {
                let already_close = cand_quad
                    .iter()
                    .zip(refined_corners_f64.iter())
                    .all(|(a, b)| (a.0 - b.0).hypot(a.1 - b.1) < 3.0);
                if already_close {
                    continue;
                }
                let Some(cand_persp) = Perspective::create_f64(&cand_quad, width_f, height_f)
                else {
                    continue;
                };
                if !is_valid_symbol_perspective(&cand_persp, width_f, height_f) {
                    continue;
                }
                let cand_ms = measure_ms(&cand_persp);
                let cand_strips = build_alignment_strips(
                    img,
                    region.width,
                    region.height,
                    &cand_persp,
                    cand_ms,
                    &pattern,
                    multi_sample,
                );
                let cand_ratio = eval_strips_ratio(&cand_strips, &cand_persp);
                if cand_ratio > fitness_ratio {
                    crate::debug_log!(
                        "[rMQR Grid] TR-anchored alignment mesh improved fitness: {:.1}% -> {:.1}%",
                        fitness_ratio * 100.0,
                        cand_ratio * 100.0
                    );
                    fitness_ratio = cand_ratio;
                    refined_corners_f64 = cand_quad;
                    perspective = cand_persp;
                    module_size = cand_ms;
                    strips = cand_strips;
                }
            }
        }

        if !strips.is_empty() {
            refined_corners_f64 = [
                map_with_strips_or_persp(&strips, &perspective, 0.0, 0.0),
                map_with_strips_or_persp(&strips, &perspective, width_f, 0.0),
                map_with_strips_or_persp(&strips, &perspective, width_f, height_f),
                map_with_strips_or_persp(&strips, &perspective, 0.0, height_f),
            ];
        }

        let refined_corners =
            refined_corners_f64.map(|(x, y)| Point { x: round_to_i32(x), y: round_to_i32(y) });

        crate::debug_log!(
            "[rMQR Grid] Refined corners: TL({},{}), TR({},{}), BR({},{}), BL({},{})",
            refined_corners[0].x,
            refined_corners[0].y,
            refined_corners[1].x,
            refined_corners[1].y,
            refined_corners[2].x,
            refined_corners[2].y,
            refined_corners[3].x,
            refined_corners[3].y
        );

        let p00 = perspective.map(0.0, 0.0);
        let p_w0 = perspective.map(width_f, 0.0);
        let p_wh = perspective.map(width_f, height_f);
        let p0h = perspective.map(0.0, height_f);
        crate::debug_log!(
            "[rMQR Grid] Perspective verification: (0,0)->({},{}), (w,0)->({},{}), (w,h)->({},{}), (0,h)->({},{})",
            p00.x,
            p00.y,
            p_w0.x,
            p_w0.y,
            p_wh.x,
            p_wh.y,
            p0h.x,
            p0h.y
        );

        if fitness_ratio < MIN_STRUCTURAL_FITNESS_RATIO {
            crate::debug_log!(
                "[rMQR Grid] Rejecting low-fitness region {}x{} after alignment check: {:.1}% < {:.1}%",
                region.width,
                region.height,
                fitness_ratio * 100.0,
                MIN_STRUCTURAL_FITNESS_RATIO * 100.0
            );
            return None;
        }

        let bands = create_simple_bands_from_perspective(
            region.width,
            region.height,
            &perspective,
            module_size,
        );

        crate::debug_log!(
            "[rMQR Grid] Created {} bands, {} alignment strips",
            bands.len(),
            strips.len()
        );

        Some(RmqrGridLocation {
            width: region.width,
            height: region.height,
            perspective,
            corners: refined_corners,
            timing_centers: Vec::new(),
            module_size,
            bands,
            strips,
            fitness_ratio,
        })
    }

    /// Map continuous symbol coordinates `(u, v)` to image pixel coordinates `(x, y)`.
    ///
    /// Uses the alignment-anchored piecewise strip homography when available,
    /// falling back to the global symbol perspective otherwise.
    #[inline]
    #[must_use]
    pub fn map_symbol(&self, u: f64, v: f64) -> (f64, f64) {
        if !self.strips.is_empty() {
            for strip in &self.strips {
                if u >= strip.col_start && u <= strip.col_end {
                    return strip.map(u, v);
                }
            }
            if u < 0.0
                && let Some(first) = self.strips.first()
            {
                return first.map(u, v);
            }
            if let Some(last) = self.strips.last() {
                return last.map(u, v);
            }
        }
        self.perspective.map_f64(u, v)
    }

    /// Return the normalized structural fitness ratio in `0.0..=1.0`.
    #[inline]
    #[must_use]
    pub fn fitness_ratio(&self) -> f64 {
        self.fitness_ratio
    }

    /// Return the number of alignment-anchored strip homographies active for this grid.
    #[inline]
    #[must_use]
    pub fn strip_count(&self) -> usize {
        self.strips.len()
    }

    pub fn into_grid_image<S>(self, img: &PreparedImage<S>) -> RmqrRefGridImage<'_, S> {
        RmqrRefGridImage { grid: self, img }
    }
}

// ============================================================================
// PATTERN-FOLLOWING HELPER FUNCTIONS
// ============================================================================

/// Inputs for searching the 5x5 sub-finder near the bottom-right of an rMQR symbol.
struct SubFinderSearchParams {
    finder_origin: (f64, f64),
    est: (f64, f64),
    affine_est: (f64, f64),
    sub_u: (f64, f64),
    sub_v: (f64, f64),
    finder_u: (f64, f64),
    finder_v: (f64, f64),
    symbol_width: usize,
}

/// Matched sub-finder center together with the scaled local `(u, v)` basis that matched it.
#[derive(Debug, Clone, Copy)]
struct SubFinderMatch {
    center: (f64, f64),
    u_vec: (f64, f64),
    v_vec: (f64, f64),
}

/// Search for the actual sub-finder center using orientation-, shear-, and
/// perspective-aware local basis vectors with a multi-scale and un-twisted
/// finder-basis fallback.
fn search_for_sub_finder_center<S>(
    img: &PreparedImage<S>,
    params: &SubFinderSearchParams,
) -> Option<SubFinderMatch>
where
    S: ImageBuffer,
{
    let local_ms =
        (params.sub_u.0.hypot(params.sub_u.1) + params.sub_v.0.hypot(params.sub_v.1)) * 0.5;
    let finder_ms = (params.finder_u.0.hypot(params.finder_u.1)
        + params.finder_v.0.hypot(params.finder_v.1))
        * 0.5;
    if local_ms <= f64::EPSILON || finder_ms <= f64::EPSILON {
        return None;
    }

    // Vector from main finder TL to nominal sub-finder estimate; used to reject
    // mid-symbol data-area false matches closer than 58% of the expected symbol span.
    let span_x = params.est.0 - params.finder_origin.0;
    let span_y = params.est.1 - params.finder_origin.1;
    let span_len2 = span_x * span_x + span_y * span_y;

    let max_x = (img.width() as f64 - 1.0).max(0.0);
    let max_y = (img.height() as f64 - 1.0).max(0.0);
    let bound_ms = local_ms.max(finder_ms);

    let make_bounds = |range_mods: f64| -> (f64, f64, f64, f64) {
        let search_range = bound_ms * range_mods;
        let bridge_margin = bound_ms * 3.0;
        let sx = (params.est.0 - search_range)
            .min(params.affine_est.0 - bridge_margin)
            .clamp(0.0, max_x);
        let sy = (params.est.1 - search_range)
            .min(params.affine_est.1 - bridge_margin)
            .clamp(0.0, max_y);
        let ex = (params.est.0 + search_range)
            .max(params.affine_est.0 + bridge_margin)
            .clamp(0.0, max_x);
        let ey = (params.est.1 + search_range)
            .max(params.affine_est.1 + bridge_margin)
            .clamp(0.0, max_y);
        (sx, sy, ex, ey)
    };

    let nominal_bounds =
        make_bounds((params.symbol_width as f64 * 0.12).max(SUB_FINDER_SEARCH_RANGE_MODULES));

    crate::debug_log!(
        "[rMQR Grid] Sub-finder search: range=({:.0},{:.0}) to ({:.0},{:.0}), step={:.1}",
        nominal_bounds.0,
        nominal_bounds.1,
        nominal_bounds.2,
        nominal_bounds.3,
        (local_ms / 4.0).max(0.5)
    );

    struct BestSubHit {
        x: f64,
        y: f64,
        score: f64,
        scale: f64,
        u_vec: (f64, f64),
        v_vec: (f64, f64),
        candidates_found: usize,
    }

    let mut best = BestSubHit {
        x: params.est.0,
        y: params.est.1,
        score: 0.0,
        scale: 1.0,
        u_vec: params.sub_u,
        v_vec: params.sub_v,
        candidates_found: 0,
    };

    let run_pass = |bounds: (f64, f64, f64, f64),
                    basis_u: (f64, f64),
                    basis_v: (f64, f64),
                    scale: f64,
                    best: &mut BestSubHit| {
        let (sx, sy, ex, ey) = bounds;
        let su = (basis_u.0 * scale, basis_u.1 * scale);
        let sv = (basis_v.0 * scale, basis_v.1 * scale);
        let scaled_ms = (su.0.hypot(su.1) + sv.0.hypot(sv.1)) * 0.5;
        if scaled_ms <= f64::EPSILON {
            return;
        }
        let step = (scaled_ms / 4.0).max(0.5);

        let mut y = sy;
        while y <= ey {
            let mut x = sx;
            while x <= ex {
                if span_len2 > f64::EPSILON {
                    let dx = x - params.finder_origin.0;
                    let dy = y - params.finder_origin.1;
                    let proj = (dx * span_x + dy * span_y) / span_len2;
                    let perp = (dx * -span_y + dy * span_x) / span_len2;
                    if proj < 0.58 || proj > 1.85 || perp.abs() > 0.40 {
                        x += step;
                        continue;
                    }
                }
                if is_pixel_black(img, x, y) {
                    let score = score_sub_finder_fast(img, x, y, su, sv, scaled_ms);
                    if score > 0.5 {
                        best.candidates_found += 1;
                    }
                    if score > best.score {
                        best.score = score;
                        best.x = x;
                        best.y = y;
                        best.scale = scale;
                        best.u_vec = su;
                        best.v_vec = sv;
                    }
                }
                x += step;
            }
            y += step;
        }
    };

    run_pass(nominal_bounds, params.sub_u, params.sub_v, 1.0, &mut best);

    // On wide symbols (up to 139 modules), small quantization noise in the 7x7 finder's
    // vertical projective term `h` amplifies by `h * width` in `∂P/∂v`, twisting `sub_v`
    // by 20-35° relative to `finder_v`. Detect large twist so we always evaluate the
    // un-twisted main-finder basis as well.
    let sub_v_len = params.sub_v.0.hypot(params.sub_v.1);
    let fnd_v_len = params.finder_v.0.hypot(params.finder_v.1);
    let basis_twisted = if sub_v_len > f64::EPSILON && fnd_v_len > f64::EPSILON {
        let cos_v = (params.sub_v.0 * params.finder_v.0 + params.sub_v.1 * params.finder_v.1)
            / (sub_v_len * fnd_v_len);
        cos_v < 0.96
    } else {
        false
    };

    let fnd_u_len = params.finder_u.0.hypot(params.finder_u.1);
    let foreshortened_u = fnd_u_len > f64::EPSILON && fnd_u_len < fnd_v_len * 0.85;

    if basis_twisted && best.score < 0.92 {
        // Fast single-scale check in the nominal window with the un-twisted finder basis.
        run_pass(nominal_bounds, params.finder_u, params.finder_v, 1.0, &mut best);
    }

    // If still below high confidence (or the main finder is horizontally foreshortened,
    // meaning the far right sub-finder likely lies beyond the damped nominal window),
    // widen both the search window and local scale range.
    let wide_trigger = if foreshortened_u { 0.94 } else { SUB_FINDER_HIGH_CONFIDENCE };
    if best.score < wide_trigger {
        let wide_bounds = make_bounds((params.symbol_width as f64 * 0.55).max(16.0));
        // When the main finder is heavily foreshortened along `u` relative to `v`
        // (e.g. yaw +30° on a curved cylinder where the left end slopes away while
        // the right sub-finder faces the camera nearly squarely), uniform scaling
        // of `(finder_u, finder_v)` locks in the left-end squished aspect ratio.
        // Try an equalized-aspect basis matching `|finder_v|` first.
        if foreshortened_u {
            let ratio = fnd_v_len / fnd_u_len;
            let eq_u = (params.finder_u.0 * ratio, params.finder_u.1 * ratio);
            for scale in [1.0, 1.20, 0.85, 1.40] {
                run_pass(wide_bounds, eq_u, params.finder_v, scale, &mut best);
                if best.score >= 0.96 {
                    break;
                }
            }
        }
        if best.score < SUB_FINDER_HIGH_CONFIDENCE {
            let (primary_u, primary_v) = if basis_twisted {
                (params.finder_u, params.finder_v)
            } else {
                (params.sub_u, params.sub_v)
            };
            for scale in [1.0, 0.70, 0.85, 1.20, 1.40, 1.60] {
                run_pass(wide_bounds, primary_u, primary_v, scale, &mut best);
                if best.score >= 0.96 {
                    break;
                }
            }
            if basis_twisted && best.score < SUB_FINDER_ACCEPTANCE_THRESHOLD {
                for scale in [1.0, 0.70, 0.85, 1.20, 1.40, 1.60] {
                    run_pass(wide_bounds, params.sub_u, params.sub_v, scale, &mut best);
                    if best.score >= 0.96 {
                        break;
                    }
                }
            }
        }
    }

    crate::debug_log!(
        "[rMQR Grid] Sub-finder search found {} candidates, best score: {:.3} (scale={:.2}) at ({:.1}, {:.1})",
        best.candidates_found,
        best.score,
        best.scale,
        best.x,
        best.y
    );

    if best.score > SUB_FINDER_ACCEPTANCE_THRESHOLD {
        let (cx, cy) = find_black_centroid_oriented(img, best.x, best.y, best.u_vec, best.v_vec);
        crate::debug_log!(
            "[rMQR Fast] Sub-finder Match: ({:.1}, {:.1}) Score: {:.4} -> Refined: ({:.1}, {:.1})",
            best.x,
            best.y,
            best.score,
            cx,
            cy
        );
        return Some(SubFinderMatch { center: (cx, cy), u_vec: best.u_vec, v_vec: best.v_vec });
    }

    crate::debug_log!(
        "[rMQR Fast] Sub-finder Match: best_score {:.3} too low (threshold {})",
        best.score,
        SUB_FINDER_ACCEPTANCE_THRESHOLD
    );
    None
}

/// Scores a candidate 5x5 sub-finder center along oriented local `(u, v)` axes.
///
/// All intra-module samples are placed in local `(u, v)` coordinates so the scorer
/// stays inside each module's interior even under severe rotation, shear, or perspective.
/// Quiet-zone checks cover the immediate 1-module L-border (`col == 3` / `row == 3`),
/// avoiding dark backgrounds beyond tight 2-module quiet zones.
pub(crate) fn score_sub_finder_fast<S>(
    img: &PreparedImage<S>,
    cx: f64,
    cy: f64,
    u_vec: (f64, f64),
    v_vec: (f64, f64),
    local_ms: f64,
) -> f64
where
    S: ImageBuffer,
{
    const CROSS_OFFSETS: [(f64, f64); 5] =
        [(0.0, 0.0), (-0.25, 0.0), (0.25, 0.0), (0.0, -0.25), (0.0, 0.25)];
    const CENTER_ONLY: [(f64, f64); 1] = [(0.0, 0.0)];

    let mut center_black = 0u32;
    let mut center_total = 0u32;
    let mut inner_black = 0u32;
    let mut inner_total = 0u32;
    let mut outer_black = 0u32;
    let mut outer_total = 0u32;
    let mut quiet_black = 0u32;
    let mut quiet_total = 0u32;

    let img_w = img.width() as f64;
    let img_h = img.height() as f64;
    // Keep 5-point cross sampling down to 2.2 px/module so smaller multi-scale passes
    // (e.g. 0.70x) cannot score higher than true larger-scale hits merely by switching
    // to single-pixel sampling.
    let offsets: &[(f64, f64)] = if local_ms < 2.2 { &CENTER_ONLY } else { &CROSS_OFFSETS };

    // 5x5 sub-finder (rows -2..=2, cols -2..=2) + 1-module outer quiet L-border (col 3 / row 3)
    for row in -2i32..=3i32 {
        for col in -2i32..=3i32 {
            let in_finder = (-2..=2).contains(&row) && (-2..=2).contains(&col);
            let dist = row.abs().max(col.abs());

            for &(du, dv) in offsets {
                let u = f64::from(col) + du;
                let v = f64::from(row) + dv;
                let px = cx + u * u_vec.0 + v * v_vec.0;
                let py = cy + u * u_vec.1 + v * v_vec.1;
                if px < 0.0 || py < 0.0 || px >= img_w || py >= img_h {
                    continue;
                }
                let is_black = img.get_pixel_byte(trunc_to_usize(px), trunc_to_usize(py)) != 0;

                if in_finder {
                    if dist == 0 {
                        center_total += 1;
                        center_black += u32::from(is_black);
                    } else if dist == 1 {
                        inner_total += 1;
                        inner_black += u32::from(is_black);
                    } else {
                        outer_total += 1;
                        outer_black += u32::from(is_black);
                    }
                } else {
                    quiet_total += 1;
                    quiet_black += u32::from(is_black);
                }
            }
        }
    }

    if center_total == 0 || inner_total == 0 || outer_total == 0 || quiet_total == 0 {
        return 0.0;
    }

    let r_center = f64::from(center_black) / f64::from(center_total);
    let r_inner = f64::from(inner_black) / f64::from(inner_total);
    let r_outer = f64::from(outer_black) / f64::from(outer_total);
    let r_quiet = f64::from(quiet_black) / f64::from(quiet_total);

    if r_center < 0.5 || r_inner > 0.45 || r_outer < 0.55 || r_quiet > 0.45 {
        return 0.0;
    }

    (r_center + (1.0 - r_inner) + r_outer + (1.0 - r_quiet)) / 4.0
}

/// Compute the sub-pixel centroid of the sub-finder's 1x1 black center dot by
/// averaging black pixels inside `[-0.85, +0.85]^2` in local `(u, v)` coordinates.
///
/// Because the center dot (`[-0.5, 0.5]^2`) is surrounded by a full 1-module white
/// ring up to `±1.5`, the `±0.85` parallelogram isolates the center dot without
/// touching the outer black ring under arbitrary rotation, shear, or perspective.
pub(crate) fn find_black_centroid_oriented<S>(
    img: &PreparedImage<S>,
    cx: f64,
    cy: f64,
    u_vec: (f64, f64),
    v_vec: (f64, f64),
) -> (f64, f64)
where
    S: ImageBuffer,
{
    let det = u_vec.0 * v_vec.1 - u_vec.1 * v_vec.0;
    if det.abs() < f64::EPSILON {
        return (cx, cy);
    }

    let extent = 0.85;
    let half_w = (u_vec.0.abs() + v_vec.0.abs()) * extent;
    let half_h = (u_vec.1.abs() + v_vec.1.abs()) * extent;

    let max_x = img.width().saturating_sub(1);
    let max_y = img.height().saturating_sub(1);
    let sx_min = trunc_to_usize((cx - half_w).floor()).min(max_x);
    let sx_max = trunc_to_usize((cx + half_w).ceil()).min(max_x);
    let sy_min = trunc_to_usize((cy - half_h).floor()).min(max_y);
    let sy_max = trunc_to_usize((cy + half_h).ceil()).min(max_y);

    let inv_det = 1.0 / det;
    let mut tx = 0.0;
    let mut ty = 0.0;
    let mut tm = 0.0;

    for py in sy_min..=sy_max {
        let dy = (py as f64 + 0.5) - cy;
        for px in sx_min..=sx_max {
            if img.get_pixel_byte(px, py) == 0 {
                continue;
            }
            let dx = (px as f64 + 0.5) - cx;
            let du = (dx * v_vec.1 - dy * v_vec.0) * inv_det;
            let dv = (u_vec.0 * dy - u_vec.1 * dx) * inv_det;
            if du.abs() <= extent && dv.abs() <= extent {
                tx += px as f64 + 0.5;
                ty += py as f64 + 0.5;
                tm += 1.0;
            }
        }
    }

    if tm > 0.0 { (tx / tm, ty / tm) } else { (cx, cy) }
}

/// Search along an oriented strip spanning `tr_est_a` and `tr_est_b` for the Top-Right
/// corner finder (`┐` at symbol `(W, 0)`), deriving the exact right-edge `v` vector at
/// every candidate `(cx, cy)` directly from the already-located sub-finder `sub_center`.
#[expect(
    clippy::too_many_arguments,
    reason = "internal landmark search carries two TR anchor estimates, local basis vectors, sub-finder center, and symbol dimensions"
)]
fn search_for_tr_corner_candidates<S>(
    img: &PreparedImage<S>,
    tr_est_a: (f64, f64),
    tr_est_b: (f64, f64),
    u_vec: (f64, f64),
    v_vec: (f64, f64),
    sub_center: (f64, f64),
    symbol_width: usize,
    symbol_height: usize,
) -> Vec<(f64, f64)>
where
    S: ImageBuffer,
{
    const BLACK_CELLS: [(f64, f64); 5] =
        [(-2.5, 0.5), (-1.5, 0.5), (-0.5, 0.5), (-0.5, 1.5), (-0.5, 2.5)];
    const WHITE_CELLS: [(f64, f64); 10] = [
        (-1.5, 1.5),
        (-2.5, -0.5),
        (-1.5, -0.5),
        (-0.5, -0.5),
        (0.5, -0.5),
        (0.5, 0.5),
        (0.5, 1.5),
        (0.5, 2.5),
        (1.5, 0.5),
        (1.5, 1.5),
    ];

    let u_len = u_vec.0.hypot(u_vec.1);
    let v_len = v_vec.0.hypot(v_vec.1);
    let sub_v_span = symbol_height as f64 - 2.5;
    if u_len <= f64::EPSILON || v_len <= f64::EPSILON || sub_v_span <= 0.0 {
        return Vec::new();
    }

    // Project `tr_est_b - tr_est_a` into local `(u_vec, v_vec)` coordinates so the strip
    // covers both estimates plus margin.
    let det = u_vec.0 * v_vec.1 - u_vec.1 * v_vec.0;
    let (bu, bv) = if det.abs() > f64::EPSILON {
        let dx = tr_est_b.0 - tr_est_a.0;
        let dy = tr_est_b.1 - tr_est_a.1;
        ((dx * v_vec.1 - dy * v_vec.0) / det, (u_vec.0 * dy - u_vec.1 * dx) / det)
    } else {
        (0.0, 0.0)
    };

    let u_pad = (symbol_width as f64 * 0.22).max(8.0);
    let v_pad = 6.0;
    let u_min = round_to_i32((bu.min(0.0) - u_pad) * 4.0);
    let u_max = round_to_i32((bu.max(0.0) + u_pad) * 4.0);
    let v_min = round_to_i32((bv.min(0.0) - v_pad) * 4.0);
    let v_max = round_to_i32((bv.max(0.0) + v_pad) * 4.0);

    let img_w = img.width() as f64;
    let img_h = img.height() as f64;

    let score_at = |cx: f64, cy: f64, local_v: (f64, f64)| -> f64 {
        let mut b_hits = 0u32;
        for &(du, dv) in &BLACK_CELLS {
            let px = cx + du * u_vec.0 + dv * local_v.0;
            let py = cy + du * u_vec.1 + dv * local_v.1;
            if px < 0.0 || py < 0.0 || px >= img_w || py >= img_h {
                return 0.0;
            }
            if img.get_pixel_byte(trunc_to_usize(px), trunc_to_usize(py)) != 0 {
                b_hits += 1;
            }
        }
        if b_hits < 4 {
            return 0.0;
        }
        let mut w_hits = 0u32;
        for &(du, dv) in &WHITE_CELLS {
            let px = cx + du * u_vec.0 + dv * local_v.0;
            let py = cy + du * u_vec.1 + dv * local_v.1;
            if px >= 0.0
                && py >= 0.0
                && px < img_w
                && py < img_h
                && img.get_pixel_byte(trunc_to_usize(px), trunc_to_usize(py)) == 0
            {
                w_hits += 1;
            }
        }
        if w_hits < 7 {
            return 0.0;
        }
        (f64::from(b_hits) / 5.0 + f64::from(w_hits) / 10.0) * 0.5
    };

    let mut hits: Vec<(f64, f64, f64)> = Vec::new();
    for iv in v_min..=v_max {
        let dv = f64::from(iv) * 0.25;
        for iu in u_min..=u_max {
            let du = f64::from(iu) * 0.25;
            let cx = tr_est_a.0 + du * u_vec.0 + dv * v_vec.0;
            let cy = tr_est_a.1 + du * u_vec.1 + dv * v_vec.1;

            // Derive exact right-edge `v` vector directly from candidate TR -> sub-finder S:
            // S - TR = -2.5 * u + (H - 2.5) * v.
            let local_v = (
                (sub_center.0 - cx + 2.5 * u_vec.0) / sub_v_span,
                (sub_center.1 - cy + 2.5 * u_vec.1) / sub_v_span,
            );
            let lv_len = local_v.0.hypot(local_v.1);
            if lv_len < u_len * 0.35 || lv_len > u_len * 2.5 {
                continue;
            }

            // Fast-fail on the corner module (-0.5, 0.5) being black
            let c0x = cx - 0.5 * u_vec.0 + 0.5 * local_v.0;
            let c0y = cy - 0.5 * u_vec.1 + 0.5 * local_v.1;
            if !is_pixel_black(img, c0x, c0y) {
                continue;
            }

            let s = score_at(cx, cy, local_v);
            if s >= 0.85 {
                hits.push((s, cx, cy));
            }
        }
    }

    hits.sort_by(|a, b| b.0.total_cmp(&a.0));

    // Non-maximum suppression with plateau-centroid refinement:
    // Taking the centroid of equal-scoring neighbors around each peak snaps the
    // corner dead-center onto the 3x3 bracket rather than the first scan edge.
    let min_sep = (u_len + v_len) * 0.75;
    let cluster_r = (u_len + v_len) * 0.45;
    let mut selected: Vec<(f64, f64)> = Vec::with_capacity(12);
    for &(peak_s, px, py) in &hits {
        if selected.iter().any(|&(sx, sy)| (px - sx).hypot(py - sy) < min_sep) {
            continue;
        }
        let mut sum_x = 0.0;
        let mut sum_y = 0.0;
        let mut cnt = 0.0;
        for &(s, cx, cy) in &hits {
            if s >= peak_s - 0.01 && (cx - px).hypot(cy - py) <= cluster_r {
                sum_x += cx;
                sum_y += cy;
                cnt += 1.0;
            }
        }
        let refined = if cnt > 0.0 { (sum_x / cnt, sum_y / cnt) } else { (px, py) };
        selected.push(refined);
        if selected.len() >= 12 {
            break;
        }
    }
    selected
}

/// Solve the unique homography mapping `p0 -> (0,0)`, `p1 -> (u1,0)`, `p3 -> (0,v3)`,
/// and sub-finder center `sub -> (W - 2.5, H - 2.5)`, returning `[TL, TR, BR, BL]`.
#[expect(
    clippy::too_many_arguments,
    reason = "closed-form 4-point homography solver takes 3 anchor points, their symbol spans, sub-finder center, and symbol size"
)]
fn corners_from_three_and_sub(
    p0: (f64, f64),
    p1: (f64, f64),
    p3: (f64, f64),
    u1: f64,
    v3: f64,
    sub: (f64, f64),
    width: usize,
    height: usize,
) -> Option<[(f64, f64); 4]> {
    let e1 = (p1.0 - p0.0, p1.1 - p0.1);
    let e3 = (p3.0 - p0.0, p3.1 - p0.1);
    let det = e1.0 * e3.1 - e1.1 * e3.0;
    if det.abs() < f64::EPSILON || u1 <= 0.0 || v3 <= 0.0 {
        return None;
    }

    let ds = (sub.0 - p0.0, sub.1 - p0.1);
    let alpha = (ds.0 * e3.1 - ds.1 * e3.0) / det;
    let beta = (e1.0 * ds.1 - e1.1 * ds.0) / det;

    let width_f = width as f64;
    let height_f = height as f64;
    let u_r = (width_f - 2.5) / u1;
    let v_r = (height_f - 2.5) / v3;
    let denom = alpha + beta - 1.0;
    if denom.abs() < 1e-6 || u_r <= 0.0 || v_r <= 0.0 {
        return None;
    }

    let d_sub = (u_r + v_r - 1.0) / denom;
    let d1 = (alpha / u_r) * d_sub;
    let d3 = (beta / v_r) * d_sub;
    if !(0.35..=2.8).contains(&d1) || !(0.35..=2.8).contains(&d3) {
        return None;
    }

    let g = (d1 - 1.0) / u1;
    let h = (d3 - 1.0) / v3;
    let persp = Perspective([
        (p1.0 * d1 - p0.0) / u1,
        (p3.0 * d3 - p0.0) / v3,
        p0.0,
        (p1.1 * d1 - p0.1) / u1,
        (p3.1 * d3 - p0.1) / v3,
        p0.1,
        g,
        h,
    ]);

    if !is_valid_symbol_perspective(&persp, width_f, height_f) {
        return None;
    }

    Some([
        persp.map_f64(0.0, 0.0),
        persp.map_f64(width_f, 0.0),
        persp.map_f64(width_f, height_f),
        persp.map_f64(0.0, height_f),
    ])
}

/// Apply a 2D similarity transform (rotation + uniform scale) anchored at `TL`
/// that moves `sub_est` onto `actual_sub`, correcting small finder angle drift on
/// wide symbols while preserving relative perspective shape.
fn corners_by_similarity_to_sub(
    corners: &[(f64, f64); 4],
    sub_est: (f64, f64),
    actual_sub: (f64, f64),
) -> Option<[(f64, f64); 4]> {
    let tl = corners[0];
    let ax = sub_est.0 - tl.0;
    let ay = sub_est.1 - tl.1;
    let bx = actual_sub.0 - tl.0;
    let by = actual_sub.1 - tl.1;
    let norm2 = ax * ax + ay * ay;
    if norm2 < 1.0 {
        return None;
    }

    // Complex division (bx + i*by) / (ax + i*ay) = (cos*s) + i*(sin*s)
    let cs = (ax * bx + ay * by) / norm2;
    let ss = (ax * by - ay * bx) / norm2;
    let scale = cs.hypot(ss);
    if !(0.4..=2.5).contains(&scale) {
        return None;
    }

    Some(corners.map(|(x, y)| {
        let dx = x - tl.0;
        let dy = y - tl.1;
        (tl.0 + cs * dx - ss * dy, tl.1 + ss * dx + cs * dy)
    }))
}

fn is_valid_symbol_perspective(p: &Perspective, width_f: f64, height_f: f64) -> bool {
    let corners = [(0.0, 0.0), (width_f, 0.0), (width_f, height_f), (0.0, height_f)];
    corners.iter().all(|&(u, v)| {
        let den = p.0[6] * u + p.0[7] * v + 1.0;
        den.is_finite() && (0.25..=4.0).contains(&den)
    })
}

// ============================================================================
// STRUCTURAL FITNESS & CORNER-BASED PERSPECTIVE OPTIMIZATION
// ============================================================================

/// A fixed structural sample point `(u, v)` in symbol space with signed weight
/// (`> 0` expects dark module, `< 0` expects light module).
#[derive(Clone, Copy)]
struct PatternCell {
    u: f64,
    v: f64,
    weight: i32,
}

/// Precompute every known fixed structural module (main finder, separator, corner
/// finders, 5x5 sub-finder, alignment patterns, timing patterns, and immediate
/// corner quiet-zone guards) for an rMQR symbol of dimensions `width x height`.
fn build_rmqr_fitness_pattern(width: usize, height: usize) -> Vec<PatternCell> {
    let mut cells = Vec::with_capacity(2 * width + 180);
    let align_cols = get_alignment_positions(width);

    let push_cell = |cells: &mut Vec<PatternCell>, col: usize, row: usize, dark: bool, w: i32| {
        cells.push(PatternCell {
            u: col as f64 + 0.5,
            v: row as f64 + 0.5,
            weight: if dark { w } else { -w },
        });
    };

    // 1. Main finder (7x7)
    for r in 0..7.min(height) {
        for c in 0..7.min(width) {
            let dark = r == 0
                || r == 6
                || c == 0
                || c == 6
                || ((2..=4).contains(&r) && (2..=4).contains(&c));
            push_cell(&mut cells, c, r, dark, 2);
        }
    }

    // 2. Main finder separator
    if width > 7 {
        for r in 0..8.min(height) {
            push_cell(&mut cells, 7, r, false, 2);
        }
    }
    if height > 7 {
        for c in 0..7.min(width) {
            push_cell(&mut cells, c, 7, false, 2);
        }
    }

    // 3. Top-right corner finder
    if width >= 3 && height >= 3 {
        push_cell(&mut cells, width - 3, 0, true, 2);
        push_cell(&mut cells, width - 2, 0, true, 2);
        push_cell(&mut cells, width - 1, 0, true, 2);
        push_cell(&mut cells, width - 2, 1, false, 2);
        push_cell(&mut cells, width - 1, 1, true, 2);
        push_cell(&mut cells, width - 1, 2, true, 2);
    }

    // 4. Bottom-left corner finder (H > 7)
    if height > 7 && width >= 3 {
        push_cell(&mut cells, 0, height - 1, true, 2);
        push_cell(&mut cells, 1, height - 1, true, 2);
        push_cell(&mut cells, 2, height - 1, true, 2);
        push_cell(&mut cells, 1, height - 2, false, 2);
        if height >= 11 {
            push_cell(&mut cells, 0, height - 3, true, 2);
            push_cell(&mut cells, 0, height - 2, true, 2);
        }
    }

    // 5. Sub-finder (5x5 at bottom-right)
    if width >= 5 && height >= 5 {
        for dr in 0..5 {
            for dc in 0..5 {
                let dark = dr == 0 || dr == 4 || dc == 0 || dc == 4 || (dr == 2 && dc == 2);
                push_cell(&mut cells, width - 5 + dc, height - 5 + dr, dark, 2);
            }
        }
    }

    // 6. Alignment patterns (3x3 hollow squares) & vertical timing columns
    for &cx in align_cols {
        for &cy in &[1usize, height.saturating_sub(2)] {
            for r in cy.saturating_sub(1)..=(cy + 1).min(height.saturating_sub(1)) {
                for c in cx.saturating_sub(1)..=(cx + 1).min(width.saturating_sub(1)) {
                    push_cell(&mut cells, c, r, r != cy || c != cx, 2);
                }
            }
        }
        for r in 3..height.saturating_sub(3) {
            push_cell(&mut cells, cx, r, r.is_multiple_of(2), 1);
        }
    }

    let is_in_align_footprint =
        |col: usize| align_cols.iter().any(|&cx| col >= cx.saturating_sub(1) && col <= cx + 1);

    // 7. Horizontal timing patterns (excluding alignment pattern footprints)
    for c in 8..width.saturating_sub(3) {
        if !is_in_align_footprint(c) {
            push_cell(&mut cells, c, 0, c.is_multiple_of(2), 1);
        }
    }
    let bot_start = if height == 7 { 8 } else { 3 };
    for c in bot_start..width.saturating_sub(5) {
        if !is_in_align_footprint(c) {
            push_cell(&mut cells, c, height - 1, c.is_multiple_of(2), 1);
        }
    }

    // 8. Outer vertical timing patterns
    if height >= 13 {
        for r in 8..height.saturating_sub(3) {
            push_cell(&mut cells, 0, r, r.is_multiple_of(2), 1);
        }
    }
    if height >= 9 {
        for r in 3..height.saturating_sub(5) {
            push_cell(&mut cells, width - 1, r, r.is_multiple_of(2), 1);
        }
    }

    // 9. Immediate 1-module quiet-zone guards outside the 4 corners
    let width_f = width as f64;
    let height_f = height as f64;
    for c in 0..7.min(width) {
        cells.push(PatternCell { u: c as f64 + 0.5, v: -0.5, weight: -1 });
    }
    for r in 0..7.min(height) {
        cells.push(PatternCell { u: -0.5, v: r as f64 + 0.5, weight: -1 });
    }
    for dc in 1..=3 {
        cells.push(PatternCell { u: width_f - dc as f64 + 0.5, v: -0.5, weight: -1 });
    }
    for r in 0..3.min(height) {
        cells.push(PatternCell { u: width_f + 0.5, v: r as f64 + 0.5, weight: -1 });
    }
    for dr in 1..=5 {
        cells.push(PatternCell { u: width_f + 0.5, v: height_f - dr as f64 + 0.5, weight: -1 });
    }
    for dc in 1..=5 {
        cells.push(PatternCell { u: width_f - dc as f64 + 0.5, v: height_f + 0.5, weight: -1 });
    }
    if height > 7 {
        for dr in 1..=3 {
            cells.push(PatternCell { u: -0.5, v: height_f - dr as f64 + 0.5, weight: -1 });
        }
        for c in 0..3.min(width) {
            cells.push(PatternCell { u: c as f64 + 0.5, v: height_f + 0.5, weight: -1 });
        }
    }

    cells
}

/// Evaluate how well a candidate `Perspective` aligns with all fixed rMQR structural cells.
fn rmqr_fitness<S>(
    img: &PreparedImage<S>,
    perspective: &Perspective,
    pattern: &[PatternCell],
    multi_sample: bool,
) -> i32
where
    S: ImageBuffer,
{
    const OFFSETS_5: [(f64, f64); 5] =
        [(0.0, 0.0), (-0.28, 0.0), (0.28, 0.0), (0.0, -0.28), (0.0, 0.28)];
    const OFFSETS_1: [(f64, f64); 1] = [(0.0, 0.0)];

    let offsets: &[(f64, f64)] = if multi_sample { &OFFSETS_5 } else { &OFFSETS_1 };
    let img_w = img.width() as f64;
    let img_h = img.height() as f64;
    let mut score = 0i32;

    for cell in pattern {
        let mut cell_sum = 0i32;
        for &(du, dv) in offsets {
            let (px, py) = perspective.map_f64(cell.u + du, cell.v + dv);
            if px >= 0.0 && py >= 0.0 && px < img_w && py < img_h {
                let dark = img.get_pixel_byte(trunc_to_usize(px), trunc_to_usize(py)) != 0;
                cell_sum += if dark { 1 } else { -1 };
            }
        }
        score += cell_sum * cell.weight;
    }

    score
}

/// Refine the 4 sub-pixel symbol corners `[TL, TR, BR, BL]` via coarse-to-fine
/// coordinate descent with coupled edge moves to maximize structural fitness.
///
/// Optimizing corners directly (rather than raw homography matrix entries) allows
/// perspective terms `(c[6], c[7])` to emerge freely even from a purely affine
/// initialization, while coupled edge moves prevent stalling on shear/scale valleys.
fn jiggle_rmqr_corners<S>(
    img: &PreparedImage<S>,
    mut corners: [(f64, f64); 4],
    width: usize,
    height: usize,
    module_size: f64,
    pattern: &[PatternCell],
    multi_sample: bool,
) -> ([(f64, f64); 4], i32)
where
    S: ImageBuffer,
{
    let width_f = width as f64;
    let height_f = height as f64;
    let Some(init_p) = Perspective::create_f64(&corners, width_f, height_f) else {
        return (corners, i32::MIN);
    };

    let samples_per_cell = if multi_sample { 5 } else { 1 };
    let max_possible: i32 = pattern.iter().map(|c| c.weight.abs() * samples_per_cell).sum();
    let mut best_score = rmqr_fitness(img, &init_p, pattern, multi_sample);

    crate::debug_log!(
        "[rMQR Grid] Corner jiggle start: fitness={}/{} ({:.1}%)",
        best_score,
        max_possible,
        if max_possible > 0 {
            100.0 * f64::from(best_score) / f64::from(max_possible)
        } else {
            0.0
        }
    );

    let already_tight = max_possible > 0 && f64::from(best_score) >= f64::from(max_possible) * 0.96;
    let step_scales: &[f64] =
        if already_tight { &[0.35, 0.18, 0.08] } else { &[1.6, 0.8, 0.4, 0.2, 0.1, 0.05] };

    let try_trial =
        |trial: [(f64, f64); 4], corners: &mut [(f64, f64); 4], best_score: &mut i32| {
            if let Some(p) = Perspective::create_f64(&trial, width_f, height_f)
                && is_valid_symbol_perspective(&p, width_f, height_f)
            {
                let score = rmqr_fitness(img, &p, pattern, multi_sample);
                if score > *best_score {
                    *best_score = score;
                    *corners = trial;
                }
            }
        };

    for &scale in step_scales {
        let step = (module_size * scale).max(0.25);

        // Adjust left-bottom (BL) and left-top (TL) first so a TR-bracket-anchored quad
        // with an accurate right edge fixes a noisy BL before shifting TR/BR.
        for corner_idx in [3usize, 0] {
            for sign in [-1.0, 1.0] {
                let d = sign * step;

                let mut t = corners;
                if let Some(c) = t.get_mut(corner_idx) {
                    c.0 += d;
                }
                try_trial(t, &mut corners, &mut best_score);

                let mut t = corners;
                if let Some(c) = t.get_mut(corner_idx) {
                    c.1 += d;
                }
                try_trial(t, &mut corners, &mut best_score);
            }
        }

        // Coupled edge moves: right-edge shift, right-edge perspective squeeze/expand,
        // bottom-edge shift, top-edge shift.
        for sign in [-1.0, 1.0] {
            let d = sign * step;

            // Translate right edge (TR + BR) in X and Y
            let mut t = corners;
            t[1].0 += d;
            t[2].0 += d;
            try_trial(t, &mut corners, &mut best_score);

            let mut t = corners;
            t[1].1 += d;
            t[2].1 += d;
            try_trial(t, &mut corners, &mut best_score);

            // Perspective foreshortening of right edge height (TR vs BR)
            let mut t = corners;
            t[1].1 += d;
            t[2].1 -= d;
            try_trial(t, &mut corners, &mut best_score);

            let mut t = corners;
            t[1].0 += d;
            t[2].0 -= d;
            try_trial(t, &mut corners, &mut best_score);

            // Translate bottom edge (BL + BR) in X and Y
            let mut t = corners;
            t[2].0 += d;
            t[3].0 += d;
            try_trial(t, &mut corners, &mut best_score);

            let mut t = corners;
            t[2].1 += d;
            t[3].1 += d;
            try_trial(t, &mut corners, &mut best_score);
        }

        // Individual corner (x, y) adjustments
        for corner_idx in 0..4 {
            for sign in [-1.0, 1.0] {
                let d = sign * step;

                let mut t = corners;
                if let Some(c) = t.get_mut(corner_idx) {
                    c.0 += d;
                }
                try_trial(t, &mut corners, &mut best_score);

                let mut t = corners;
                if let Some(c) = t.get_mut(corner_idx) {
                    c.1 += d;
                }
                try_trial(t, &mut corners, &mut best_score);
            }
        }
    }

    crate::debug_log!(
        "[rMQR Grid] Corner jiggle end: fitness={}/{} ({:.1}%)",
        best_score,
        max_possible,
        if max_possible > 0 {
            100.0 * f64::from(best_score) / f64::from(max_possible)
        } else {
            0.0
        }
    );

    (corners, best_score)
}

// ============================================================================
// ALIGNMENT-PATTERN-ANCHORED PIECEWISE HOMOGRAPHY
// ============================================================================

#[inline]
fn map_with_strips_or_persp(
    strips: &[StripHomography],
    persp: &Perspective,
    u: f64,
    v: f64,
) -> (f64, f64) {
    if !strips.is_empty() {
        for strip in strips {
            if u >= strip.col_start && u <= strip.col_end {
                return strip.map(u, v);
            }
        }
        if u < 0.0
            && let Some(first) = strips.first()
        {
            return first.map(u, v);
        }
        if let Some(last) = strips.last() {
            return last.map(u, v);
        }
    }
    persp.map_f64(u, v)
}

#[derive(Debug, Clone, Copy)]
struct AlignmentCandidate {
    score: f64,
    du: f64,
    dv: f64,
    pt: (f64, f64),
    u_vec: (f64, f64),
    v_vec: (f64, f64),
}

/// Build piecewise strip homographies anchored on detected top/bottom 3x3 alignment
/// pattern pairs along wide rMQR symbols (`W >= 43`).
///
/// Each strip `[u_k, u_{k+1}]` gets its own local 4-point homography only when its
/// structural fitness matches or improves upon the global `perspective`, absorbing
/// barrel lens distortion and cylindrical curvature while remaining strictly non-regressing.
fn build_alignment_strips<S>(
    img: &PreparedImage<S>,
    width: usize,
    height: usize,
    global_persp: &Perspective,
    module_size: f64,
    pattern: &[PatternCell],
    multi_sample: bool,
) -> Vec<StripHomography>
where
    S: ImageBuffer,
{
    let align_cols = get_alignment_positions(width);
    if align_cols.is_empty() || module_size < 3.0 || height < 5 {
        return Vec::new();
    }

    let width_f = width as f64;
    let height_f = height as f64;
    let v_top = 1.5;
    let v_bot = height_f - 1.5;
    let v_span = v_bot - v_top;
    if v_span <= 1.0 {
        return Vec::new();
    }

    // Collect verified control ribs: (u_col_center, top_anchor, bot_anchor)
    type ControlRib = (f64, (f64, f64), (f64, f64));
    let mut ribs: Vec<ControlRib> = Vec::with_capacity(align_cols.len() + 2);
    let left_t = global_persp.map_f64(0.0, v_top);
    let left_b = global_persp.map_f64(0.0, v_bot);
    ribs.push((0.0, left_t, left_b));

    let right_t_init = global_persp.map_f64(width_f, v_top);
    let sym_axis = {
        let dx = right_t_init.0 - left_t.0;
        let dy = right_t_init.1 - left_t.1;
        let len = dx.hypot(dy);
        if len > f64::EPSILON { (dx / len, dy / len) } else { (1.0, 0.0) }
    };

    let mut verified_align_pairs = 0usize;
    let mut prev_proj = left_t.0 * sym_axis.0 + left_t.1 * sym_axis.1;

    for &cx in align_cols {
        let u_c = cx as f64 + 0.5;
        let top_cands =
            find_alignment_pattern_candidates(img, global_persp, u_c, v_top, true, width);
        let bot_cands =
            find_alignment_pattern_candidates(img, global_persp, u_c, v_bot, false, width);

        if let Some((t_cand, b_cand)) = select_best_alignment_pair(&top_cands, &bot_cands, v_span) {
            let t_pt = find_white_centroid_oriented(
                img,
                t_cand.pt.0,
                t_cand.pt.1,
                t_cand.u_vec,
                t_cand.v_vec,
            );
            let b_pt = find_white_centroid_oriented(
                img,
                b_cand.pt.0,
                b_cand.pt.1,
                b_cand.u_vec,
                b_cand.v_vec,
            );
            let cur_proj = t_pt.0 * sym_axis.0 + t_pt.1 * sym_axis.1;
            if cur_proj > prev_proj + module_size * 4.0 {
                ribs.push((u_c, t_pt, b_pt));
                prev_proj = cur_proj;
                verified_align_pairs += 1;
            }
        }
    }

    if verified_align_pairs == 0 {
        return Vec::new();
    }

    ribs.push((
        width_f,
        global_persp.map_f64(width_f, v_top),
        global_persp.map_f64(width_f, v_bot),
    ));

    let num_strips = ribs.len().saturating_sub(1);
    let mut strips = Vec::with_capacity(num_strips);
    let mut improved_count = 0usize;

    for (strip_idx, pair) in ribs.windows(2).enumerate() {
        let [left_rib, right_rib] = pair else {
            continue;
        };
        let (u0, t0, mut b0) = *left_rib;
        let (u1, mut t1, mut b1) = *right_rib;
        let u_span = u1 - u0;
        if u_span <= 1.0 {
            continue;
        }

        // Refine outer end-ribs locally on the first and last short strips so residual
        // BL/TR/BR corner drift (e.g. from finder extrapolation) does not degrade edge strips.
        let max_anchor_shift = (module_size * 1.2).max(4.0);
        if strip_idx == 0 {
            b0 = refine_strip_anchor(
                img,
                [t0, t1, b1, b0],
                StripCorner::BottomLeft,
                u0,
                u1,
                v_top,
                v_span,
                max_anchor_shift,
                pattern,
                multi_sample,
            );
        }
        if strip_idx + 1 == num_strips {
            t1 = refine_strip_anchor(
                img,
                [t0, t1, b1, b0],
                StripCorner::TopRight,
                u0,
                u1,
                v_top,
                v_span,
                max_anchor_shift,
                pattern,
                multi_sample,
            );
            b1 = refine_strip_anchor(
                img,
                [t0, t1, b1, b0],
                StripCorner::BottomRight,
                u0,
                u1,
                v_top,
                v_span,
                max_anchor_shift,
                pattern,
                multi_sample,
            );
        }

        let local_opt = Perspective::create_f64(&[t0, t1, b1, b0], u_span, v_span);
        let chosen = if let Some(local_p) = local_opt {
            let local_strip =
                StripHomography { col_start: u0, col_end: u1, v_top, perspective: local_p };
            let local_score =
                strip_structural_fitness(img, u0, u1, pattern, multi_sample, |u, v| {
                    local_strip.map(u, v)
                });
            let global_score =
                strip_structural_fitness(img, u0, u1, pattern, multi_sample, |u, v| {
                    global_persp.map_f64(u, v)
                });

            if local_score >= global_score {
                if local_score > global_score {
                    improved_count += 1;
                }
                local_strip
            } else {
                let g_t0 = global_persp.map_f64(u0, v_top);
                let g_t1 = global_persp.map_f64(u1, v_top);
                let g_b1 = global_persp.map_f64(u1, v_bot);
                let g_b0 = global_persp.map_f64(u0, v_bot);
                let Some(gp) = Perspective::create_f64(&[g_t0, g_t1, g_b1, g_b0], u_span, v_span)
                else {
                    return Vec::new();
                };
                StripHomography { col_start: u0, col_end: u1, v_top, perspective: gp }
            }
        } else {
            return Vec::new();
        };

        strips.push(chosen);
    }

    crate::debug_log!(
        "[rMQR Grid] Alignment mesh: {}/{} pairs anchored, {}/{} strips improved fitness",
        verified_align_pairs,
        align_cols.len(),
        improved_count,
        strips.len()
    );

    strips
}

#[derive(Debug, Clone, Copy)]
enum StripCorner {
    TopRight,
    BottomRight,
    BottomLeft,
}

impl StripCorner {
    #[inline]
    fn get(self, quad: &[(f64, f64); 4]) -> (f64, f64) {
        match self {
            Self::TopRight => quad[1],
            Self::BottomRight => quad[2],
            Self::BottomLeft => quad[3],
        }
    }

    #[inline]
    fn set(self, quad: &mut [(f64, f64); 4], pt: (f64, f64)) {
        match self {
            Self::TopRight => quad[1] = pt,
            Self::BottomRight => quad[2] = pt,
            Self::BottomLeft => quad[3] = pt,
        }
    }
}

#[expect(
    clippy::too_many_arguments,
    reason = "internal coordinate-descent refiner for a single outer strip anchor point"
)]
fn refine_strip_anchor<S>(
    img: &PreparedImage<S>,
    mut quad: [(f64, f64); 4],
    corner: StripCorner,
    u0: f64,
    u1: f64,
    v_top: f64,
    v_span: f64,
    max_shift: f64,
    pattern: &[PatternCell],
    multi_sample: bool,
) -> (f64, f64)
where
    S: ImageBuffer,
{
    let u_span = u1 - u0;
    let initial = corner.get(&quad);
    let eval = |q: &[(f64, f64); 4]| -> Option<i32> {
        let p = Perspective::create_f64(q, u_span, v_span)?;
        let strip = StripHomography { col_start: u0, col_end: u1, v_top, perspective: p };
        Some(strip_structural_fitness(img, u0, u1, pattern, multi_sample, |u, v| strip.map(u, v)))
    };

    let Some(mut best_score) = eval(&quad) else {
        return initial;
    };

    for step in [2.0f64, 1.0, 0.5] {
        for _ in 0..3 {
            let mut improved = false;
            let orig = corner.get(&quad);
            for (dx, dy) in [(-step, 0.0), (step, 0.0), (0.0, -step), (0.0, step)] {
                let next = (orig.0 + dx, orig.1 + dy);
                if (next.0 - initial.0).hypot(next.1 - initial.1) > max_shift {
                    continue;
                }
                corner.set(&mut quad, next);
                if let Some(s) = eval(&quad)
                    && s > best_score
                {
                    best_score = s;
                    improved = true;
                    break;
                }
            }
            if !improved {
                corner.set(&mut quad, orig);
                break;
            }
        }
    }

    corner.get(&quad)
}

fn select_best_alignment_pair(
    top_cands: &[AlignmentCandidate],
    bot_cands: &[AlignmentCandidate],
    v_span: f64,
) -> Option<(AlignmentCandidate, AlignmentCandidate)> {
    let mut best: Option<(f64, AlignmentCandidate, AlignmentCandidate)> = None;

    for &top in top_cands {
        for &bot in bot_cands {
            let du_diff = (top.du - bot.du).abs();
            if du_diff > 2.5 {
                continue;
            }
            let h_ratio = (v_span + bot.dv - top.dv) / v_span;
            if !(0.55..=1.55).contains(&h_ratio) {
                continue;
            }
            // Prefer strong 3x3 ring + flanking timing matches whose top and bottom
            // horizontal shifts agree (as enforced by cylindrical projection).
            let pair_score = top.score + bot.score
                - 0.65 * du_diff
                - 0.06 * (top.du.abs() + bot.du.abs())
                - 0.06 * (top.dv.abs() + bot.dv.abs());
            if best.as_ref().is_none_or(|b| pair_score > b.0) {
                best = Some((pair_score, top, bot));
            }
        }
    }

    best.map(|(_, t, b)| (t, b))
}

fn strip_structural_fitness<S, F>(
    img: &PreparedImage<S>,
    u_start: f64,
    u_end: f64,
    pattern: &[PatternCell],
    multi_sample: bool,
    map_fn: F,
) -> i32
where
    S: ImageBuffer,
    F: Fn(f64, f64) -> (f64, f64),
{
    const OFFSETS_5: [(f64, f64); 5] =
        [(0.0, 0.0), (-0.28, 0.0), (0.28, 0.0), (0.0, -0.28), (0.0, 0.28)];
    const OFFSETS_1: [(f64, f64); 1] = [(0.0, 0.0)];

    let offsets: &[(f64, f64)] = if multi_sample { &OFFSETS_5 } else { &OFFSETS_1 };
    let img_w = img.width() as f64;
    let img_h = img.height() as f64;
    let mut score = 0i32;

    for cell in pattern {
        if cell.u < u_start || cell.u > u_end {
            continue;
        }
        let mut cell_sum = 0i32;
        for &(du, dv) in offsets {
            let (px, py) = map_fn(cell.u + du, cell.v + dv);
            if px >= 0.0 && py >= 0.0 && px < img_w && py < img_h {
                let dark = img.get_pixel_byte(trunc_to_usize(px), trunc_to_usize(py)) != 0;
                cell_sum += if dark { 1 } else { -1 };
            }
        }
        score += cell_sum * cell.weight;
    }

    score
}

/// Locate candidate 3x3 hollow alignment patterns near `(u_c, v_c)`, verifying
/// the white center, 8-connected black border ring, outer quiet zone, and flanking
/// timing pattern along row `0` (top) or `H - 1` (bottom).
fn find_alignment_pattern_candidates<S>(
    img: &PreparedImage<S>,
    persp: &Perspective,
    u_c: f64,
    v_c: f64,
    is_top: bool,
    symbol_width: usize,
) -> Vec<AlignmentCandidate>
where
    S: ImageBuffer,
{
    const RING: [(f64, f64); 8] = [
        (-1.0, -1.0),
        (0.0, -1.0),
        (1.0, -1.0),
        (-1.0, 0.0),
        (1.0, 0.0),
        (-1.0, 1.0),
        (0.0, 1.0),
        (1.0, 1.0),
    ];
    // Flanking timing modules on the outer symbol edge (row 0 or row H-1)
    const FLANK_TIMING: [(f64, bool); 6] =
        [(-4.0, false), (-3.0, true), (-2.0, false), (2.0, false), (3.0, true), (4.0, false)];

    let est = persp.map_f64(u_c, v_c);
    let pu = persp.map_f64(u_c + 1.0, v_c);
    let pv = persp.map_f64(u_c, v_c + 1.0);
    let u_vec = (pu.0 - est.0, pu.1 - est.1);
    let v_vec = (pv.0 - est.0, pv.1 - est.1);
    let local_ms = (u_vec.0.hypot(u_vec.1) + v_vec.0.hypot(v_vec.1)) * 0.5;
    if local_ms < 2.0 {
        return Vec::new();
    }

    let img_w = img.width() as f64;
    let img_h = img.height() as f64;
    let qz_dv = if is_top { -2.0 } else { 2.0 };
    let edge_dv = if is_top { -1.0 } else { 1.0 };

    // Cylindrical curvature shifts interior alignment columns horizontally by up to
    // ~5.5% of the symbol width relative to a global planar homography.
    let max_du_steps = round_to_i32((symbol_width as f64 * 0.055).clamp(2.5, 7.5) * 4.0);
    let max_dv_steps = 16i32; // +/- 4.0 modules vertically

    let sample_is_black = |x: f64, y: f64| -> Option<bool> {
        if x < 0.0 || y < 0.0 || x >= img_w || y >= img_h {
            return None;
        }
        Some(img.get_pixel_byte(trunc_to_usize(x), trunc_to_usize(y)) != 0)
    };

    let mut raw_hits: Vec<AlignmentCandidate> = Vec::new();

    for iv in -max_dv_steps..=max_dv_steps {
        let dv = f64::from(iv) * 0.25;
        for iu in -max_du_steps..=max_du_steps {
            let du = f64::from(iu) * 0.25;
            let cx = est.0 + du * u_vec.0 + dv * v_vec.0;
            let cy = est.1 + du * u_vec.1 + dv * v_vec.1;

            // Fast-fail: alignment center module must be WHITE
            if sample_is_black(cx, cy) != Some(false) {
                continue;
            }

            // Outer quiet-zone guard immediately outside row 0 / H-1 must be WHITE
            let qx = cx + qz_dv * v_vec.0;
            let qy = cy + qz_dv * v_vec.1;
            if sample_is_black(qx, qy) == Some(true) {
                continue;
            }

            // Score the 8 black ring modules
            let mut ring_hits = 0u32;
            for &(ru, rv) in &RING {
                let rx = cx + ru * u_vec.0 + rv * v_vec.0;
                let ry = cy + ru * u_vec.1 + rv * v_vec.1;
                if sample_is_black(rx, ry) == Some(true) {
                    ring_hits += 1;
                }
            }
            if ring_hits < 7 {
                continue;
            }

            // Verify flanking white quiet zone and flanking alternating timing pattern
            let mut qz_white = 1u32;
            for ru in [-1.0f64, 1.0] {
                let x = cx + ru * u_vec.0 + qz_dv * v_vec.0;
                let y = cy + ru * u_vec.1 + qz_dv * v_vec.1;
                if sample_is_black(x, y) != Some(true) {
                    qz_white += 1;
                }
            }
            if qz_white < 2 {
                continue;
            }

            let mut timing_hits = 0u32;
            for &(tu, expect_black) in &FLANK_TIMING {
                let tx = cx + tu * u_vec.0 + edge_dv * v_vec.0;
                let ty = cy + tu * u_vec.1 + edge_dv * v_vec.1;
                if sample_is_black(tx, ty) == Some(expect_black) {
                    timing_hits += 1;
                }
            }

            let score =
                f64::from(ring_hits) * 1.5 + f64::from(timing_hits) * 1.25 + f64::from(qz_white);
            raw_hits.push(AlignmentCandidate { score, du, dv, pt: (cx, cy), u_vec, v_vec });
        }
    }

    raw_hits.sort_by(|a, b| {
        b.score
            .total_cmp(&a.score)
            .then_with(|| (a.du * a.du + a.dv * a.dv).total_cmp(&(b.du * b.du + b.dv * b.dv)))
    });

    // Non-maximum suppression keeping up to 8 distinct alignment pattern peaks
    let mut selected: Vec<AlignmentCandidate> = Vec::with_capacity(8);
    for cand in raw_hits {
        let too_close = selected.iter().any(|s| (cand.du - s.du).hypot(cand.dv - s.dv) < 1.5);
        if too_close {
            continue;
        }
        selected.push(cand);
        if selected.len() >= 8 {
            break;
        }
    }

    selected
}

/// Compute the sub-pixel centroid of the white 1x1 center module of a 3x3 alignment
/// pattern inside `[-0.85, +0.85]^2` in local `(u, v)` coordinates.
fn find_white_centroid_oriented<S>(
    img: &PreparedImage<S>,
    cx: f64,
    cy: f64,
    u_vec: (f64, f64),
    v_vec: (f64, f64),
) -> (f64, f64)
where
    S: ImageBuffer,
{
    let det = u_vec.0 * v_vec.1 - u_vec.1 * v_vec.0;
    if det.abs() < f64::EPSILON {
        return (cx, cy);
    }

    let extent = 0.85;
    let half_w = (u_vec.0.abs() + v_vec.0.abs()) * extent;
    let half_h = (u_vec.1.abs() + v_vec.1.abs()) * extent;

    let max_x = img.width().saturating_sub(1);
    let max_y = img.height().saturating_sub(1);
    let sx_min = trunc_to_usize((cx - half_w).floor()).min(max_x);
    let sx_max = trunc_to_usize((cx + half_w).ceil()).min(max_x);
    let sy_min = trunc_to_usize((cy - half_h).floor()).min(max_y);
    let sy_max = trunc_to_usize((cy + half_h).ceil()).min(max_y);

    let inv_det = 1.0 / det;
    let mut tx = 0.0;
    let mut ty = 0.0;
    let mut tm = 0.0;

    for py in sy_min..=sy_max {
        let dy = (py as f64 + 0.5) - cy;
        for px in sx_min..=sx_max {
            if img.get_pixel_byte(px, py) != 0 {
                continue;
            }
            let dx = (px as f64 + 0.5) - cx;
            let du = (dx * v_vec.1 - dy * v_vec.0) * inv_det;
            let dv = (u_vec.0 * dy - u_vec.1 * dx) * inv_det;
            if du.abs() <= extent && dv.abs() <= extent {
                tx += px as f64 + 0.5;
                ty += py as f64 + 0.5;
                tm += 1.0;
            }
        }
    }

    if tm > 0.0 { (tx / tm, ty / tm) } else { (cx, cy) }
}

#[inline]
#[expect(
    clippy::cast_possible_truncation,
    reason = "refined image corner coordinates stay within i32 bounds"
)]
fn round_to_i32(v: f64) -> i32 {
    v.round() as i32
}

#[inline]
#[expect(
    clippy::cast_possible_truncation,
    reason = "caller ensures non-negative pixel coordinates within image bounds"
)]
fn trunc_to_usize(v: f64) -> usize {
    v.max(0.0) as usize
}

#[inline(always)]
fn is_pixel_black<S>(img: &PreparedImage<S>, x: f64, y: f64) -> bool
where
    S: ImageBuffer,
{
    if x < 0.0 || y < 0.0 {
        return false;
    }
    let ix = trunc_to_usize(x);
    let iy = trunc_to_usize(y);
    if ix >= img.width() || iy >= img.height() {
        return false;
    }
    img.get_pixel_byte(ix, iy) != 0
}

// ============================================================================
// BAND CREATION
// ============================================================================

fn create_band_from_perspective(
    col_start: usize,
    col_end: usize,
    height: usize,
    perspective: &Perspective,
    _module_size: f64,
) -> BandTransform {
    // IMPORTANT: We need to compute transforms such that when we later call
    // map(col + 0.5, row + 0.5), we get the CENTER of module (col, row).
    //
    // The perspective maps integer coordinates to grid corners:
    // perspective.map(0, 0) = top-left corner of module (0,0)
    // perspective.map(1, 0) = top-left corner of module (1,0) = top-right corner of module (0,0)
    //
    // So perspective.map(col + 0.5, row + 0.5) gives the CENTER of module (col, row).
    //
    // For BandTransform, we want:
    // band.map(col + 0.5, row + 0.5) = perspective.map(col + 0.5, row + 0.5)
    //
    // With band.map implementation:
    // x = origin_x + (col + 0.5 - col_start) * ux + (row + 0.5) * vx
    //
    // For this to equal perspective.map(col + 0.5, row + 0.5), we set:
    // origin = perspective.map(col_start, 0)  (the corner)
    // Then band.map(col_start + 0.5, 0.5) = origin + 0.5*ux + 0.5*vx
    //                                      = perspective.map(col_start, 0) + 0.5*ux + 0.5*vx
    //
    // This should equal perspective.map(col_start + 0.5, 0.5).
    // The affine approximation assumes:
    // perspective.map(col_start + 0.5, 0.5) ≈ perspective.map(col_start, 0) + 0.5*ux + 0.5*vx
    //
    // This is accurate for affine transforms, but perspective can have error.
    // For better accuracy, we compute unit vectors from module centers directly.

    // Get reference points using sub-pixel MODULE CENTERS for better accuracy
    let p_center_start = perspective.map_f64(col_start as f64 + 0.5, 0.5);
    let p_center_end = perspective.map_f64(col_end as f64 - 0.5, 0.5);
    let p_center_bottom = perspective.map_f64(col_start as f64 + 0.5, height as f64 - 0.5);

    let cols = (col_end - col_start) as f64;
    let rows = height as f64;

    // Unit vector in column direction (from center of first module to center of last module)
    // We have (cols - 1) intervals between first and last module centers
    let col_intervals = (cols - 1.0).max(1.0);
    let ux = (p_center_end.0 - p_center_start.0) / col_intervals;
    let uy = (p_center_end.1 - p_center_start.1) / col_intervals;

    // Unit vector in row direction (from center of first row to center of last row)
    let row_intervals = (rows - 1.0).max(1.0);
    let vx = (p_center_bottom.0 - p_center_start.0) / row_intervals;
    let vy = (p_center_bottom.1 - p_center_start.1) / row_intervals;

    // Origin: when we call map(col_start + 0.5, 0.5), we want to get p_center_start
    // map(col + 0.5, row + 0.5) = origin + (col + 0.5 - col_start) * u + (row + 0.5) * v
    // For col = col_start, row = 0:
    // p_center_start = origin + 0.5 * u + 0.5 * v
    // origin = p_center_start - 0.5 * u - 0.5 * v
    let origin_x = p_center_start.0 - 0.5 * ux - 0.5 * vx;
    let origin_y = p_center_start.1 - 0.5 * uy - 0.5 * vy;

    BandTransform { col_start, col_end, origin_x, origin_y, ux, uy, vx, vy }
}

/// Create simple bands from perspective and dimensions (no region needed)
fn create_simple_bands_from_perspective(
    width: usize,
    height: usize,
    perspective: &Perspective,
    module_size: f64,
) -> Vec<BandTransform> {
    let mut bands = Vec::new();
    let mut col = 0usize;

    // Get alignment positions for this width (vertical timing columns)
    let align_cols = get_alignment_positions(width);

    while col < width {
        // Find next band boundary
        let mut band_end = col + BAND_WIDTH_MODULES;

        // Align band boundary to alignment pattern if nearby
        for &ac in align_cols {
            if ac > col && ac < band_end + 3 && ac > band_end.saturating_sub(3) {
                band_end = ac;
                break;
            }
        }

        band_end = band_end.min(width);

        let band = create_band_from_perspective(col, band_end, height, perspective, module_size);

        crate::debug_log!(
            "[rMQR Grid] Perspective Band {}: cols [{}, {}), origin ({:.1}, {:.1}), u=({:.3}, {:.3}), v=({:.3}, {:.3})",
            bands.len(),
            band.col_start,
            band.col_end,
            band.origin_x,
            band.origin_y,
            band.ux,
            band.uy,
            band.vx,
            band.vy
        );

        bands.push(band);

        col = band_end;
    }

    bands
}

// ============================================================================
// GRID IMAGE (RectBitGrid IMPLEMENTATION)
// ============================================================================

pub struct RmqrRefGridImage<'a, S> {
    pub grid: RmqrGridLocation,
    pub img: &'a PreparedImage<S>,
}

impl<S> RmqrRefGridImage<'_, S>
where
    S: ImageBuffer,
{
    /// Get image pixel coordinates for a grid cell center via the alignment-anchored
    /// piecewise homography (or global perspective when no strips are active).
    pub fn get_pixel_coords(&self, row: usize, col: usize) -> (f64, f64) {
        self.grid.map_symbol(col as f64 + 0.5, row as f64 + 0.5)
    }
}

impl<S> RectBitGrid for RmqrRefGridImage<'_, S>
where
    S: ImageBuffer,
{
    fn width(&self) -> usize {
        self.grid.width
    }
    fn height(&self) -> usize {
        self.grid.height
    }

    fn bit(&self, row: usize, col: usize) -> bool {
        if self.grid.module_size < MIN_MODULE_SIZE_FOR_SIMPLE_SAMPLE {
            return self.sample_module_enhanced(row, col);
        }

        let (px, py) = self.get_pixel_coords(row, col);
        if px < 0.0 || py < 0.0 {
            return false;
        }
        let x = trunc_to_usize(px);
        let y = trunc_to_usize(py);
        if x >= self.img.width() || y >= self.img.height() {
            return false;
        }

        self.img.get_pixel_byte(x, y) != 0
    }

    fn get_pixel_coords(&self, row: usize, col: usize) -> Option<(f64, f64)> {
        Some(RmqrRefGridImage::get_pixel_coords(self, row, col))
    }

    fn bit_confidence(&self, row: usize, col: usize) -> u8 {
        const OFFSETS: [(f64, f64); 5] = [
            (0.0, 0.0),
            (-SAMPLE_SYMBOL_OFFSET, 0.0),
            (SAMPLE_SYMBOL_OFFSET, 0.0),
            (0.0, -SAMPLE_SYMBOL_OFFSET),
            (0.0, SAMPLE_SYMBOL_OFFSET),
        ];

        let u0 = col as f64 + 0.5;
        let v0 = row as f64 + 0.5;
        let img_w = self.img.width();
        let img_h = self.img.height();

        let mut total = 0u32;
        let mut black = 0u32;
        let mut margin_sum = 0u32;

        for (du, dv) in OFFSETS {
            let (px, py) = self.grid.map_symbol(u0 + du, v0 + dv);
            if px < 0.0 || py < 0.0 {
                continue;
            }
            let sx = trunc_to_usize(px);
            let sy = trunc_to_usize(py);
            if sx < img_w && sy < img_h {
                total += 1;
                if self.img.get_pixel_byte(sx, sy) != 0 {
                    black += 1;
                }
                margin_sum += u32::from(self.img.get_pixel_confidence(sx, sy));
            }
        }

        if total == 0 {
            return 0;
        }

        // Spatial purity: 5/5 unanimous -> 1.0, 4/5 -> 0.65, 3/5 split -> 0.20
        let maj = black.max(total - black);
        let spatial_factor = if maj == total {
            1.0
        } else if maj * 5 >= total * 4 {
            0.65
        } else {
            0.20
        };

        // Grayscale binarization margin normalized so >= 40 gray levels = full certainty
        let avg_margin = f64::from(margin_sum) / f64::from(total);
        let margin_factor = (avg_margin / 40.0).min(1.0);

        #[expect(
            clippy::cast_possible_truncation,
            reason = "confidence is clamped to 0.0..=255.0 before rounding to u8"
        )]
        let conf = (spatial_factor * margin_factor * 255.0).round().clamp(0.0, 255.0) as u8;
        conf
    }
}

impl<S> RmqrRefGridImage<'_, S>
where
    S: ImageBuffer,
{
    /// Enhanced module sampling: majority vote over a 5-point cross in symbol space,
    /// staying inside the module interior under arbitrary rotation, shear, and perspective.
    fn sample_module_enhanced(&self, row: usize, col: usize) -> bool {
        const OFFSETS: [(f64, f64); 5] = [
            (0.0, 0.0),
            (-SAMPLE_SYMBOL_OFFSET, 0.0),
            (SAMPLE_SYMBOL_OFFSET, 0.0),
            (0.0, -SAMPLE_SYMBOL_OFFSET),
            (0.0, SAMPLE_SYMBOL_OFFSET),
        ];

        let u0 = col as f64 + 0.5;
        let v0 = row as f64 + 0.5;
        let img_w = self.img.width();
        let img_h = self.img.height();
        let mut total_count = 0usize;
        let mut black_count = 0usize;

        for (du, dv) in OFFSETS {
            let (px, py) = self.grid.map_symbol(u0 + du, v0 + dv);
            if px < 0.0 || py < 0.0 {
                continue;
            }
            let sx = trunc_to_usize(px);
            let sy = trunc_to_usize(py);
            if sx < img_w && sy < img_h {
                total_count += 1;
                if self.img.get_pixel_byte(sx, sy) != 0 {
                    black_count += 1;
                }
            }
        }

        if total_count == 0 {
            return false;
        }

        black_count > total_count / 2
    }
}
