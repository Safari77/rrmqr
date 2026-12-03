use crate::{
    geometry::Perspective,
    identify::Point,
    prepare::{AreaFiller, ColoredRegion, ImageBuffer, PixelColor, PreparedImage, Row},
};

/// A locator pattern of a QR grid
///
/// One of 3 corner patterns of a QR code. Can be found using a distinctive
/// 1:1:3:1:1 pattern of black-white zones.
///
/// Stores information about the corners of the capstone (NOT the grid), the
/// center point and the local `perspective` i.e. in which direction the grid is
/// likely skewed.
#[derive(Debug, Clone)]
pub struct CapStone {
    /// The 4 corners of the capstone
    pub corners: [Point; 4],
    /// The center point of the capstone
    pub center: Point,
    /// The local perspective of the capstone, i.e. in which direction(s) the
    /// capstone is skewed.
    pub c: Perspective,
}

/// Find all 'capstones' in a given image.
///
/// A Capstones is the locator pattern of a QR code. Every QR code has 3 of
/// these in 3 corners. This function finds these patterns by scanning the image
/// line by line for a distinctive 1:1:3:1:1 pattern of
/// black-white-black-white-black zones.
///
/// This improved version scans both horizontally AND vertically to handle
/// rotated QR codes where some finder patterns may only be detectable in
/// one orientation.
///
/// Returns a vector of [CapStones](struct.CapStone.html)
pub fn capstones_from_image<S>(img: &mut PreparedImage<S>) -> Vec<CapStone>
where
    S: ImageBuffer,
{
    let mut res = Vec::new();

    // Phase 1: Horizontal scanning (original behavior)
    scan_horizontal(img, &mut res);

    // Phase 2: Vertical scanning (new - for rotated QR codes)
    // This catches capstones whose 1:1:3:1:1 pattern runs vertically
    scan_vertical(img, &mut res);

    res
}

fn scan_horizontal<S>(img: &mut PreparedImage<S>, res: &mut Vec<CapStone>)
where
    S: ImageBuffer,
{
    for y in 0..img.height() {
        let mut finder = LineScanner::new(img.get_pixel_byte(0, y));
        for x in 1..img.width() {
            let linepos = match finder.advance(img.get_pixel_byte(x, y)) {
                Some(l) => l,
                None => continue,
            };

            if !is_capstone(img, &linepos, y) {
                continue;
            }

            if let Some(cap) = create_capstone(img, &linepos, y) {
                res.push(cap);
            }
        }

        // Insert a virtual white pixel (0) at the end
        if let Some(linepos) = finder.advance(0)
            && is_capstone(img, &linepos, y)
            && let Some(cap) = create_capstone(img, &linepos, y)
        {
            res.push(cap);
        }
    }
}

fn scan_vertical<S>(img: &mut PreparedImage<S>, res: &mut Vec<CapStone>)
where
    S: ImageBuffer,
{
    for x in 0..img.width() {
        let mut finder = LineScanner::new(img.get_pixel_byte(x, 0));
        for y in 1..img.height() {
            let linepos = match finder.advance(img.get_pixel_byte(x, y)) {
                Some(l) => l,
                None => continue,
            };

            if !is_capstone_vertical(img, &linepos, x) {
                continue;
            }

            if let Some(cap) = create_capstone_vertical(img, &linepos, x) {
                // Check for duplicates
                let dominated = res.iter().any(|existing| {
                    let dx = (existing.center.x - cap.center.x).abs();
                    let dy = (existing.center.y - cap.center.y).abs();
                    dx < 5 && dy < 5
                });

                if !dominated {
                    res.push(cap);
                }
            }
        }

        // Insert a virtual white pixel (0) at the end
        if let Some(linepos) = finder.advance(0)
            && is_capstone_vertical(img, &linepos, x)
            && let Some(cap) = create_capstone_vertical(img, &linepos, x)
        {
            let dominated = res.iter().any(|existing| {
                let dx = (existing.center.x - cap.center.x).abs();
                let dy = (existing.center.y - cap.center.y).abs();
                dx < 5 && dy < 5
            });

            if !dominated {
                res.push(cap);
            }
        }
    }
}

#[derive(Debug, Clone, Copy, Eq, PartialEq)]
struct LinePosition {
    left: usize,
    stone: usize,
    right: usize,
}

/// Find a possible capstone based on black/white transitions
///
/// ```bash
///     #######
///     #     #
/// --> # ### # <--
///     # ### #
///     # ### #
///     #     #
///     #######
/// ```
/// A capstone has a distinctive pattern of 1:1:3:1:1 of black-white
/// transitions. So a run of black is followed by a run of white of equal
/// length, followed by black with 3 times the length and so on.
///
/// This struct is meant to operate on a single line, with the first value in
/// the line given to `CapStoneFinder::new` and any following values given to
/// `CapStoneFinder::advance`
#[derive(Debug, Clone, Copy, Eq, PartialEq)]
struct LineScanner {
    lookbehind_buf: [usize; 5],
    last_color: u8,
    run_length: usize,
    color_changes: usize,
    current_position: usize,
}

impl LineScanner {
    /// Initialize a new LineScanner with the value of the first pixel in a line
    fn new(initial_byte: u8) -> Self {
        LineScanner {
            lookbehind_buf: [0; 5],
            last_color: initial_byte,
            run_length: 1,
            color_changes: 0,
            current_position: 0,
        }
    }

    /// Advance the position of the finder with the given color byte.
    /// 0 = White, 1 = Black
    #[inline(always)]
    fn advance(&mut self, pixel_byte: u8) -> Option<LinePosition> {
        self.current_position += 1;

        // No color change - just extend current run
        if self.last_color == pixel_byte {
            self.run_length += 1;
            return None;
        }

        self.last_color = pixel_byte;
        self.lookbehind_buf.rotate_left(1);
        self.lookbehind_buf[4] = self.run_length;
        self.run_length = 1;
        self.color_changes += 1;

        if self.test_for_capstone() {
            Some(LinePosition {
                left: self.current_position - self.lookbehind_buf.iter().sum::<usize>(),
                stone: self.current_position - self.lookbehind_buf[2..].iter().sum::<usize>(),
                right: self.current_position - self.lookbehind_buf[4],
            })
        } else {
            None
        }
    }

    /// Test if the observed pattern matches that of a capstone.
    #[inline(always)]
    fn test_for_capstone(&self) -> bool {
        // A capstone should look like > x xxx x < so we have to check after 5 color
        // changes and only if the newly observed color is white (0)
        if self.last_color == 0 && self.color_changes >= 5 {
            const CHECK: [usize; 5] = [1, 1, 3, 1, 1];
            let [b0, b1, _, b3, b4] = self.lookbehind_buf;
            let avg = (b0 + b1 + b3 + b4) / 4;
            let err = avg * 3 / 4;
            for (&run, &weight) in self.lookbehind_buf.iter().zip(CHECK.iter()) {
                if run < weight * avg - err || run > weight * avg + err {
                    return false;
                }
            }
            true
        } else {
            false
        }
    }
}

/// Determine if the given position is an unobserved capstone
///
/// This checks for a few things:
/// * The `left` and `right` positions are connected
/// * The `stone` position is **not** connected to the others
/// * The positions are unclaimed, i.e. not used for other capstones etc.
/// * The ratio between the size of `stone` position and the outer `ring`
///   position is roughly 37.5%
///
/// Returns `true` if all of the above are true, `false` otherwise
fn is_capstone<S>(img: &mut PreparedImage<S>, linepos: &LinePosition, y: usize) -> bool
where
    S: ImageBuffer,
{
    let ring_reg = img.get_region((linepos.right, y));
    let stone_reg = img.get_region((linepos.stone, y));

    if img.get_pixel_at(linepos.left, y) != img.get_pixel_at(linepos.right, y) {
        return false;
    }

    match (ring_reg, stone_reg) {
        (
            ColoredRegion::Unclaimed { color: ring_color, pixel_count: ring_count, .. },
            ColoredRegion::Unclaimed { color: stone_color, pixel_count: stone_count, .. },
        ) => {
            let ratio = stone_count * 100 / ring_count;
            // Verify that left is connected to right, and that stone is not connected
            // Also that the pixel counts roughly respect the 37.5% ratio
            ring_color != stone_color && 10 < ratio && ratio < 70
        }
        _ => false,
    }
}

/// Determine if the given position is an unobserved capstone (vertical scan)
fn is_capstone_vertical<S>(img: &mut PreparedImage<S>, linepos: &LinePosition, x: usize) -> bool
where
    S: ImageBuffer,
{
    // For vertical scan, linepos.left/right are now top/bottom y-coordinates
    let ring_reg = img.get_region((x, linepos.right));
    let stone_reg = img.get_region((x, linepos.stone));

    if img.get_pixel_at(x, linepos.left) != img.get_pixel_at(x, linepos.right) {
        return false;
    }

    match (ring_reg, stone_reg) {
        (
            ColoredRegion::Unclaimed { color: ring_color, pixel_count: ring_count, .. },
            ColoredRegion::Unclaimed { color: stone_color, pixel_count: stone_count, .. },
        ) => {
            let ratio = stone_count * 100 / ring_count;
            ring_color != stone_color && 10 < ratio && ratio < 70
        }
        _ => false,
    }
}

/// Create a capstone at the given position
///
/// * This determines the extend and perspective of the capstone at the given
///   position
/// * It marks the `ring` and `stone` of the capstone as reserved so that it may
///   not be detected again
///
/// Returns the `CapStone` at the given position
fn create_capstone<S>(
    img: &mut PreparedImage<S>,
    linepos: &LinePosition,
    y: usize,
) -> Option<CapStone>
where
    S: ImageBuffer,
{
    /* Find the corners of the ring */
    let start_point = Point { x: i32::try_from(linepos.right).ok()?, y: i32::try_from(y).ok()? };
    let first_corner_finder = FirstCornerFinder::new(start_point);
    let first_corner_finder =
        img.repaint_and_apply((linepos.right, y), PixelColor::Tmp1, first_corner_finder);
    let all_corner_finder = AllCornerFinder::new(start_point, first_corner_finder.best());
    let all_corner_finder =
        img.repaint_and_apply((linepos.right, y), PixelColor::CapStone, all_corner_finder);
    let corners = all_corner_finder.best();

    /* Set up the perspective transform and find the center */
    let c = Perspective::create(&corners, 7.0, 7.0)?;
    let center = c.map(3.5, 3.5);

    Some(CapStone { c, corners, center })
}

/// Create a capstone at the given position (vertical scan)
fn create_capstone_vertical<S>(
    img: &mut PreparedImage<S>,
    linepos: &LinePosition,
    x: usize,
) -> Option<CapStone>
where
    S: ImageBuffer,
{
    // For vertical scan, linepos positions are y-coordinates
    let start_point = Point { x: i32::try_from(x).ok()?, y: i32::try_from(linepos.right).ok()? };
    let first_corner_finder = FirstCornerFinder::new(start_point);
    let first_corner_finder =
        img.repaint_and_apply((x, linepos.right), PixelColor::Tmp1, first_corner_finder);
    let all_corner_finder = AllCornerFinder::new(start_point, first_corner_finder.best());
    let all_corner_finder =
        img.repaint_and_apply((x, linepos.right), PixelColor::CapStone, all_corner_finder);
    let corners = all_corner_finder.best();

    /* Set up the perspective transform and find the center */
    let c = Perspective::create(&corners, 7.0, 7.0)?;
    let center = c.map(3.5, 3.5);

    Some(CapStone { c, corners, center })
}

/// Find the a corner of a sheared rectangle.
///
/// This finds the point that is the farthest from a given reference point on
/// the rectangle. This point must be one corner
#[derive(Debug, Eq, PartialEq, Clone)]
struct FirstCornerFinder {
    initial: Point,
    best: Point,
    score: i32,
}

impl FirstCornerFinder {
    pub fn new(initial: Point) -> Self {
        FirstCornerFinder { initial, best: Default::default(), score: -1 }
    }

    pub fn best(self) -> Point {
        self.best
    }
}

impl AreaFiller for FirstCornerFinder {
    fn update(&mut self, row: Row) {
        let (Ok(ry), Ok(rl), Ok(rr)) =
            (i32::try_from(row.y), i32::try_from(row.left), i32::try_from(row.right))
        else {
            return;
        };

        let dy = ry - self.initial.y;
        let l_dx = rl - self.initial.x;
        let r_dx = rr - self.initial.x;

        let l_dist = l_dx * l_dx + dy * dy;
        let r_dist = r_dx * r_dx + dy * dy;

        if l_dist > self.score {
            self.score = l_dist;
            self.best = Point { x: rl, y: ry }
        }

        if r_dist > self.score {
            self.score = r_dist;
            self.best = Point { x: rr, y: ry }
        }
    }
}

/// Find the 4 corners of a rectangle
///
/// Expects an initial point in the rectangle as well as a known corner
///
/// The other corners are found by searching extreme points based on the line
/// between initial and corner point. The opposite corner must one of the points
/// that lie the farthest in the opposite direction. The 2 other corners are
/// those that are the farthest left and right from the reference line.
#[derive(Debug, Eq, PartialEq, Clone)]
struct AllCornerFinder {
    baseline: Point,
    best: [Point; 4],
    scores: [i32; 4],
}

impl AllCornerFinder {
    pub fn new(initial: Point, corner: Point) -> Self {
        let baseline = Point { x: corner.x - initial.x, y: corner.y - initial.y };

        let parallel_score = initial.x * baseline.x + initial.y * baseline.y;
        let orthogonal_score = -initial.x * baseline.y + initial.y * baseline.x;

        AllCornerFinder {
            baseline,
            best: [initial; 4],
            scores: [parallel_score, orthogonal_score, -parallel_score, -orthogonal_score],
        }
    }

    pub fn best(self) -> [Point; 4] {
        self.best
    }
}

impl AreaFiller for AllCornerFinder {
    fn update(&mut self, row: Row) {
        let (Ok(ry), Ok(rl), Ok(rr)) =
            (i32::try_from(row.y), i32::try_from(row.left), i32::try_from(row.right))
        else {
            return;
        };

        let l_par_score = rl * self.baseline.x + ry * self.baseline.y;
        let l_ort_score = -rl * self.baseline.y + ry * self.baseline.x;
        let l_scores = [l_par_score, l_ort_score, -l_par_score, -l_ort_score];

        let r_par_score = rr * self.baseline.x + ry * self.baseline.y;
        let r_ort_score = -rr * self.baseline.y + ry * self.baseline.x;
        let r_scores = [r_par_score, r_ort_score, -r_par_score, -r_ort_score];

        for (((&l_score, &r_score), score), best) in l_scores
            .iter()
            .zip(r_scores.iter())
            .zip(self.scores.iter_mut())
            .zip(self.best.iter_mut())
        {
            if l_score > *score {
                *score = l_score;
                *best = Point { x: rl, y: ry };
            }

            if r_score > *score {
                *score = r_score;
                *best = Point { x: rr, y: ry };
            }
        }
    }
}

/// Fallback 7x7 finder detector that tolerates noise bridges, broken rings,
/// scratch-merged outer borders, and arbitrary rotations (`0°..90°`).
pub(crate) fn find_bridged_capstones<S>(img: &PreparedImage<S>) -> Vec<CapStone>
where
    S: ImageBuffer,
{
    let w = img.width();
    let h = img.height();
    if w < 14 || h < 14 {
        return Vec::new();
    }

    #[derive(Clone, Copy)]
    struct FinderHit {
        score: f64,
        cx: f64,
        cy: f64,
        u_vec: (f64, f64),
        v_vec: (f64, f64),
        axis_aligned: bool,
    }

    let mut hits: Vec<FinderHit> = Vec::new();
    let max_span = w.min(h);

    let mut try_candidate = |cx: f64, cy: f64, u_ms: f64, v_ms: f64| {
        if let Some(m) = best_oriented_finder_7x7(img, cx, cy, u_ms, v_ms) {
            hits.push(FinderHit {
                score: m.score,
                cx,
                cy,
                u_vec: m.u_vec,
                v_vec: m.v_vec,
                axis_aligned: m.axis_aligned,
            });
        }
    };

    // Pass 1: Vertical 1:1:3:1:1 runs -> trace horizontal extent across bridges
    for x in 0..w {
        let mut scanner = LineScanner::new(img.get_pixel_byte(x, 0));
        for y in 1..=h {
            let b = if y < h { img.get_pixel_byte(x, y) } else { 0 };
            if let Some((y_start, y_end)) = scanner.advance_bridged(b, max_span) {
                let v_ms = (y_end - y_start) as f64 / 7.0;
                if v_ms < 2.0 {
                    continue;
                }
                let cy = (y_start + y_end) as f64 * 0.5;
                let cy_i = clamp_to_usize(cy, h - 1);
                let bridge_tol = if v_ms >= 3.0 { 3 } else { 1 };
                let max_arm = clamp_to_usize(v_ms * 8.0, w);
                let x_left = trace_finder_arm(img, x, cy_i, -1, 0, max_arm, bridge_tol);
                let x_right = trace_finder_arm(img, x, cy_i, 1, 0, max_arm, bridge_tol);
                if let (Some(xl), Some(xr)) = (x_left, x_right) {
                    let u_span = xr.saturating_sub(xl) + 1;
                    let u_ms = u_span as f64 / 7.0;
                    if u_ms >= 2.0 && (0.35..=2.8).contains(&(u_ms / v_ms)) {
                        let cx = (xl + xr + 1) as f64 * 0.5;
                        try_candidate(cx, cy, u_ms, v_ms);
                        continue;
                    }
                }
                // If a scratch blocked one horizontal arm, still test the symmetric estimate
                // centered on `(x, cy)` so diagonal/scratched finders remain discoverable.
                try_candidate(x as f64 + 0.5, cy, v_ms, v_ms);
            }
        }
    }

    // Pass 2: Horizontal 1:1:3:1:1 runs -> trace vertical extent (for 90-degree & diagonal rotations)
    for y in 0..h {
        let mut scanner = LineScanner::new(img.get_pixel_byte(0, y));
        for x in 1..=w {
            let b = if x < w { img.get_pixel_byte(x, y) } else { 0 };
            if let Some((x_start, x_end)) = scanner.advance_bridged(b, max_span) {
                let u_ms = (x_end - x_start) as f64 / 7.0;
                if u_ms < 2.0 {
                    continue;
                }
                let cx = (x_start + x_end) as f64 * 0.5;
                let cx_i = clamp_to_usize(cx, w - 1);
                let bridge_tol = if u_ms >= 3.0 { 3 } else { 1 };
                let max_arm = clamp_to_usize(u_ms * 8.0, h);
                let y_top = trace_finder_arm(img, cx_i, y, 0, -1, max_arm, bridge_tol);
                let y_bot = trace_finder_arm(img, cx_i, y, 0, 1, max_arm, bridge_tol);
                if let (Some(yt), Some(yb)) = (y_top, y_bot) {
                    let v_span = yb.saturating_sub(yt) + 1;
                    let v_ms = v_span as f64 / 7.0;
                    if v_ms >= 2.0 && (0.35..=2.8).contains(&(u_ms / v_ms)) {
                        let cy = (yt + yb + 1) as f64 * 0.5;
                        try_candidate(cx, cy, u_ms, v_ms);
                        continue;
                    }
                }
                try_candidate(cx, y as f64 + 0.5, u_ms, u_ms);
            }
        }
    }

    hits.sort_by(|a, b| b.score.total_cmp(&a.score));

    // Cluster nearby hits and fit oriented 4-corner quads from the 7x7 outer edges.
    let mut selected: Vec<FinderHit> = Vec::with_capacity(12);
    for hit in hits {
        let u_len = hit.u_vec.0.hypot(hit.u_vec.1);
        let v_len = hit.v_vec.0.hypot(hit.v_vec.1);
        let sep = u_len.max(v_len) * 3.0;
        if selected.iter().any(|s| (hit.cx - s.cx).hypot(hit.cy - s.cy) < sep) {
            continue;
        }
        selected.push(hit);
        if selected.len() >= 12 {
            break;
        }
    }

    let mut capstones = Vec::with_capacity(selected.len());
    for hit in selected {
        if let Some(cap) =
            build_bridged_capstone(img, hit.cx, hit.cy, hit.u_vec, hit.v_vec, hit.axis_aligned)
        {
            capstones.push(cap);
        }
    }
    capstones
}

impl LineScanner {
    /// Advance and check a tolerant 1:1:3:1:1 finder stripe without requiring flood-fill separation.
    fn advance_bridged(&mut self, pixel_byte: u8, max_span: usize) -> Option<(usize, usize)> {
        self.current_position += 1;
        if self.last_color == pixel_byte {
            self.run_length += 1;
            return None;
        }

        self.last_color = pixel_byte;
        self.lookbehind_buf.rotate_left(1);
        self.lookbehind_buf[4] = self.run_length;
        self.run_length = 1;
        self.color_changes += 1;

        if self.last_color != 0 || self.color_changes < 5 {
            return None;
        }

        let [b0, b1, b2, b3, b4] = self.lookbehind_buf;
        if b0 == 0 || b1 == 0 || b2 < 3 || b3 == 0 || b4 == 0 {
            return None;
        }
        let total = b0 + b1 + b2 + b3 + b4;
        if total < 10 || total > max_span {
            return None;
        }
        let avg_outer = (b0 + b1 + b3 + b4) as f64 * 0.25;
        let b2_f = b2 as f64;
        if !(1.5 * avg_outer..=5.5 * avg_outer).contains(&b2_f) {
            return None;
        }
        if (b0 as f64) > 2.6 * avg_outer
            || (b4 as f64) > 2.6 * avg_outer
            || (b1 as f64) > 2.4 * avg_outer
            || (b3 as f64) > 2.4 * avg_outer
        {
            return None;
        }
        Some((self.current_position - total, self.current_position))
    }
}

/// Trace from inside the 3x3 center stone outward along `(dx, dy)` across the white
/// gap (tolerating up to `bridge_tol` isolated black bridge pixels) to the outer edge
/// of the 7x7 black border, returning the outer black pixel index along the scan axis.
fn trace_finder_arm<S: ImageBuffer>(
    img: &PreparedImage<S>,
    start_x: usize,
    start_y: usize,
    dx: i32,
    dy: i32,
    max_steps: usize,
    bridge_tol: usize,
) -> Option<usize> {
    let w = i32::try_from(img.width()).ok()?;
    let h = i32::try_from(img.height()).ok()?;
    let mut x = i32::try_from(start_x).ok()?;
    let mut y = i32::try_from(start_y).ok()?;

    let is_black = |px: i32, py: i32| -> Option<bool> {
        if px < 0 || py < 0 || px >= w || py >= h {
            return None;
        }
        let ux = usize::try_from(px).ok()?;
        let uy = usize::try_from(py).ok()?;
        Some(img.get_pixel_byte(ux, uy) != 0)
    };

    if is_black(x, y) != Some(true) {
        return None;
    }

    // Phase 1: exit the inner 3x3 black stone
    let mut steps = 0usize;
    while steps < max_steps && is_black(x, y) == Some(true) {
        x += dx;
        y += dy;
        steps += 1;
    }
    if steps >= max_steps || is_black(x, y) != Some(false) {
        return None;
    }

    // Phase 2: cross the 1-module white ring, bridging tiny isolated dark noise speckles
    let mut white_seen = 0usize;
    loop {
        if steps >= max_steps {
            return None;
        }
        match is_black(x, y) {
            Some(false) => {
                white_seen += 1;
                x += dx;
                y += dy;
                steps += 1;
            }
            Some(true) => {
                // Check if this dark run is a tiny bridge followed by more white
                let mut dark_run = 0usize;
                let mut tx = x;
                let mut ty = y;
                while dark_run <= bridge_tol && is_black(tx, ty) == Some(true) {
                    tx += dx;
                    ty += dy;
                    dark_run += 1;
                }
                if dark_run <= bridge_tol
                    && is_black(tx, ty) == Some(false)
                    && is_black(tx + dx, ty + dy) == Some(false)
                {
                    x = tx;
                    y = ty;
                    steps += dark_run;
                } else {
                    break;
                }
            }
            None => return None,
        }
    }

    if white_seen == 0 {
        return None;
    }

    // Phase 3: cross the 1-module outer black frame to its last black pixel
    let mut outer_run = 0usize;
    let mut last_x = x;
    let mut last_y = y;
    while steps < max_steps && is_black(x, y) == Some(true) {
        last_x = x;
        last_y = y;
        x += dx;
        y += dy;
        steps += 1;
        outer_run += 1;
    }

    if outer_run == 0 || steps >= max_steps {
        return None;
    }

    if dx != 0 { usize::try_from(last_x).ok() } else { usize::try_from(last_y).ok() }
}

/// Verify a candidate 7x7 finder center `(cx, cy)` along oriented module basis `(u_vec, v_vec)`.
fn score_oriented_finder_7x7<S: ImageBuffer>(
    img: &PreparedImage<S>,
    cx: f64,
    cy: f64,
    u_vec: (f64, f64),
    v_vec: (f64, f64),
) -> Option<f64> {
    let w = img.width();
    let h = img.height();
    let w_f = w as f64;
    let h_f = h as f64;

    // Fast-fail on the 3x3 inner core (allowing up to 2 white scratch pixels inside
    // the 3x3 core, including the center pixel) before probing the 40 ring/border cells.
    let mut core_black = 0u32;
    for row in -1i32..=1i32 {
        let rf = f64::from(row);
        for col in -1i32..=1i32 {
            let cf = f64::from(col);
            let px = cx + cf * u_vec.0 + rf * v_vec.0;
            let py = cy + cf * u_vec.1 + rf * v_vec.1;
            if px < 0.0 || py < 0.0 || px >= w_f || py >= h_f {
                return None;
            }
            if img.get_pixel_byte(clamp_to_usize(px, w - 1), clamp_to_usize(py, h - 1)) != 0 {
                core_black += 1;
            }
        }
    }
    if core_black < 7 {
        return None;
    }

    let mut ring_white = 0u32;
    let mut outer_black = 0u32;

    for row in -3i32..=3i32 {
        let rf = f64::from(row);
        for col in -3i32..=3i32 {
            let ring = row.abs().max(col.abs());
            if ring <= 1 {
                continue;
            }
            let cf = f64::from(col);
            let px = cx + cf * u_vec.0 + rf * v_vec.0;
            let py = cy + cf * u_vec.1 + rf * v_vec.1;
            if px < 0.0 || py < 0.0 || px >= w_f || py >= h_f {
                return None;
            }
            let dark =
                img.get_pixel_byte(clamp_to_usize(px, w - 1), clamp_to_usize(py, h - 1)) != 0;
            if ring == 2 {
                if !dark {
                    ring_white += 1;
                }
            } else if dark {
                outer_black += 1;
            }
        }
    }

    if ring_white < 10 || outer_black < 18 {
        return None;
    }

    // Mild bonus for the 1-module white separator/quiet zone surrounding the 7x7 finder
    // so true finders rank ahead of dense data-area coincidences without rejecting
    // scratched borders.
    let mut quiet_white = 0u32;
    let mut quiet_total = 0u32;
    for i in -3i32..=3i32 {
        let fi = f64::from(i);
        for (cu, cv) in [(fi, -4.0), (fi, 4.0), (-4.0, fi), (4.0, fi)] {
            let px = cx + cu * u_vec.0 + cv * v_vec.0;
            let py = cy + cu * u_vec.1 + cv * v_vec.1;
            if px >= 0.0 && py >= 0.0 && px < w_f && py < h_f {
                quiet_total += 1;
                if img.get_pixel_byte(clamp_to_usize(px, w - 1), clamp_to_usize(py, h - 1)) == 0 {
                    quiet_white += 1;
                }
            }
        }
    }
    let quiet_bonus =
        if quiet_total > 0 { 0.4 * f64::from(quiet_white) / f64::from(quiet_total) } else { 0.0 };

    Some(
        f64::from(core_black) / 9.0
            + f64::from(ring_white) / 16.0
            + f64::from(outer_black) / 24.0
            + quiet_bonus,
    )
}

#[derive(Clone, Copy)]
struct OrientedFinderMatch {
    score: f64,
    u_vec: (f64, f64),
    v_vec: (f64, f64),
    axis_aligned: bool,
}

/// Evaluate a candidate 7x7 finder across axis-aligned (`0°`) and rotated (`15°..75°`)
/// orientations, returning the best matched orientation and local module basis.
fn best_oriented_finder_7x7<S: ImageBuffer>(
    img: &PreparedImage<S>,
    cx: f64,
    cy: f64,
    u_ms: f64,
    v_ms: f64,
) -> Option<OrientedFinderMatch> {
    let mut best: Option<OrientedFinderMatch> = None;

    if let Some(score) = score_oriented_finder_7x7(img, cx, cy, (u_ms, 0.0), (0.0, v_ms)) {
        best = Some(OrientedFinderMatch {
            score,
            u_vec: (u_ms, 0.0),
            v_vec: (0.0, v_ms),
            axis_aligned: true,
        });
        if score >= 3.25 {
            return best;
        }
    }

    // For a square rotated by angle `theta`, horizontal/vertical center cross-sections
    // scale by `1 / max(|cos theta|, |sin theta|)`, so `ms = slice_ms * max(|cos|, |sin|)`.
    // Test 15-degree increments covering [15°, 75°] (max angular error <= 7.5°, keeping
    // all 49 module centers inside their cells) plus mild aspect ratios for diagonal tilt.
    const ROT_ANGLES: [(f64, f64); 5] = [
        (0.9659258262890683, 0.25881904510252074), // 15°
        (0.8660254037844387, 0.5),                 // 30°
        (std::f64::consts::FRAC_1_SQRT_2, std::f64::consts::FRAC_1_SQRT_2), // 45°
        (0.5, 0.8660254037844387),                 // 60°
        (0.25881904510252074, 0.9659258262890683), // 75°
    ];

    let avg_slice_ms = (u_ms + v_ms) * 0.5;
    for &(ca, sa) in &ROT_ANGLES {
        let base_ms = avg_slice_ms * ca.abs().max(sa.abs());
        if base_ms < 2.0 {
            continue;
        }
        let try_aspect = |su: f64, sv: f64, best: &mut Option<OrientedFinderMatch>| {
            let uv = (ca * base_ms * su, sa * base_ms * su);
            let vv = (-sa * base_ms * sv, ca * base_ms * sv);
            if let Some(score) = score_oriented_finder_7x7(img, cx, cy, uv, vv)
                && best.is_none_or(|b| score > b.score)
            {
                *best =
                    Some(OrientedFinderMatch { score, u_vec: uv, v_vec: vv, axis_aligned: false });
            }
        };
        try_aspect(1.0, 1.0, &mut best);
        if best.is_none_or(|b| b.score < 3.0) {
            try_aspect(1.0, 1.22, &mut best);
            try_aspect(1.22, 1.0, &mut best);
        }
        if best.is_some_and(|b| b.score >= 3.25) {
            break;
        }
    }

    best
}

/// Fit the 4 outer edges of a verified 7x7 finder (axis-aligned via Theil-Sen chord
/// fits or arbitrary-angle via oriented basis initialization + `refine_finder_corners_7x7`)
/// to recover accurate inclusive pixel corners `[TL, TR, BR, BL]`.
fn build_bridged_capstone<S: ImageBuffer>(
    img: &PreparedImage<S>,
    cx: f64,
    cy: f64,
    u_vec: (f64, f64),
    v_vec: (f64, f64),
    axis_aligned: bool,
) -> Option<CapStone> {
    let w = img.width();
    let h = img.height();
    let max_x = w.saturating_sub(1);
    let max_y = h.saturating_sub(1);

    let mut corners_f = if axis_aligned {
        let u_ms = u_vec.0.hypot(u_vec.1);
        let v_ms = v_vec.0.hypot(v_vec.1);
        let cx_i = clamp_to_usize(cx, max_x);
        let cy_i = clamp_to_usize(cy, max_y);

        let u_bridge_tol = if u_ms >= 3.0 { 3 } else { 1 };
        let v_bridge_tol = if v_ms >= 3.0 { 3 } else { 1 };
        let max_v_arm = clamp_to_usize(v_ms * 6.0, h);
        let max_u_arm = clamp_to_usize(u_ms * 6.0, w);

        // Sample 5 vertical chords through the 3x3 center stone (u_off in [-1.0, +1.0])
        let mut top_pts = Vec::with_capacity(5);
        let mut bot_pts = Vec::with_capacity(5);
        for &u_off in &[-1.0f64, -0.5, 0.0, 0.5, 1.0] {
            let sx = clamp_to_usize(cx + u_off * u_ms, max_x);
            if let Some(ey) = trace_finder_arm(img, sx, cy_i, 0, -1, max_v_arm, v_bridge_tol) {
                top_pts.push((sx as f64 + 0.5, ey as f64 + 0.5));
            }
            if let Some(ey) = trace_finder_arm(img, sx, cy_i, 0, 1, max_v_arm, v_bridge_tol) {
                bot_pts.push((sx as f64 + 0.5, ey as f64 + 0.5));
            }
        }

        // Sample 5 horizontal chords through the 3x3 center stone (v_off in [-1.0, +1.0])
        let mut left_pts = Vec::with_capacity(5);
        let mut right_pts = Vec::with_capacity(5);
        for &v_off in &[-1.0f64, -0.5, 0.0, 0.5, 1.0] {
            let sy = clamp_to_usize(cy + v_off * v_ms, max_y);
            if let Some(ex) = trace_finder_arm(img, cx_i, sy, -1, 0, max_u_arm, u_bridge_tol) {
                left_pts.push((ex as f64 + 0.5, sy as f64 + 0.5));
            }
            if let Some(ex) = trace_finder_arm(img, cx_i, sy, 1, 0, max_u_arm, u_bridge_tol) {
                right_pts.push((ex as f64 + 0.5, sy as f64 + 0.5));
            }
        }

        // Robust median-slope (Theil-Sen) line fits resist isolated noise/scratch outliers.
        let (ta, tb) = fit_line_theil_sen_y_of_x(&top_pts).unwrap_or((0.0, cy - 3.5 * v_ms));
        let (ba, bb) = fit_line_theil_sen_y_of_x(&bot_pts).unwrap_or((0.0, cy + 3.5 * v_ms));
        let (lc, ld) = fit_line_theil_sen_x_of_y(&left_pts).unwrap_or((0.0, cx - 3.5 * u_ms));
        let (rc, rd) = fit_line_theil_sen_x_of_y(&right_pts).unwrap_or((0.0, cx + 3.5 * u_ms));

        let intersect = |a: f64, b: f64, c: f64, d: f64| -> Option<(f64, f64)> {
            let denom = 1.0 - a * c;
            if denom.abs() < 1e-6 {
                return None;
            }
            let y = (a * d + b) / denom;
            let x = c * y + d;
            Some((x, y))
        };

        [
            intersect(ta, tb, lc, ld)?,
            intersect(ta, tb, rc, rd)?,
            intersect(ba, bb, rc, rd)?,
            intersect(ba, bb, lc, ld)?,
        ]
    } else {
        let half_u = (3.5 * u_vec.0, 3.5 * u_vec.1);
        let half_v = (3.5 * v_vec.0, 3.5 * v_vec.1);
        [
            (cx - half_u.0 - half_v.0, cy - half_u.1 - half_v.1),
            (cx + half_u.0 - half_v.0, cy + half_u.1 - half_v.1),
            (cx + half_u.0 + half_v.0, cy + half_u.1 + half_v.1),
            (cx - half_u.0 + half_v.0, cy - half_u.1 + half_v.1),
        ]
    };

    refine_finder_corners_7x7(img, &mut corners_f);

    let to_pt = |(px, py): (f64, f64)| -> Point {
        #[expect(
            clippy::cast_possible_truncation,
            reason = "clamped finder pixel coordinates fit comfortably in i32"
        )]
        let x = (px - 0.5).round().clamp(0.0, max_x as f64) as i32;
        #[expect(
            clippy::cast_possible_truncation,
            reason = "clamped finder pixel coordinates fit comfortably in i32"
        )]
        let y = (py - 0.5).round().clamp(0.0, max_y as f64) as i32;
        Point { x, y }
    };

    let corners = corners_f.map(to_pt);
    let c = Perspective::create(&corners, 7.0, 7.0)?;
    let center = c.map(3.5, 3.5);
    Some(CapStone { corners, center, c })
}

/// Refine a 7x7 finder's continuous outer corners `[TL, TR, BR, BL]` by coordinate
/// descent against the exact 7x7 finder + 4-side white quiet-zone/separator template.
fn refine_finder_corners_7x7<S: ImageBuffer>(
    img: &PreparedImage<S>,
    corners: &mut [(f64, f64); 4],
) {
    let img_w = img.width() as f64;
    let img_h = img.height() as f64;

    let score_quad = |q: &[(f64, f64); 4]| -> Option<i32> {
        let p = Perspective::create_f64(q, 7.0, 7.0)?;
        let mut score = 0i32;

        // Score the 7x7 finder modules (3x3 black core, 5x5 white ring, 7x7 black border)
        for row in 0i32..7 {
            let v = f64::from(row) + 0.5;
            for col in 0i32..7 {
                let u = f64::from(col) + 0.5;
                let ring = (row - 3).abs().max((col - 3).abs());
                let (expect_black, weight) = match ring {
                    0 | 1 => (true, 2),
                    2 => (false, 3),
                    _ => (true, 2),
                };
                let (px, py) = p.map_f64(u, v);
                if px < 0.0 || py < 0.0 || px >= img_w || py >= img_h {
                    return None;
                }
                let dark = img.get_pixel_byte(
                    clamp_to_usize(px, img.width() - 1),
                    clamp_to_usize(py, img.height() - 1),
                ) != 0;
                score += if dark == expect_black { weight } else { -weight };
            }
        }

        // Tightly straddle all 4 outer black-to-white edges (+/- 0.16 modules) so
        // corners lock within ~1px onto the exact outer boundary instead of drifting
        // across a wide plateau.
        for i in 0..7 {
            let t = i as f64 + 0.5;
            let edge_probes = [
                (t, 0.16, true),
                (t, -0.18, false),
                (t, 6.84, true),
                (t, 7.18, false),
                (0.16, t, true),
                (-0.18, t, false),
                (6.84, t, true),
                (7.18, t, false),
            ];
            for (u, v, expect_black) in edge_probes {
                let (px, py) = p.map_f64(u, v);
                if px >= 0.0 && py >= 0.0 && px < img_w && py < img_h {
                    let dark = img.get_pixel_byte(
                        clamp_to_usize(px, img.width() - 1),
                        clamp_to_usize(py, img.height() - 1),
                    ) != 0;
                    score += if dark == expect_black { 3 } else { -3 };
                }
            }
        }

        Some(score)
    };

    let Some(mut best_score) = score_quad(corners) else {
        return;
    };

    // Phase 1: Coarse whole-quad translation and rotation around the centroid so
    // rotated 7x7 finders align with the outer edges before edge/corner refinement.
    for &(step, rot_deg) in &[(4.0f64, 5.0f64), (2.0, 2.5)] {
        for _ in 0..3 {
            let mut improved = false;

            for (dx, dy) in [(-step, 0.0), (step, 0.0), (0.0, -step), (0.0, step)] {
                let cand = corners.map(|(x, y)| (x + dx, y + dy));
                if let Some(s) = score_quad(&cand)
                    && s > best_score
                {
                    best_score = s;
                    *corners = cand;
                    improved = true;
                }
            }

            let cx = (corners[0].0 + corners[1].0 + corners[2].0 + corners[3].0) * 0.25;
            let cy = (corners[0].1 + corners[1].1 + corners[2].1 + corners[3].1) * 0.25;
            for sign in [-1.0f64, 1.0] {
                let rad = (sign * rot_deg).to_radians();
                let (sa, ca) = rad.sin_cos();
                let cand = corners.map(|(x, y)| {
                    let dx = x - cx;
                    let dy = y - cy;
                    (cx + dx * ca - dy * sa, cy + dx * sa + dy * ca)
                });
                if let Some(s) = score_quad(&cand)
                    && s > best_score
                {
                    best_score = s;
                    *corners = cand;
                    improved = true;
                }
            }

            if !improved {
                break;
            }
        }
    }

    // Phase 2: Edge-normal shifts (rotation-invariant) and individual-corner refinement.
    for step in [6.0f64, 3.0, 1.5, 0.75] {
        for _ in 0..5 {
            let mut improved = false;
            // Shift each edge strictly along its own unit normal vector.
            for [i0, i1] in [[0usize, 1], [1, 2], [2, 3], [3, 0]] {
                let (Some(&p0), Some(&p1)) = (corners.get(i0), corners.get(i1)) else {
                    continue;
                };
                let ex = p1.0 - p0.0;
                let ey = p1.1 - p0.1;
                let len = ex.hypot(ey);
                if len <= f64::EPSILON {
                    continue;
                }
                let nx = -ey / len;
                let ny = ex / len;
                for sign in [-1.0f64, 1.0] {
                    let dx = nx * sign * step;
                    let dy = ny * sign * step;
                    let mut cand = *corners;
                    if let Some(c0) = cand.get_mut(i0) {
                        c0.0 += dx;
                        c0.1 += dy;
                    }
                    if let Some(c1) = cand.get_mut(i1) {
                        c1.0 += dx;
                        c1.1 += dy;
                    }
                    if let Some(s) = score_quad(&cand)
                        && s > best_score
                    {
                        best_score = s;
                        *corners = cand;
                        improved = true;
                    }
                }
            }

            // Refine individual corners for shear/perspective
            for idx in 0..4 {
                for (dx, dy) in [(-step, 0.0), (step, 0.0), (0.0, -step), (0.0, step)] {
                    let mut cand = *corners;
                    if let Some(pt) = cand.get_mut(idx) {
                        pt.0 += dx;
                        pt.1 += dy;
                    }
                    if let Some(s) = score_quad(&cand)
                        && s > best_score
                    {
                        best_score = s;
                        *corners = cand;
                        improved = true;
                    }
                }
            }

            if !improved {
                break;
            }
        }
    }
}

fn median_f64(values: &mut [f64]) -> Option<f64> {
    if values.is_empty() {
        return None;
    }
    values.sort_by(f64::total_cmp);
    let mid = values.len() / 2;
    if values.len() % 2 == 1 {
        values.get(mid).copied()
    } else {
        let a = values.get(mid - 1).copied()?;
        let b = values.get(mid).copied()?;
        Some((a + b) * 0.5)
    }
}

fn fit_line_theil_sen_y_of_x(pts: &[(f64, f64)]) -> Option<(f64, f64)> {
    if pts.len() < 2 {
        return None;
    }
    let mut slopes = Vec::with_capacity(pts.len() * pts.len() / 2);
    for (i, &(x1, y1)) in pts.iter().enumerate() {
        for &(x2, y2) in pts.iter().skip(i + 1) {
            if (x2 - x1).abs() > 1e-3 {
                slopes.push((y2 - y1) / (x2 - x1));
            }
        }
    }
    let a = median_f64(&mut slopes).unwrap_or(0.0);
    let mut intercepts: Vec<f64> = pts.iter().map(|&(x, y)| y - a * x).collect();
    let b = median_f64(&mut intercepts)?;
    Some((a, b))
}

fn fit_line_theil_sen_x_of_y(pts: &[(f64, f64)]) -> Option<(f64, f64)> {
    if pts.len() < 2 {
        return None;
    }
    let mut slopes = Vec::with_capacity(pts.len() * pts.len() / 2);
    for (i, &(x1, y1)) in pts.iter().enumerate() {
        for &(x2, y2) in pts.iter().skip(i + 1) {
            if (y2 - y1).abs() > 1e-3 {
                slopes.push((x2 - x1) / (y2 - y1));
            }
        }
    }
    let c = median_f64(&mut slopes).unwrap_or(0.0);
    let mut intercepts: Vec<f64> = pts.iter().map(|&(x, y)| x - c * y).collect();
    let d = median_f64(&mut intercepts)?;
    Some((c, d))
}

#[inline]
#[expect(
    clippy::cast_possible_truncation,
    reason = "value is clamped to [0, max_val] before casting to usize"
)]
fn clamp_to_usize(v: f64, max_val: usize) -> usize {
    v.clamp(0.0, max_val as f64) as usize
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::prepare::BasicImageBuffer;

    #[test]
    fn test_capstone_finder_small() {
        // 0 = White, 1 = Black
        let line = [1u8, 0, 1, 1, 1, 0, 1, 0];
        let mut finder = LineScanner::new(0); // Start with White
        let results: Vec<_> = line.into_iter().map(|px| finder.advance(px)).collect();
        assert_eq!(
            results,
            [
                None,
                None,
                None,
                None,
                None,
                None,
                None,
                Some(LinePosition { left: 1, stone: 3, right: 7 }),
            ]
        );
    }

    #[test]
    fn test_capstone_finder_start() {
        let line = [0u8, 1, 1, 1, 0, 1, 0];
        let mut finder = LineScanner::new(1); // Start with Black
        let results: Vec<_> = line.into_iter().map(|px| finder.advance(px)).collect();
        assert_eq!(
            results,
            [
                None,
                None,
                None,
                None,
                None,
                None,
                Some(LinePosition { left: 0, stone: 2, right: 6 })
            ]
        );
    }

    #[test]
    fn test_capstone_finder_multiple() {
        let line = [0u8, 1, 1, 1, 0, 1, 0, 1, 1, 1, 0, 1, 0];
        let mut finder = LineScanner::new(1); // Start with Black
        let results: Vec<_> = line.into_iter().map(|px| finder.advance(px)).collect();
        assert_eq!(
            results,
            [
                None,
                None,
                None,
                None,
                None,
                None,
                Some(LinePosition { left: 0, stone: 2, right: 6 }),
                None,
                None,
                None,
                None,
                None,
                Some(LinePosition { left: 6, stone: 8, right: 12 }),
            ]
        );
    }

    #[test]
    fn test_capstone_finder_variance() {
        let line = [1u8, 1, 1, 0, 0, 1, 1, 1, 1, 1, 1, 0, 1, 1, 0];
        let mut finder = LineScanner::new(0); // Start with White
        let results: Vec<_> = line.into_iter().map(|px| finder.advance(px)).collect();
        assert_eq!(
            results,
            [
                None,
                None,
                None,
                None,
                None,
                None,
                None,
                None,
                None,
                None,
                None,
                None,
                None,
                None,
                Some(LinePosition { left: 1, stone: 6, right: 13 }),
            ]
        );
    }

    fn img_from_array(array: [[u8; 3]; 3]) -> PreparedImage<BasicImageBuffer> {
        crate::PreparedImage::prepare_from_bitmap(3, 3, |x, y| {
            array.get(y).and_then(|row| row.get(x)).copied() == Some(1)
        })
    }

    #[test]
    fn test_one_corner_finder() {
        let mut test_u = img_from_array([[1, 0, 1], [1, 0, 1], [1, 1, 1]]);
        let finder = FirstCornerFinder::new(Point { x: 0, y: 0 });
        let res = test_u.repaint_and_apply((0, 0), PixelColor::Tmp1, finder);
        assert_eq!(Point { x: 2, y: 2 }, res.best());
    }

    #[test]
    fn test_all_corner_finder() {
        let mut test_u = img_from_array([[1, 0, 1], [1, 0, 1], [1, 1, 1]]);
        let initial = Point { x: 0, y: 0 };
        let one_corner = Point { x: 2, y: 2 };
        let finder = AllCornerFinder::new(initial, one_corner);
        let res = test_u.repaint_and_apply((0, 0), PixelColor::Tmp1, finder);
        let corners = res.best();
        assert_eq!(Point { x: 2, y: 2 }, corners[0]);
        assert_eq!(Point { x: 0, y: 2 }, corners[1]);
        assert_eq!(Point { x: 0, y: 0 }, corners[2]);
        assert_eq!(Point { x: 2, y: 0 }, corners[3]);
    }

    #[test]
    fn test_minimal_capstone() {
        let array = [
            [1, 1, 1, 1, 1, 1, 1],
            [1, 0, 0, 0, 0, 0, 1],
            [1, 0, 1, 1, 1, 0, 1],
            [1, 0, 1, 1, 1, 0, 1],
            [1, 0, 1, 1, 1, 0, 1],
            [1, 0, 0, 0, 0, 0, 1],
            [1, 1, 1, 1, 1, 1, 1],
        ];
        let mut prep_image = crate::PreparedImage::prepare_from_bitmap(7, 7, |x, y| {
            array.get(y).and_then(|row| row.get(x)).copied() == Some(1)
        });
        let caps = crate::capstones_from_image(&mut prep_image);
        assert_eq!(1, caps.len());
        assert_eq!(Some(Point { x: 3, y: 3 }), caps.first().map(|c| c.center))
    }

    fn load_and_find(img: &[u8]) -> Result<Vec<CapStone>, Box<dyn std::error::Error>> {
        let img = image::load_from_memory(img)?.to_luma8();
        let w = img.width() as usize;
        let h = img.height() as usize;
        let raw = img.as_raw();
        let mut img = crate::PreparedImage::prepare_from_greyscale(w, h, |x, y| {
            raw.get(y * w + x).copied().unwrap_or(0)
        });
        Ok(crate::capstones_from_image(&mut img))
    }

    #[test]
    fn test_cap() -> Result<(), Box<dyn std::error::Error>> {
        let caps = load_and_find(include_bytes!("test_data/cap.png"))?;
        assert_eq!(1, caps.len());
        Ok(())
    }

    #[test]
    fn test_cap_connected() -> Result<(), Box<dyn std::error::Error>> {
        let caps = load_and_find(include_bytes!("test_data/cap_connect.png"))?;
        assert_eq!(0, caps.len());
        Ok(())
    }

    #[test]
    fn test_cap_disconnected() -> Result<(), Box<dyn std::error::Error>> {
        let _caps = load_and_find(include_bytes!("test_data/cap_disconnect.png"))?;
        // TODO assert_eq!(0, caps.len());
        Ok(())
    }

    #[test]
    fn test_cap_size() -> Result<(), Box<dyn std::error::Error>> {
        let caps = load_and_find(include_bytes!("test_data/cap_size.png"))?;
        assert_eq!(0, caps.len());
        Ok(())
    }
}
