#![allow(dead_code)]

use std::{collections::HashMap, fs, path::Path};

use rrmqr::{
    DeQRError, PreparedImage,
    prepare::ImageBuffer,
    rmqr_decode::{RectBitGrid, decode_rmqr},
    rmqr_grid::RmqrGridLocation,
    rmqr_version_db::{RMQR_VERSION_DATA, RmqrVersionInfo},
};

/// Top-level manifest written to `ground_truth.json` by `tests/sweep_rmqr.py`.
#[derive(Debug, Clone)]
pub struct GroundTruthManifest {
    pub source_image: String,
    pub ecc_level: Option<String>,
    pub source_size: [u32; 2],
    pub quiet_zone_px: f64,
    pub coordinate_system: String,
    pub samples: Vec<GroundTruthSample>,
}

/// Distortion parameters recorded per sample in `ground_truth.json`.
#[derive(Debug, Clone, Copy)]
pub struct GroundTruthParams {
    pub radius_ratio: f64,
    pub yaw_deg: f64,
    pub pitch_deg: f64,
    pub roll_deg: f64,
    pub blur_sigma: f64,
    pub jpeg_quality: i64,
    pub downscale: f64,
    pub ink_bleed_px: i64,
}

/// Ground-truth geometry and metadata for one generated rMQR image.
#[derive(Debug, Clone)]
pub struct GroundTruthSample {
    pub id: u64,
    pub filename: String,
    pub width: u32,
    pub height: u32,
    pub in_bounds: bool,
    pub visible_on_cylinder: bool,
    pub params: GroundTruthParams,
    /// Four outer dark-module corners clockwise from top-left finder: `[TL, TR, BR, BL]`.
    pub corners: [[f64; 2]; 4],
    /// Sampled polyline along the outer top edge from TL to TR.
    pub top_edge: Vec<[f64; 2]>,
    /// Sampled polyline along the outer bottom edge from BL to BR.
    pub bottom_edge: Vec<[f64; 2]>,
}

/// Localization error metrics comparing a detected [`RmqrGridLocation`] to ground truth.
#[derive(Debug, Clone, Copy)]
pub struct LocalizationError {
    /// Euclidean error in pixels for `[TL, TR, BR, BL]`.
    pub corner_errors: [f64; 4],
    pub corner_mean_px: f64,
    pub corner_max_px: f64,
    pub top_edge_mean_px: f64,
    pub top_edge_max_px: f64,
    pub bottom_edge_mean_px: f64,
    pub bottom_edge_max_px: f64,
}

/// Outcome of attempting to decode an image by sampling directly along ground-truth geometry.
#[derive(Debug, Clone)]
pub enum GroundTruthDecodeOutcome {
    Decoded { version_height: usize, version_width: usize, content: String },
    Failed { last_error: Option<DeQRError> },
}

impl GroundTruthManifest {
    /// Load and parse a `ground_truth.json` manifest from `path`.
    pub fn load(path: &Path) -> Result<Self, String> {
        let text = fs::read_to_string(path)
            .map_err(|e| format!("failed to read ground truth '{}': {e}", path.display()))?;
        Self::parse_json(&text)
            .map_err(|e| format!("failed to parse ground truth '{}': {e}", path.display()))
    }

    /// Parse a `ground_truth.json` string into a [`GroundTruthManifest`].
    pub fn parse_json(text: &str) -> Result<Self, String> {
        let root = JsonParser::new(text).parse_root()?;
        let obj = root.as_object()?;

        let source_image = req_str(obj, "source_image")?.to_owned();
        let ecc_level = obj.get("ecc_level").and_then(|v| v.as_str().ok()).map(str::to_owned);
        let source_size_arr = req_array(obj, "source_size")?;
        let [w_val, h_val] = source_size_arr else {
            return Err("source_size must have 2 elements".into());
        };
        let source_size = [w_val.as_u32()?, h_val.as_u32()?];
        let quiet_zone_px = req_f64(obj, "quiet_zone_px")?;
        let coordinate_system = obj
            .get("coordinate_system")
            .and_then(|v| v.as_str().ok())
            .unwrap_or("opencv_pixel_center")
            .to_owned();

        let samples_arr = req_array(obj, "samples")?;
        let mut samples = Vec::with_capacity(samples_arr.len());
        for entry in samples_arr {
            samples.push(parse_sample(entry)?);
        }

        Ok(Self { source_image, ecc_level, source_size, quiet_zone_px, coordinate_system, samples })
    }

    /// Look up the ground-truth entry matching `image_path` by basename.
    #[must_use]
    pub fn find_sample_for_path(&self, image_path: &Path) -> Option<&GroundTruthSample> {
        let name = image_path.file_name()?.to_str()?;
        self.samples.iter().find(|s| s.filename == name)
    }

    /// Compute the symbol width-to-height aspect ratio from `source_size` and `quiet_zone_px`.
    #[must_use]
    pub fn source_aspect_ratio(&self) -> Option<f64> {
        let sym_w = f64::from(self.source_size[0]) - 2.0 * self.quiet_zone_px;
        let sym_h = f64::from(self.source_size[1]) - 2.0 * self.quiet_zone_px;
        if sym_w > 0.0 && sym_h > 0.0 { Some(sym_w / sym_h) } else { None }
    }

    /// Map the manifest's `ecc_level` (`"M"` / `"H"`) to `RmqrMetaData::ecc_level` (`0` / `1`).
    #[must_use]
    pub fn expected_ecc_code(&self) -> Option<u8> {
        match self.ecc_level.as_deref() {
            Some("M" | "m") => Some(0),
            Some("H" | "h") => Some(1),
            _ => None,
        }
    }

    /// Coordinate shift from `rrmqr` pixel-corner coordinates to the manifest coordinate system.
    #[must_use]
    pub fn rrmqr_to_manifest_offset(&self) -> f64 {
        if self.coordinate_system == "opencv_pixel_center" { -0.5 } else { 0.0 }
    }

    /// Return all rMQR versions ordered by closeness to the manifest's symbol aspect ratio.
    #[must_use]
    pub fn candidate_versions(&self) -> Vec<&'static RmqrVersionInfo> {
        let mut versions: Vec<&'static RmqrVersionInfo> = RMQR_VERSION_DATA.iter().collect();
        if let Some(target_aspect) = self.source_aspect_ratio() {
            versions.sort_by(|a, b| {
                let da = (a.width as f64 / a.height as f64 - target_aspect).abs();
                let db = (b.width as f64 / b.height as f64 - target_aspect).abs();
                da.total_cmp(&db)
            });
        }
        versions
    }
}

/// Evaluate how accurately `loc` localizes the corners and curved edges recorded in `sample`.
#[must_use]
pub fn evaluate_localization(
    loc: &RmqrGridLocation,
    sample: &GroundTruthSample,
    coordinate_system: &str,
) -> LocalizationError {
    let offset = if coordinate_system == "opencv_pixel_center" { -0.5 } else { 0.0 };
    let w = loc.width as f64;
    let h = loc.height as f64;

    let det_corners = [
        shift_point(loc.map_symbol(0.0, 0.0), offset),
        shift_point(loc.map_symbol(w, 0.0), offset),
        shift_point(loc.map_symbol(w, h), offset),
        shift_point(loc.map_symbol(0.0, h), offset),
    ];

    let mut corner_errors = [0.0f64; 4];
    let mut corner_sum = 0.0f64;
    let mut corner_max = 0.0f64;
    for ((err_slot, det), gt) in
        corner_errors.iter_mut().zip(det_corners.iter()).zip(sample.corners.iter())
    {
        let d = (det.0 - gt[0]).hypot(det.1 - gt[1]);
        *err_slot = d;
        corner_sum += d;
        if d > corner_max {
            corner_max = d;
        }
    }

    let (top_edge_mean_px, top_edge_max_px) = evaluate_edge(loc, &sample.top_edge, w, 0.0, offset);
    let (bottom_edge_mean_px, bottom_edge_max_px) =
        evaluate_edge(loc, &sample.bottom_edge, w, h, offset);

    LocalizationError {
        corner_errors,
        corner_mean_px: corner_sum / 4.0,
        corner_max_px: corner_max,
        top_edge_mean_px,
        top_edge_max_px,
        bottom_edge_mean_px,
        bottom_edge_max_px,
    }
}

/// Compute the maximum perpendicular deviation (bow) in pixels of a polyline from its chord.
#[must_use]
pub fn max_polyline_bow(edge: &[[f64; 2]]) -> f64 {
    let (Some(first), Some(last)) = (edge.first(), edge.last()) else {
        return 0.0;
    };
    let dx = last[0] - first[0];
    let dy = last[1] - first[1];
    let len = dx.hypot(dy);
    if len <= f64::EPSILON {
        return 0.0;
    }

    edge.iter()
        .map(|p| ((p[0] - first[0]) * dy - (p[1] - first[1]) * dx).abs() / len)
        .fold(0.0f64, f64::max)
}

/// Attempt to decode `img` by sampling directly along the curved surface defined by `sample`.
///
/// This isolates geometry/finder failures (ground-truth decode succeeds) from
/// binarization/distortion/visibility failures (ground-truth decode also fails).
#[must_use]
pub fn try_decode_with_ground_truth<S: ImageBuffer>(
    img: &PreparedImage<S>,
    manifest: &GroundTruthManifest,
    sample: &GroundTruthSample,
) -> GroundTruthDecodeOutcome {
    let coord_offset = -manifest.rrmqr_to_manifest_offset();
    let mut last_error = None;

    for version in manifest.candidate_versions() {
        let grid = GroundTruthBitGrid {
            img,
            width: version.width,
            height: version.height,
            top_edge: &sample.top_edge,
            bottom_edge: &sample.bottom_edge,
            corners: sample.corners,
            coord_offset,
        };
        let mut out = Vec::new();
        match decode_rmqr(&grid, &mut out) {
            Ok(_meta) => {
                let content = String::from_utf8_lossy(&out).into_owned();
                return GroundTruthDecodeOutcome::Decoded {
                    version_height: version.height,
                    version_width: version.width,
                    content,
                };
            }
            Err(err) => {
                if last_error.is_none() || err != DeQRError::FormatEcc {
                    last_error = Some(err);
                }
            }
        }
    }

    GroundTruthDecodeOutcome::Failed { last_error }
}

struct GroundTruthBitGrid<'a, S> {
    img: &'a PreparedImage<S>,
    width: usize,
    height: usize,
    top_edge: &'a [[f64; 2]],
    bottom_edge: &'a [[f64; 2]],
    corners: [[f64; 2]; 4],
    coord_offset: f64,
}

impl<S: ImageBuffer> GroundTruthBitGrid<'_, S> {
    fn map_uv(&self, u: f64, v: f64) -> (f64, f64) {
        let t = (u / self.width as f64).clamp(0.0, 1.0);
        let s = (v / self.height as f64).clamp(0.0, 1.0);
        let (tx, ty) = sample_polyline(self.top_edge, t)
            .unwrap_or_else(|| lerp_point(self.corners[0], self.corners[1], t));
        let (bx, by) = sample_polyline(self.bottom_edge, t)
            .unwrap_or_else(|| lerp_point(self.corners[3], self.corners[2], t));
        (tx + s * (bx - tx) + self.coord_offset, ty + s * (by - ty) + self.coord_offset)
    }

    fn sample_black(&self, x: f64, y: f64) -> bool {
        if !x.is_finite() || !y.is_finite() || x < 0.0 || y < 0.0 {
            return false;
        }
        #[expect(
            clippy::cast_possible_truncation,
            reason = "x and y are finite, non-negative, and checked against image dimensions"
        )]
        let ix = x as usize;
        #[expect(
            clippy::cast_possible_truncation,
            reason = "x and y are finite, non-negative, and checked against image dimensions"
        )]
        let iy = y as usize;
        if ix >= self.img.width() || iy >= self.img.height() {
            return false;
        }
        self.img.get_pixel_byte(ix, iy) != 0
    }
}

impl<S: ImageBuffer> RectBitGrid for GroundTruthBitGrid<'_, S> {
    fn width(&self) -> usize {
        self.width
    }

    fn height(&self) -> usize {
        self.height
    }

    fn bit(&self, row: usize, col: usize) -> bool {
        const OFFSETS: [(f64, f64); 5] =
            [(0.0, 0.0), (-0.22, 0.0), (0.22, 0.0), (0.0, -0.22), (0.0, 0.22)];
        let u0 = col as f64 + 0.5;
        let v0 = row as f64 + 0.5;
        let mut black = 0u8;
        for (du, dv) in OFFSETS {
            let (px, py) = self.map_uv(u0 + du, v0 + dv);
            if self.sample_black(px, py) {
                black += 1;
            }
        }
        black >= 3
    }

    fn get_pixel_coords(&self, row: usize, col: usize) -> Option<(f64, f64)> {
        Some(self.map_uv(col as f64 + 0.5, row as f64 + 0.5))
    }
}

#[inline]
fn shift_point((x, y): (f64, f64), offset: f64) -> (f64, f64) {
    (x + offset, y + offset)
}

fn evaluate_edge(
    loc: &RmqrGridLocation,
    edge: &[[f64; 2]],
    width_f: f64,
    v: f64,
    offset: f64,
) -> (f64, f64) {
    if edge.len() < 2 {
        return (0.0, 0.0);
    }
    let denom = (edge.len() - 1) as f64;
    let mut sum = 0.0f64;
    let mut max_err = 0.0f64;
    for (idx, gt) in edge.iter().enumerate() {
        let t = idx as f64 / denom;
        let det = shift_point(loc.map_symbol(t * width_f, v), offset);
        let d = (det.0 - gt[0]).hypot(det.1 - gt[1]);
        sum += d;
        if d > max_err {
            max_err = d;
        }
    }
    (sum / edge.len() as f64, max_err)
}

fn lerp_point(a: [f64; 2], b: [f64; 2], t: f64) -> (f64, f64) {
    (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))
}

fn sample_polyline(edge: &[[f64; 2]], t: f64) -> Option<(f64, f64)> {
    if edge.len() < 2 {
        return None;
    }
    let last_idx = edge.len() - 1;
    let scaled = t.clamp(0.0, 1.0) * last_idx as f64;
    #[expect(clippy::cast_possible_truncation, reason = "scaled is clamped to [0, edge.len() - 1]")]
    let idx = (scaled.floor() as usize).min(last_idx - 1);
    let frac = scaled - idx as f64;
    let p0 = *edge.get(idx)?;
    let p1 = *edge.get(idx + 1)?;
    Some(lerp_point(p0, p1, frac))
}

fn parse_sample(value: &JsonValue) -> Result<GroundTruthSample, String> {
    let obj = value.as_object()?;
    let id = req_u64(obj, "id")?;
    let filename = req_str(obj, "filename")?.to_owned();
    let width = req_u32(obj, "width")?;
    let height = req_u32(obj, "height")?;
    let in_bounds = req_bool(obj, "in_bounds")?;
    let visible_on_cylinder = req_bool(obj, "visible_on_cylinder")?;

    let params_obj = req_object(obj, "params")?;
    let params = GroundTruthParams {
        radius_ratio: req_f64(params_obj, "radius_ratio")?,
        yaw_deg: req_f64(params_obj, "yaw_deg")?,
        pitch_deg: req_f64(params_obj, "pitch_deg")?,
        roll_deg: req_f64(params_obj, "roll_deg")?,
        blur_sigma: req_f64(params_obj, "blur_sigma")?,
        jpeg_quality: req_i64(params_obj, "jpeg_quality")?,
        downscale: req_f64(params_obj, "downscale")?,
        ink_bleed_px: req_i64(params_obj, "ink_bleed_px")?,
    };

    let corners_vec = parse_point_list(req_array(obj, "corners")?)?;
    let [c0, c1, c2, c3] = corners_vec.as_slice() else {
        return Err(format!("sample {id} corners must have 4 points"));
    };
    let top_edge = parse_point_list(req_array(obj, "top_edge")?)?;
    let bottom_edge = parse_point_list(req_array(obj, "bottom_edge")?)?;

    Ok(GroundTruthSample {
        id,
        filename,
        width,
        height,
        in_bounds,
        visible_on_cylinder,
        params,
        corners: [*c0, *c1, *c2, *c3],
        top_edge,
        bottom_edge,
    })
}

fn parse_point_list(arr: &[JsonValue]) -> Result<Vec<[f64; 2]>, String> {
    let mut pts = Vec::with_capacity(arr.len());
    for item in arr {
        let pair = item.as_array()?;
        let [x, y] = pair else {
            return Err("point must contain exactly 2 numbers".into());
        };
        pts.push([x.as_f64()?, y.as_f64()?]);
    }
    Ok(pts)
}

// ============================================================================
// Minimal zero-dependency RFC 8259 JSON parser for ground_truth.json
// ============================================================================

enum JsonValue {
    Null,
    Bool(bool),
    Number(f64),
    String(String),
    Array(Vec<JsonValue>),
    Object(HashMap<String, JsonValue>),
}

impl JsonValue {
    fn as_object(&self) -> Result<&HashMap<String, JsonValue>, String> {
        let Self::Object(map) = self else {
            return Err("expected JSON object".into());
        };
        Ok(map)
    }

    fn as_array(&self) -> Result<&[JsonValue], String> {
        let Self::Array(items) = self else {
            return Err("expected JSON array".into());
        };
        Ok(items)
    }

    fn as_str(&self) -> Result<&str, String> {
        let Self::String(s) = self else {
            return Err("expected JSON string".into());
        };
        Ok(s)
    }

    fn as_bool(&self) -> Result<bool, String> {
        let Self::Bool(b) = self else {
            return Err("expected JSON boolean".into());
        };
        Ok(*b)
    }

    fn as_f64(&self) -> Result<f64, String> {
        let Self::Number(n) = self else {
            return Err("expected JSON number".into());
        };
        if !n.is_finite() {
            return Err("JSON number must be finite".into());
        }
        Ok(*n)
    }

    fn as_u32(&self) -> Result<u32, String> {
        let n = self.as_f64()?;
        if n < 0.0 || n > f64::from(u32::MAX) || n.fract() != 0.0 {
            return Err(format!("expected non-negative u32 integer, got {n}"));
        }
        #[expect(
            clippy::cast_possible_truncation,
            reason = "n is validated as an exact integer within [0, u32::MAX]"
        )]
        Ok(n as u32)
    }

    fn as_u64(&self) -> Result<u64, String> {
        let n = self.as_f64()?;
        if n < 0.0 || n > 9_007_199_254_740_992.0 || n.fract() != 0.0 {
            return Err(format!("expected non-negative integer, got {n}"));
        }
        #[expect(
            clippy::cast_possible_truncation,
            reason = "n is validated as an exact integer within [0, 2^53]"
        )]
        Ok(n as u64)
    }

    fn as_i64(&self) -> Result<i64, String> {
        let n = self.as_f64()?;
        if !(-9_007_199_254_740_992.0..=9_007_199_254_740_992.0).contains(&n) || n.fract() != 0.0 {
            return Err(format!("expected integer, got {n}"));
        }
        #[expect(
            clippy::cast_possible_truncation,
            reason = "n is validated as an exact integer within [-2^53, 2^53]"
        )]
        Ok(n as i64)
    }
}

fn req_field<'a>(obj: &'a HashMap<String, JsonValue>, key: &str) -> Result<&'a JsonValue, String> {
    obj.get(key).ok_or_else(|| format!("missing required field '{key}'"))
}

fn req_str<'a>(obj: &'a HashMap<String, JsonValue>, key: &str) -> Result<&'a str, String> {
    req_field(obj, key)?.as_str()
}

fn req_bool(obj: &HashMap<String, JsonValue>, key: &str) -> Result<bool, String> {
    req_field(obj, key)?.as_bool()
}

fn req_f64(obj: &HashMap<String, JsonValue>, key: &str) -> Result<f64, String> {
    req_field(obj, key)?.as_f64()
}

fn req_u32(obj: &HashMap<String, JsonValue>, key: &str) -> Result<u32, String> {
    req_field(obj, key)?.as_u32()
}

fn req_u64(obj: &HashMap<String, JsonValue>, key: &str) -> Result<u64, String> {
    req_field(obj, key)?.as_u64()
}

fn req_i64(obj: &HashMap<String, JsonValue>, key: &str) -> Result<i64, String> {
    req_field(obj, key)?.as_i64()
}

fn req_array<'a>(
    obj: &'a HashMap<String, JsonValue>,
    key: &str,
) -> Result<&'a [JsonValue], String> {
    req_field(obj, key)?.as_array()
}

fn req_object<'a>(
    obj: &'a HashMap<String, JsonValue>,
    key: &str,
) -> Result<&'a HashMap<String, JsonValue>, String> {
    req_field(obj, key)?.as_object()
}

struct JsonParser<'a> {
    src: &'a str,
    bytes: &'a [u8],
    pos: usize,
}

impl<'a> JsonParser<'a> {
    fn new(src: &'a str) -> Self {
        Self { src, bytes: src.as_bytes(), pos: 0 }
    }

    fn parse_root(&mut self) -> Result<JsonValue, String> {
        let val = self.parse_value()?;
        self.skip_ws();
        if self.pos != self.bytes.len() {
            return Err(format!("unexpected trailing bytes at offset {}", self.pos));
        }
        Ok(val)
    }

    fn skip_ws(&mut self) {
        while let Some(&b) = self.bytes.get(self.pos) {
            if matches!(b, b' ' | b'\n' | b'\r' | b'\t') {
                self.pos += 1;
            } else {
                break;
            }
        }
    }

    fn peek(&self) -> Option<u8> {
        self.bytes.get(self.pos).copied()
    }

    fn bump(&mut self) -> Option<u8> {
        let b = self.peek()?;
        self.pos += 1;
        Some(b)
    }

    fn parse_value(&mut self) -> Result<JsonValue, String> {
        self.skip_ws();
        let Some(b) = self.peek() else {
            return Err(format!("unexpected end of input at offset {}", self.pos));
        };
        match b {
            b'{' => self.parse_object(),
            b'[' => self.parse_array(),
            b'"' => self.parse_string().map(JsonValue::String),
            b't' => self.expect_literal(b"true", JsonValue::Bool(true)),
            b'f' => self.expect_literal(b"false", JsonValue::Bool(false)),
            b'n' => self.expect_literal(b"null", JsonValue::Null),
            b'-' | b'0'..=b'9' => self.parse_number(),
            other => Err(format!("unexpected byte 0x{other:02x} at offset {}", self.pos)),
        }
    }

    fn expect_literal(&mut self, lit: &[u8], value: JsonValue) -> Result<JsonValue, String> {
        let end = self.pos.saturating_add(lit.len());
        if self.bytes.get(self.pos..end) == Some(lit) {
            self.pos = end;
            Ok(value)
        } else {
            Err(format!("invalid literal at offset {}", self.pos))
        }
    }

    fn parse_object(&mut self) -> Result<JsonValue, String> {
        self.pos += 1; // '{'
        self.skip_ws();
        let mut map = HashMap::new();
        if self.peek() == Some(b'}') {
            self.pos += 1;
            return Ok(JsonValue::Object(map));
        }
        loop {
            self.skip_ws();
            if self.peek() != Some(b'"') {
                return Err(format!("expected string key at offset {}", self.pos));
            }
            let key = self.parse_string()?;
            self.skip_ws();
            if self.bump() != Some(b':') {
                return Err(format!("expected ':' at offset {}", self.pos));
            }
            let val = self.parse_value()?;
            map.insert(key, val);
            self.skip_ws();
            match self.bump() {
                Some(b',') => continue,
                Some(b'}') => return Ok(JsonValue::Object(map)),
                _ => return Err(format!("expected ',' or '}}' at offset {}", self.pos)),
            }
        }
    }

    fn parse_array(&mut self) -> Result<JsonValue, String> {
        self.pos += 1; // '['
        self.skip_ws();
        let mut items = Vec::new();
        if self.peek() == Some(b']') {
            self.pos += 1;
            return Ok(JsonValue::Array(items));
        }
        loop {
            items.push(self.parse_value()?);
            self.skip_ws();
            match self.bump() {
                Some(b',') => continue,
                Some(b']') => return Ok(JsonValue::Array(items)),
                _ => return Err(format!("expected ',' or ']' at offset {}", self.pos)),
            }
        }
    }

    fn parse_string(&mut self) -> Result<String, String> {
        self.pos += 1; // opening '"'
        let mut out = String::new();
        while let Some(b) = self.bump() {
            match b {
                b'"' => return Ok(out),
                b'\\' => {
                    let Some(esc) = self.bump() else {
                        return Err(format!("unterminated escape at offset {}", self.pos));
                    };
                    match esc {
                        b'"' => out.push('"'),
                        b'\\' => out.push('\\'),
                        b'/' => out.push('/'),
                        b'b' => out.push('\u{0008}'),
                        b'f' => out.push('\u{000C}'),
                        b'n' => out.push('\n'),
                        b'r' => out.push('\r'),
                        b't' => out.push('\t'),
                        b'u' => {
                            let code = self.parse_hex4()?;
                            let ch = char::from_u32(u32::from(code)).ok_or_else(|| {
                                format!("unsupported unicode escape \\u{code:04x}")
                            })?;
                            out.push(ch);
                        }
                        other => {
                            return Err(format!(
                                "invalid escape byte 0x{other:02x} at offset {}",
                                self.pos
                            ));
                        }
                    }
                }
                _ if b < 0x80 => out.push(char::from(b)),
                _ => {
                    let start = self.pos - 1;
                    let rest = self
                        .src
                        .get(start..)
                        .ok_or_else(|| format!("invalid UTF-8 boundary at offset {start}"))?;
                    let ch = rest
                        .chars()
                        .next()
                        .ok_or_else(|| format!("unexpected end of string at offset {start}"))?;
                    out.push(ch);
                    self.pos = start + ch.len_utf8();
                }
            }
        }
        Err("unterminated JSON string".into())
    }

    fn parse_hex4(&mut self) -> Result<u16, String> {
        let end = self.pos.saturating_add(4);
        let slice = self
            .src
            .get(self.pos..end)
            .ok_or_else(|| format!("incomplete \\u escape at offset {}", self.pos))?;
        let val = u16::from_str_radix(slice, 16)
            .map_err(|_| format!("invalid \\u escape '{slice}' at offset {}", self.pos))?;
        self.pos = end;
        Ok(val)
    }

    fn parse_number(&mut self) -> Result<JsonValue, String> {
        let start = self.pos;
        if self.peek() == Some(b'-') {
            self.pos += 1;
        }
        while let Some(b) = self.peek() {
            if matches!(b, b'0'..=b'9' | b'.' | b'e' | b'E' | b'+' | b'-') {
                self.pos += 1;
            } else {
                break;
            }
        }
        let slice = self
            .src
            .get(start..self.pos)
            .ok_or_else(|| format!("invalid number slice at offset {start}"))?;
        let num: f64 = slice
            .parse()
            .map_err(|_| format!("invalid JSON number '{slice}' at offset {start}"))?;
        Ok(JsonValue::Number(num))
    }
}
