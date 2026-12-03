use std::error::Error;

use g2p::{GaloisField, g2p};
use image::{GrayImage, Luma, imageops};
use rrmqr::{
    DeQRError, PreparedImage,
    prepare::PreparationConfig,
    rmqr_decode::{RectBitGrid, RmqrRawData, decode_rmqr},
    rmqr_ecc::{correct_rmqr_block, rmqr_ecc_candidates},
    rmqr_version_db::{
        RMQR_FORMAT_PATTERNS_MAIN, RMQR_FORMAT_PATTERNS_SUB, RMQR_VERSION_DATA,
        get_alignment_positions, is_rmqr_reserved, rmqr_mask_bit,
    },
};

g2p!(TestGF256, 8, modulus: 0b1_0001_1101);

struct RawGrid {
    width: usize,
    height: usize,
    cells: Vec<bool>,
}

impl RawGrid {
    fn new(height: usize, width: usize) -> Self {
        Self { width, height, cells: vec![false; width * height] }
    }

    fn set(&mut self, row: usize, col: usize, val: bool) {
        if let Some(slot) = self.cells.get_mut(row * self.width + col) {
            *slot = val;
        }
    }
}

impl RectBitGrid for RawGrid {
    fn width(&self) -> usize {
        self.width
    }

    fn height(&self) -> usize {
        self.height
    }

    fn bit(&self, row: usize, col: usize) -> bool {
        self.cells.get(row * self.width + col).copied().unwrap_or(false)
    }
}

fn rs_encode(data: &[u8], nsym: usize) -> Vec<u8> {
    let mut g = vec![TestGF256::ONE];
    for i in 0..nsym {
        let mut ng = vec![TestGF256::ZERO; g.len() + 1];
        let alpha_i = TestGF256::GENERATOR.pow(i);
        for (j, &c) in g.iter().enumerate() {
            if let Some(slot) = ng.get_mut(j) {
                *slot += c;
            }
            if let Some(slot) = ng.get_mut(j + 1) {
                *slot += c * alpha_i;
            }
        }
        g = ng;
    }

    let mut res = vec![TestGF256::ZERO; data.len() + nsym];
    for (slot, &b) in res.iter_mut().zip(data.iter()) {
        *slot = TestGF256(b);
    }

    for i in 0..data.len() {
        let coef = res.get(i).copied().unwrap_or(TestGF256::ZERO);
        if coef != TestGF256::ZERO {
            for (slot, &gj) in res.iter_mut().skip(i + 1).zip(g.iter().skip(1)) {
                *slot += gj * coef;
            }
        }
    }

    res.into_iter().skip(data.len()).map(|x| x.0).collect()
}

fn encode_rmqr_codewords(ver_idx: usize, ecc_level: u8, payload: &[u8]) -> Option<Vec<u8>> {
    let info = RMQR_VERSION_DATA.get(ver_idx)?;
    let ecc = info.ecc.get(usize::from(ecc_level))?;
    let total_data = ecc.dw;
    let total_cw = ecc.bs;
    let ns = ecc.ns;
    let ecc_per_block = total_cw.checked_sub(total_data)? / ns;

    let mut bits = Vec::with_capacity(total_data * 8);
    let push_bits = |bits: &mut Vec<bool>, val: usize, n: usize| {
        for s in (0..n).rev() {
            bits.push(((val >> s) & 1) != 0);
        }
    };
    push_bits(&mut bits, 0b011, 3);
    push_bits(&mut bits, payload.len(), info.char_count_bits.byte);
    for &b in payload {
        push_bits(&mut bits, usize::from(b), 8);
    }

    let max_bits = total_data * 8;
    let term_bits = 3.min(max_bits.saturating_sub(bits.len()));
    bits.extend(std::iter::repeat_n(false, term_bits));
    while !bits.len().is_multiple_of(8) {
        bits.push(false);
    }

    let mut data_bytes = Vec::with_capacity(total_data);
    for chunk in bits.chunks(8) {
        let mut b = 0u8;
        for &bit in chunk {
            b = (b << 1) | u8::from(bit);
        }
        data_bytes.push(b);
    }

    let pads = [0xECu8, 0x11u8];
    let mut pad_i = 0usize;
    while data_bytes.len() < total_data {
        if let Some(&pad) = pads.get(pad_i % 2) {
            data_bytes.push(pad);
        }
        pad_i += 1;
    }

    let base = total_data / ns;
    let num_large = total_data % ns;
    let num_small = ns - num_large;
    let mut blocks = Vec::with_capacity(ns);
    let mut ptr = 0usize;
    for i in 0..ns {
        let len = base + usize::from(i >= num_small);
        let d = data_bytes.get(ptr..ptr + len)?.to_vec();
        ptr += len;
        let e = rs_encode(&d, ecc_per_block);
        blocks.push((d, e));
    }

    let mut out = Vec::with_capacity(total_cw);
    for i in 0..=base {
        for (d, _) in &blocks {
            if let Some(&b) = d.get(i) {
                out.push(b);
            }
        }
    }
    for i in 0..ecc_per_block {
        for (_, e) in &blocks {
            if let Some(&b) = e.get(i) {
                out.push(b);
            }
        }
    }

    Some(out)
}

fn build_rmqr_grid(ver_idx: usize, ecc_level: u8, bytes: &[u8]) -> Option<RawGrid> {
    let info = RMQR_VERSION_DATA.get(ver_idx)?;
    let height = info.height;
    let width = info.width;
    let mut g = RawGrid::new(height, width);

    for c in 0..width {
        g.set(0, c, c.is_multiple_of(2));
        g.set(height - 1, c, c.is_multiple_of(2));
    }
    for r in 0..height {
        g.set(r, 0, r.is_multiple_of(2));
        g.set(r, width - 1, r.is_multiple_of(2));
    }

    for r in 0..8.min(height) {
        for c in 0..8.min(width) {
            let dark = if r < 7 && c < 7 {
                r == 0
                    || r == 6
                    || c == 0
                    || c == 6
                    || ((2..=4).contains(&r) && (2..=4).contains(&c))
            } else {
                false
            };
            g.set(r, c, dark);
        }
    }

    g.set(0, width - 3, true);
    g.set(0, width - 2, true);
    g.set(0, width - 1, true);
    g.set(1, width - 2, false);
    g.set(1, width - 1, true);
    g.set(2, width - 1, true);

    if height > 7 {
        if height >= 11 {
            g.set(height - 3, 0, true);
            g.set(height - 2, 0, true);
        }
        g.set(height - 2, 1, false);
        g.set(height - 1, 0, true);
        g.set(height - 1, 1, true);
        g.set(height - 1, 2, true);
    }

    for dr in 0..5 {
        for dc in 0..5 {
            let r = height - 5 + dr;
            let c = width - 5 + dc;
            let dark = dr == 0 || dr == 4 || dc == 0 || dc == 4 || (dr == 2 && dc == 2);
            g.set(r, c, dark);
        }
    }

    for &cx in get_alignment_positions(width) {
        for r in 1..height - 1 {
            g.set(r, cx, r.is_multiple_of(2));
        }
        for &cy in &[1usize, height - 2] {
            for r in cy.saturating_sub(1)..=(cy + 1) {
                for c in cx.saturating_sub(1)..=(cx + 1) {
                    g.set(r, c, r != cy || c != cx);
                }
            }
        }
    }

    let fmt_idx = (usize::from(ecc_level) << 5) | ver_idx;
    let main_pat = *RMQR_FORMAT_PATTERNS_MAIN.get(fmt_idx)?;
    let mut bit_i = 17usize;
    for y in (1..=3).rev() {
        g.set(y, 11, ((main_pat >> bit_i) & 1) != 0);
        bit_i = bit_i.saturating_sub(1);
    }
    for x in (8..=10).rev() {
        for y in (1..=5).rev() {
            g.set(y, x, ((main_pat >> bit_i) & 1) != 0);
            bit_i = bit_i.saturating_sub(1);
        }
    }

    let sub_pat = *RMQR_FORMAT_PATTERNS_SUB.get(fmt_idx)?;
    let mut bit_i = 17usize;
    let row_top = height - 6;
    for c in [width - 3, width - 4, width - 5] {
        g.set(row_top, c, ((sub_pat >> bit_i) & 1) != 0);
        bit_i = bit_i.saturating_sub(1);
    }
    for x_off in 6..=8 {
        let col = width - x_off;
        for y_off in 2..=6 {
            let row = height - y_off;
            g.set(row, col, ((sub_pat >> bit_i) & 1) != 0);
            bit_i = bit_i.saturating_sub(1);
        }
    }

    let mut bits = Vec::with_capacity(bytes.len() * 8);
    for &b in bytes {
        for s in (0..8).rev() {
            bits.push(((b >> s) & 1) != 0);
        }
    }

    let mut bi = 0usize;
    let mut col = width - 2;
    while col > 0 {
        let col_right = col;
        let col_left = col - 1;
        let pair_index = (width - 1 - col) / 2;
        let going_up = pair_index.is_multiple_of(2);

        let mut place = |row: usize, c: usize| {
            if !is_rmqr_reserved(height, width, row, c)
                && let Some(&bit) = bits.get(bi)
            {
                g.set(row, c, bit ^ rmqr_mask_bit(row, c));
                bi += 1;
            }
        };

        if going_up {
            for row in (0..height).rev() {
                place(row, col_right);
                if col_left > 0 {
                    place(row, col_left);
                }
            }
        } else {
            for row in 0..height {
                place(row, col_right);
                if col_left > 0 {
                    place(row, col_left);
                }
            }
        }

        if col < 2 {
            break;
        }
        col -= 2;
    }

    Some(g)
}

fn render_grid(g: &RawGrid, mod_px: u32, quiet_mods: u32) -> Option<GrayImage> {
    let w = (u32::try_from(g.width).ok()? + 2 * quiet_mods) * mod_px;
    let h = (u32::try_from(g.height).ok()? + 2 * quiet_mods) * mod_px;
    let mut img = GrayImage::from_pixel(w, h, Luma([255]));
    for (r_u32, r) in (0u32..).zip(0..g.height) {
        for (c_u32, c) in (0u32..).zip(0..g.width) {
            if g.bit(r, c) {
                for dy in 0..mod_px {
                    for dx in 0..mod_px {
                        let px = (c_u32 + quiet_mods) * mod_px + dx;
                        let py = (r_u32 + quiet_mods) * mod_px + dy;
                        img.put_pixel(px, py, Luma([0]));
                    }
                }
            }
        }
    }
    Some(img)
}

#[test]
fn test_rmqr_r9x139_mixed_modes_multiblock_stream() -> Result<(), Box<dyn Error>> {
    rrmqr::debug::disable_debug();
    let codewords: [u8; 99] = [
        0x41, 0x9C, 0xEC, 0x9E, 0x0C, 0x0C, 0xC0, 0xD1, 0x04, 0x0D, 0x91, 0xD4, 0x3A, 0x8E, 0xDC,
        0x4D, 0xD9, 0x0D, 0x56, 0xDB, 0x1E, 0x0D, 0x59, 0xD8, 0x13, 0xD5, 0x11, 0x4E, 0x1E, 0x1C,
        0x94, 0xDA, 0x1C, 0x55, 0x94, 0x19, 0x56, 0x99, 0x55, 0x90, 0x0C, 0x82, 0xDD, 0x3C, 0xCD,
        0x1B, 0xCC, 0x08, 0x9B, 0xC9, 0xCE, 0x75, 0x19, 0x62, 0x9E, 0x34, 0x8E, 0xB4, 0x11, 0x37,
        0x51, 0xBB, 0x80, 0xD8, 0xFC, 0xF3, 0xCA, 0x60, 0xD3, 0x78, 0xC6, 0x58, 0x3D, 0x10, 0x1B,
        0x4E, 0x57, 0x10, 0x6D, 0xA3, 0xBA, 0x4A, 0x2B, 0x57, 0x19, 0xD6, 0x12, 0x9E, 0xD9, 0x7F,
        0x0E, 0x1C, 0xBA, 0x92, 0x9A, 0x8C, 0x7A, 0xBB, 0x09,
    ];
    let expected = "VER10 YseXydLDzPrQYT3w72o8fz8EFrx3D7R947l7cU8siTff6G2I6B8Dihow";

    let grid = build_rmqr_grid(9, 0, &codewords).ok_or("failed to build R9x139 grid")?;
    let mut logical_out = Vec::new();
    let meta = decode_rmqr(&grid, &mut logical_out)?;
    assert_eq!(meta.version.height, 9);
    assert_eq!(meta.version.width, 139);
    assert_eq!(meta.ecc_level, 0);
    assert_eq!(String::from_utf8(logical_out)?, expected);

    let img = render_grid(&grid, 5, 3).ok_or("failed to render R9x139 image")?;
    let mut prepared = PreparedImage::prepare(img);
    let grids = prepared.detect_rmqr_grids();
    assert_eq!(grids.len(), 1);
    let first = grids.first().ok_or("missing detected rMQR grid")?;
    let (img_meta, content) = first.decode()?;
    assert_eq!(img_meta.version.height, 9);
    assert_eq!(img_meta.version.width, 139);
    assert_eq!(content, expected);
    Ok(())
}

#[test]
fn test_rmqr_all_versions_logical_and_image_decode() -> Result<(), Box<dyn Error>> {
    rrmqr::debug::disable_debug();
    for (ver_idx, info) in RMQR_VERSION_DATA.iter().enumerate() {
        for ecc_level in [0u8, 1u8] {
            let ecc = info.ecc.get(usize::from(ecc_level)).ok_or("missing ecc level")?;
            let max_bytes = ecc.dw.saturating_sub(2).min(40);
            let payload: String = format!("V{ver_idx:02}E{ecc_level}")
                .chars()
                .chain("abcdefghijklmnopqrstuvwxyz0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ".chars())
                .take(max_bytes)
                .collect();

            let cw = encode_rmqr_codewords(ver_idx, ecc_level, payload.as_bytes())
                .ok_or("failed to encode codewords")?;
            let grid = build_rmqr_grid(ver_idx, ecc_level, &cw).ok_or("failed to build grid")?;

            let mut out = Vec::new();
            decode_rmqr(&grid, &mut out)?;
            assert_eq!(
                out,
                payload.as_bytes(),
                "logical decode mismatch R{}x{}",
                info.height,
                info.width
            );

            let img = render_grid(&grid, 5, 3).ok_or("failed to render image")?;
            let mut prepared = PreparedImage::prepare(img);
            let grids = prepared.detect_rmqr_grids();
            let decoded = grids.iter().find_map(|g| g.decode().ok()).map(|(_, s)| s);
            assert_eq!(
                decoded.as_deref(),
                Some(payload.as_str()),
                "image decode mismatch R{}x{} ecc={ecc_level}",
                info.height,
                info.width
            );
        }
    }
    Ok(())
}

#[test]
fn test_rmqr_wide_small_modules_and_rotations() -> Result<(), Box<dyn Error>> {
    rrmqr::debug::disable_debug();
    for ver_idx in [4usize, 9, 15, 21, 26, 31] {
        let info = RMQR_VERSION_DATA.get(ver_idx).ok_or("invalid version index")?;
        let payload = format!("WIDE-R{}x{}-TEST-PAYLOAD-1234567890", info.height, info.width);
        let cw = encode_rmqr_codewords(ver_idx, 0, payload.as_bytes())
            .ok_or("failed to encode codewords")?;
        let grid = build_rmqr_grid(ver_idx, 0, &cw).ok_or("failed to build grid")?;

        for mod_px in [2u32, 3, 4, 5, 6] {
            let base = render_grid(&grid, mod_px, 3).ok_or("failed to render grid")?;
            let rotated = [
                ("0deg", base.clone()),
                ("90deg", imageops::rotate90(&base)),
                ("180deg", imageops::rotate180(&base)),
                ("270deg", imageops::rotate270(&base)),
            ];
            for (rot_name, img) in rotated {
                let mut prepared = PreparedImage::prepare(img);
                let grids = prepared.detect_rmqr_grids();
                let decoded = grids.iter().find_map(|g| g.decode().ok()).map(|(_, s)| s);
                assert_eq!(
                    decoded.as_deref(),
                    Some(payload.as_str()),
                    "wide decode failed R{}x{} {mod_px}px {rot_name}",
                    info.height,
                    info.width
                );
            }
        }
    }
    Ok(())
}

#[test]
fn test_rmqr_wide_tilted_and_fractional_scale() -> Result<(), Box<dyn Error>> {
    rrmqr::debug::disable_debug();
    for ver_idx in [9usize, 15, 21, 31] {
        let info = RMQR_VERSION_DATA.get(ver_idx).ok_or("invalid version index")?;
        let payload = format!("TILTED-R{}x{}-TEST-PAYLOAD-12345", info.height, info.width);
        let cw = encode_rmqr_codewords(ver_idx, 0, payload.as_bytes())
            .ok_or("failed to encode codewords")?;
        let grid = build_rmqr_grid(ver_idx, 0, &cw).ok_or("failed to build grid")?;

        let img5 = render_grid(&grid, 5, 4).ok_or("failed to render 5px grid")?;
        for scale in [0.86f32, 1.14f32] {
            #[expect(
                clippy::cast_possible_truncation,
                reason = "scaled test image dimensions are small positive integers"
            )]
            let nw = (img5.width() as f32 * scale).round().max(1.0) as u32;
            #[expect(
                clippy::cast_possible_truncation,
                reason = "scaled test image dimensions are small positive integers"
            )]
            let nh = (img5.height() as f32 * scale).round().max(1.0) as u32;
            let resized = imageops::resize(&img5, nw, nh, imageops::FilterType::Triangle);
            let mut prepared = PreparedImage::prepare(resized);
            let grids = prepared.detect_rmqr_grids();
            let decoded = grids.iter().find_map(|g| g.decode().ok()).map(|(_, s)| s);
            assert_eq!(
                decoded.as_deref(),
                Some(payload.as_str()),
                "scaled decode failed R{}x{} scale={scale}",
                info.height,
                info.width
            );
        }

        let img6 = render_grid(&grid, 6, 4).ok_or("failed to render 6px grid")?;
        for deg in [1.5f32, -2.0, 5.0, -7.0] {
            let rad = deg.to_radians();
            let cos = rad.cos();
            let sin = rad.sin();
            let pad = 120u32;
            let cw_img = img6.width() + 2 * pad;
            let ch_img = img6.height() + 2 * pad;
            let cx = cw_img as f32 * 0.5;
            let cy = ch_img as f32 * 0.5;
            let scx = img6.width() as f32 * 0.5;
            let scy = img6.height() as f32 * 0.5;
            let mut rotated = GrayImage::from_pixel(cw_img, ch_img, Luma([255]));
            for y in 0..ch_img {
                for x in 0..cw_img {
                    let dx = x as f32 - cx;
                    let dy = y as f32 - cy;
                    let sx = dx * cos + dy * sin + scx;
                    let sy = -dx * sin + dy * cos + scy;
                    if sx >= 0.0
                        && sy >= 0.0
                        && sx < (img6.width() - 1) as f32
                        && sy < (img6.height() - 1) as f32
                    {
                        #[expect(
                            clippy::cast_possible_truncation,
                            reason = "source coordinates are bounds-checked within image u32 dimensions"
                        )]
                        let ix = sx.round() as u32;
                        #[expect(
                            clippy::cast_possible_truncation,
                            reason = "source coordinates are bounds-checked within image u32 dimensions"
                        )]
                        let iy = sy.round() as u32;
                        rotated.put_pixel(x, y, *img6.get_pixel(ix, iy));
                    }
                }
            }
            let mut prepared = PreparedImage::prepare(rotated);
            let grids = prepared.detect_rmqr_grids();
            let decoded = grids.iter().find_map(|g| g.decode().ok()).map(|(_, s)| s);
            assert_eq!(
                decoded.as_deref(),
                Some(payload.as_str()),
                "rotated decode failed R{}x{} deg={deg}",
                info.height,
                info.width
            );
        }
    }
    Ok(())
}

#[test]
fn test_rmqr_multiblock_ecc_correction() -> Result<(), Box<dyn Error>> {
    rrmqr::debug::disable_debug();
    for (ver_idx, ecc_level) in [(9usize, 0u8), (9, 1), (31, 0)] {
        let info = RMQR_VERSION_DATA.get(ver_idx).ok_or("invalid version index")?;
        let payload = format!("ECC-R{}x{}E{}-MULTIBLOCK-CHECK", info.height, info.width, ecc_level);
        let mut cw = encode_rmqr_codewords(ver_idx, ecc_level, payload.as_bytes())
            .ok_or("failed to encode codewords")?;

        // Flip bytes across multiple interleaved blocks
        for idx in [0usize, 1, 2, 10, 11] {
            if let Some(slot) = cw.get_mut(idx) {
                *slot ^= 0x5A;
            }
        }

        let mut raw = RmqrRawData::new();
        for &b in &cw {
            for s in (0..8).rev() {
                raw.push(((b >> s) & 1) != 0);
            }
        }

        let meta = rrmqr::RmqrMetaData {
            version: rrmqr::RmqrVersion::from_dimensions(info.height, info.width)?,
            ecc_level,
        };
        let cands = rmqr_ecc_candidates(&meta, &raw, &[]);
        assert!(
            !cands.is_empty(),
            "ECC correction failed for R{}x{} ecc={ecc_level}",
            info.height,
            info.width
        );

        let grid = build_rmqr_grid(ver_idx, ecc_level, &cw).ok_or("failed to build grid")?;
        let mut out = Vec::new();
        decode_rmqr(&grid, &mut out)?;
        assert_eq!(out, payload.as_bytes());
    }
    Ok(())
}

/// Warp a rendered source image into a destination canvas using an independent
/// inverse homography mapping source corners `[TL, TR, BR, BL]` onto `dst_quad`.
fn warp_projective(
    src: &GrayImage,
    dst_w: u32,
    dst_h: u32,
    dst_quad: [(f64, f64); 4],
    bg_luma: u8,
) -> Option<GrayImage> {
    let sw = f64::from(src.width());
    let sh = f64::from(src.height());
    let [(x0, y0), (x1, y1), (x2, y2), (x3, y3)] = dst_quad;

    // Solve homography from unit square [0,1]^2 to dst_quad:
    // H = [[a, b, c], [d, e, f], [g, h, 1]]
    let dx1 = x1 - x2;
    let dx2 = x3 - x2;
    let dx3 = x0 - x1 + x2 - x3;
    let dy1 = y1 - y2;
    let dy2 = y3 - y2;
    let dy3 = y0 - y1 + y2 - y3;

    let det = dx1 * dy2 - dx2 * dy1;
    if det.abs() < 1e-12 {
        return None;
    }
    let g = (dx3 * dy2 - dx2 * dy3) / det;
    let h = (dx1 * dy3 - dx3 * dy1) / det;
    let a = x1 - x0 + g * x1;
    let b = x3 - x0 + h * x3;
    let c = x0;
    let d = y1 - y0 + g * y1;
    let e = y3 - y0 + h * y3;
    let f = y0;

    // Adjugate of H (proportional to H^-1 in projective coordinates)
    let ia = e - f * h;
    let ib = c * h - b;
    let ic = b * f - c * e;
    let id = f * g - d;
    let ie = a - c * g;
    let if_ = c * d - a * f;
    let ig = d * h - e * g;
    let ih = b * g - a * h;
    let ii = a * e - b * d;

    let mut out = GrayImage::from_pixel(dst_w, dst_h, Luma([bg_luma]));
    for y in 0..dst_h {
        let py = f64::from(y) + 0.5;
        for x in 0..dst_w {
            let px = f64::from(x) + 0.5;
            let w = ig * px + ih * py + ii;
            if w.abs() < 1e-12 {
                continue;
            }
            let u = ((ia * px + ib * py + ic) / w) * sw;
            let v = ((id * px + ie * py + if_) / w) * sh;
            if u >= 0.0 && v >= 0.0 && u < sw && v < sh {
                #[expect(
                    clippy::cast_possible_truncation,
                    reason = "u and v are bounds-checked within src u32 dimensions"
                )]
                let sx = u as u32;
                #[expect(
                    clippy::cast_possible_truncation,
                    reason = "u and v are bounds-checked within src u32 dimensions"
                )]
                let sy = v as u32;
                out.put_pixel(x, y, *src.get_pixel(sx, sy));
            }
        }
    }

    Some(out)
}

#[test]
fn test_rmqr_binaryzero_perspective_fixture() -> Result<(), Box<dyn Error>> {
    rrmqr::debug::disable_debug();
    let img = image::load_from_memory(include_bytes!("data/rmqr-binaryzero-1-byte-persp.png"))?
        .to_luma8();
    let mut prepared = PreparedImage::prepare(img);
    let grids = prepared.detect_rmqr_grids();
    assert_eq!(grids.len(), 1, "expected 1 detected rMQR grid");

    let first = grids.first().ok_or("missing detected rMQR grid")?;
    let mut out = Vec::new();
    let meta = first.decode_to(&mut out)?;
    assert_eq!(meta.version.height, 11);
    assert_eq!(meta.version.width, 27);
    assert_eq!(out, vec![0x00]);

    // Verify all 4 corners stay close to ground truth
    let expected_corners = [(238, 124), (1050, 161), (968, 494), (174, 544)];
    for (idx, (got, (ex, ey))) in first.bounds.iter().zip(expected_corners).enumerate() {
        let err = f64::from(got.x - ex).hypot(f64::from(got.y - ey));
        assert!(
            err < 8.0,
            "corner {idx} error too large: got ({},{}), expected ({ex},{ey}), err={err:.1}px",
            got.x,
            got.y
        );
    }

    // Verify Bit 0 (grid[5, 25]) sampling point stays near ground truth (972, 330)
    let (bx, by) = first.grid.get_pixel_coords(5, 25);
    let bit0_err = (bx - 972.0).hypot(by - 330.0);
    assert!(
        bit0_err < 8.0,
        "Bit 0 position error too large: got ({bx:.1},{by:.1}), expected (972,330), err={bit0_err:.1}px"
    );

    Ok(())
}

#[test]
fn test_rmqr_sheared_codes() -> Result<(), Box<dyn Error>> {
    rrmqr::debug::disable_debug();
    let cases = [
        (0usize, 8u32, "SH043"),
        (10, 10, "SH127"),
        (18, 8, "SHEAR-R13x59-PAYLOAD"),
        (9, 6, "SHEAR-R9x139-WIDE-PAYLOAD-123456"),
    ];
    let shears: [(f64, f64); 6] =
        [(0.18, 0.0), (-0.18, 0.0), (0.0, 0.14), (0.0, -0.14), (0.15, 0.10), (-0.15, 0.10)];

    for (ver_idx, mod_px, payload) in cases {
        let info = RMQR_VERSION_DATA.get(ver_idx).ok_or("invalid version index")?;
        let cw = encode_rmqr_codewords(ver_idx, 0, payload.as_bytes())
            .ok_or("failed to encode codewords")?;
        let grid = build_rmqr_grid(ver_idx, 0, &cw).ok_or("failed to build grid")?;
        let src = render_grid(&grid, mod_px, 3).ok_or("failed to render grid")?;
        let sw = f64::from(src.width());
        let sh = f64::from(src.height());

        for (sx, sy) in shears {
            let pad_x = (sh * sx.abs()).ceil() + 60.0;
            let pad_y = (sw * sy.abs()).ceil() + 60.0;
            #[expect(
                clippy::cast_possible_truncation,
                reason = "canvas dimensions are bounded positive test image sizes"
            )]
            let dst_w = (sw + 2.0 * pad_x).ceil() as u32;
            #[expect(
                clippy::cast_possible_truncation,
                reason = "canvas dimensions are bounded positive test image sizes"
            )]
            let dst_h = (sh + 2.0 * pad_y).ceil() as u32;

            let map_pt =
                |x: f64, y: f64| -> (f64, f64) { (pad_x + x + sx * y, pad_y + sy * x + y) };
            let quad = [map_pt(0.0, 0.0), map_pt(sw, 0.0), map_pt(sw, sh), map_pt(0.0, sh)];

            let warped =
                warp_projective(&src, dst_w, dst_h, quad, 255).ok_or("failed to shear image")?;
            let mut prepared = PreparedImage::prepare(warped);
            let grids = prepared.detect_rmqr_grids();
            let decoded = grids.iter().find_map(|g| g.decode().ok()).map(|(_, s)| s);
            assert_eq!(
                decoded.as_deref(),
                Some(payload),
                "sheared decode failed R{}x{} shear=({sx},{sy})",
                info.height,
                info.width
            );
        }
    }
    Ok(())
}

#[test]
fn test_rmqr_perspective_warped_codes() -> Result<(), Box<dyn Error>> {
    rrmqr::debug::disable_debug();
    let versions = [
        (10usize, 14u32, "P1127"),
        (18, 10, "PERSP-R13x59-TEST-DATA"),
        (13, 8, "PERSP-R11x77-WIDE-TEST-DATA"),
    ];

    for (ver_idx, mod_px, payload) in versions {
        let info = RMQR_VERSION_DATA.get(ver_idx).ok_or("invalid version index")?;
        let cw = encode_rmqr_codewords(ver_idx, 0, payload.as_bytes())
            .ok_or("failed to encode codewords")?;
        let grid = build_rmqr_grid(ver_idx, 0, &cw).ok_or("failed to build grid")?;
        let src = render_grid(&grid, mod_px, 2).ok_or("failed to render grid")?;
        let sw = f64::from(src.width());
        let sh = f64::from(src.height());

        let pad = 90.0;
        #[expect(
            clippy::cast_possible_truncation,
            reason = "canvas dimensions are bounded positive test image sizes"
        )]
        let dst_w = (sw + 2.0 * pad).ceil() as u32;
        #[expect(
            clippy::cast_possible_truncation,
            reason = "canvas dimensions are bounded positive test image sizes"
        )]
        let dst_h = (sh + 2.0 * pad).ceil() as u32;

        type PerspCase<'a> = (&'a str, [(f64, f64); 4], u8);

        // Distinct projective distortions with dark background outside a tight 2-module quiet zone
        let quads: [PerspCase<'_>; 4] = [
            // Right-side foreshortening + shear (similar to real camera tilt)
            (
                "right-foreshorten-shear-darkbg",
                [
                    (pad + 0.05 * sh, pad),
                    (pad + 0.85 * sw, pad + 0.10 * sh),
                    (pad + 0.78 * sw, pad + 0.84 * sh),
                    (pad - 0.05 * sh, pad + sh),
                ],
                0,
            ),
            // Left-side foreshortening (right side larger than left)
            (
                "left-foreshorten",
                [
                    (pad + 0.04 * sw, pad + 0.10 * sh),
                    (pad + sw, pad),
                    (pad + 0.96 * sw, pad + sh),
                    (pad, pad + 0.88 * sh),
                ],
                255,
            ),
            // Vertical keystone (top narrower than bottom)
            (
                "vertical-keystone",
                [
                    (pad + 0.06 * sw, pad + 0.05 * sh),
                    (pad + 0.92 * sw, pad),
                    (pad + sw, pad + sh),
                    (pad, pad + 0.96 * sh),
                ],
                255,
            ),
            // Combined perspective + mild tilt
            (
                "combined-3d-tilt",
                [
                    (pad, pad + 0.08 * sh),
                    (pad + 0.88 * sw, pad + 0.02 * sh),
                    (pad + 0.84 * sw, pad + 0.82 * sh),
                    (pad + 0.04 * sw, pad + sh),
                ],
                0,
            ),
        ];

        for (label, quad, bg) in quads {
            let warped = warp_projective(&src, dst_w, dst_h, quad, bg)
                .ok_or("failed to perspective-warp image")?;
            let mut prepared = PreparedImage::prepare(warped);
            let grids = prepared.detect_rmqr_grids();
            let decoded = grids.iter().find_map(|g| g.decode().ok()).map(|(_, s)| s);
            assert_eq!(
                decoded.as_deref(),
                Some(payload),
                "perspective decode failed R{}x{} case={label}",
                info.height,
                info.width
            );
        }
    }
    Ok(())
}

/// Rotate a grayscale image clockwise by `degrees` onto a padded canvas large enough
/// to hold the entire rotated bounding box without cropping.
fn rotate_gray_padded(src: &GrayImage, degrees: f64, bg: u8) -> GrayImage {
    let sw = src.width();
    let sh = src.height();
    let sw_f = f64::from(sw);
    let sh_f = f64::from(sh);

    let rad = degrees.to_radians();
    let cos = rad.cos();
    let sin = rad.sin();
    let pad = 24.0;
    let rot_w = sw_f * cos.abs() + sh_f * sin.abs();
    let rot_h = sw_f * sin.abs() + sh_f * cos.abs();
    #[expect(
        clippy::cast_possible_truncation,
        reason = "padded rotated test image dimensions are bounded positive integers"
    )]
    let dst_w = (rot_w + 2.0 * pad).ceil().max(1.0) as u32;
    #[expect(
        clippy::cast_possible_truncation,
        reason = "padded rotated test image dimensions are bounded positive integers"
    )]
    let dst_h = (rot_h + 2.0 * pad).ceil().max(1.0) as u32;

    let mut dst = GrayImage::from_pixel(dst_w, dst_h, Luma([bg]));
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
            let sx = dx * cos + dy * sin + src_cx;
            let sy = -dx * sin + dy * cos + src_cy;
            if sx < 0.0 || sy < 0.0 || sx > max_sx || sy > max_sy {
                continue;
            }
            #[expect(
                clippy::cast_possible_truncation,
                reason = "sx and sy are bounds-checked within source image dimensions"
            )]
            let x0 = sx.floor() as u32;
            #[expect(
                clippy::cast_possible_truncation,
                reason = "sx and sy are bounds-checked within source image dimensions"
            )]
            let y0 = sy.floor() as u32;
            let x1 = (x0 + 1).min(sw - 1);
            let y1 = (y0 + 1).min(sh - 1);
            let fx = sx - f64::from(x0);
            let fy = sy - f64::from(y0);
            let v = f64::from(src.get_pixel(x0, y0).0[0]) * (1.0 - fx) * (1.0 - fy)
                + f64::from(src.get_pixel(x1, y0).0[0]) * fx * (1.0 - fy)
                + f64::from(src.get_pixel(x0, y1).0[0]) * (1.0 - fx) * fy
                + f64::from(src.get_pixel(x1, y1).0[0]) * fx * fy;
            #[expect(
                clippy::cast_possible_truncation,
                reason = "interpolated luma is clamped to [0, 255]"
            )]
            let byte = v.round().clamp(0.0, 255.0) as u8;
            dst.put_pixel(x, y, Luma([byte]));
        }
    }

    dst
}

#[test]
fn test_rmqr_r7x43_rot5ccw_full_360_rotations() -> Result<(), Box<dyn Error>> {
    rrmqr::debug::disable_debug();
    let img = image::load_from_memory(include_bytes!("data/rmqr-R7x43-rot5ccw.png"))?.to_luma8();

    // Downscale by 2x so the 72-angle sweep runs quickly while preserving crisp geometry
    let scaled = imageops::resize(
        &img,
        (img.width() / 2).max(1),
        (img.height() / 2).max(1),
        imageops::FilterType::Triangle,
    );

    for step in 0..72u32 {
        let deg = f64::from(step * 5);
        let rotated = rotate_gray_padded(&scaled, deg, 255);
        let mut prepared = PreparedImage::prepare(rotated);
        let grids = prepared.detect_rmqr_grids();
        let decoded = grids.iter().find_map(|g| g.decode().ok()).map(|(_, s)| s);
        assert_eq!(
            decoded.as_deref(),
            Some("ASPOSE"),
            "R7x43 full-360 rotation decode failed at {deg} degrees"
        );
    }
    Ok(())
}

struct ConfidenceGrid {
    grid: RawGrid,
    confidences: Vec<u8>,
}

impl ConfidenceGrid {
    fn from_raw(grid: RawGrid) -> Self {
        let len = grid.width * grid.height;
        Self { grid, confidences: vec![255; len] }
    }

    fn set_confidence(&mut self, row: usize, col: usize, conf: u8) {
        if let Some(slot) = self.confidences.get_mut(row * self.grid.width + col) {
            *slot = conf;
        }
    }
}

impl RectBitGrid for ConfidenceGrid {
    fn width(&self) -> usize {
        self.grid.width()
    }

    fn height(&self) -> usize {
        self.grid.height()
    }

    fn bit(&self, row: usize, col: usize) -> bool {
        self.grid.bit(row, col)
    }

    fn bit_confidence(&self, row: usize, col: usize) -> u8 {
        self.confidences.get(row * self.grid.width + col).copied().unwrap_or(255)
    }
}

/// Build an rMQR grid together with per-cell confidences, marking every bit belonging to
/// a byte in `low_conf_bytes` with confidence `20` and all other bits with `255`.
fn build_rmqr_confidence_grid(
    ver_idx: usize,
    ecc_level: u8,
    bytes: &[u8],
    low_conf_bytes: &[usize],
) -> Option<ConfidenceGrid> {
    let raw_grid = build_rmqr_grid(ver_idx, ecc_level, bytes)?;
    let info = RMQR_VERSION_DATA.get(ver_idx)?;
    let height = info.height;
    let width = info.width;
    let mut conf_grid = ConfidenceGrid::from_raw(raw_grid);

    let mut bi = 0usize;
    let total_bits = bytes.len() * 8;
    let mut col = width - 2;
    while col > 0 && bi < total_bits {
        let col_right = col;
        let col_left = col - 1;
        let pair_index = (width - 1 - col) / 2;
        let going_up = pair_index.is_multiple_of(2);

        let mut mark = |row: usize, c: usize| {
            if !is_rmqr_reserved(height, width, row, c) && bi < total_bits {
                let byte_idx = bi / 8;
                if low_conf_bytes.contains(&byte_idx) {
                    conf_grid.set_confidence(row, c, 20);
                }
                bi += 1;
            }
        };

        if going_up {
            for row in (0..height).rev() {
                mark(row, col_right);
                if col_left > 0 {
                    mark(row, col_left);
                }
            }
        } else {
            for row in 0..height {
                mark(row, col_right);
                if col_left > 0 {
                    mark(row, col_left);
                }
            }
        }

        if col < 2 {
            break;
        }
        col -= 2;
    }

    Some(conf_grid)
}

#[test]
fn test_rmqr_rs_erasure_decoding_singleton_bound() -> Result<(), Box<dyn Error>> {
    rrmqr::debug::disable_debug();

    // 1. Direct RS block test at the Singleton bound (E + 2*T == num_ecc)
    let data: Vec<u8> = (0u8..40).map(|i| i.wrapping_mul(37).wrapping_add(11)).collect();
    let num_ecc = 16usize;
    let ecc = rs_encode(&data, num_ecc);
    let mut original = Vec::with_capacity(data.len() + num_ecc);
    original.extend_from_slice(&data);
    original.extend_from_slice(&ecc);

    // E = 10 known erasures + T = 3 unknown errors -> E + 2T = 16 == num_ecc
    let erasure_pos = [0usize, 3, 7, 12, 18, 25, 31, 39, 44, 52];
    let unknown_err_pos = [5usize, 22, 49];

    let mut corrupted = original.clone();
    for &p in erasure_pos.iter().chain(unknown_err_pos.iter()) {
        if let Some(slot) = corrupted.get_mut(p) {
            *slot ^= 0xA5;
        }
    }

    // Error-only decoding MUST fail (13 total errors > num_ecc / 2 = 8)
    let mut no_erasure = corrupted.clone();
    assert_eq!(correct_rmqr_block(&mut no_erasure, num_ecc, &[]), Err(DeQRError::DataEcc));

    // Erasure + error decoding MUST recover the exact original block
    let mut with_erasure = corrupted.clone();
    let corrected = correct_rmqr_block(&mut with_erasure, num_ecc, &erasure_pos)?;
    assert_eq!(corrected, erasure_pos.len() + unknown_err_pos.len());
    assert_eq!(with_erasure, original);

    // Pure erasures up to E == num_ecc (16 erasures, 0 unknown errors)
    let pure_erasures: Vec<usize> = (0..num_ecc).map(|i| i * 3 + 1).collect();
    let mut pure_corrupted = original.clone();
    for &p in &pure_erasures {
        if let Some(slot) = pure_corrupted.get_mut(p) {
            *slot ^= 0x5C;
        }
    }
    assert_eq!(
        correct_rmqr_block(&mut pure_corrupted.clone(), num_ecc, &[]),
        Err(DeQRError::DataEcc)
    );
    let pure_count = correct_rmqr_block(&mut pure_corrupted, num_ecc, &pure_erasures)?;
    assert_eq!(pure_count, num_ecc);
    assert_eq!(pure_corrupted, original);

    // Beyond Singleton bound (E = 8, T = 5 -> E + 2T = 18 > 16): must fail cleanly
    let over_erasures = [1usize, 4, 8, 13, 19, 24, 30, 36];
    let over_unknowns = [2usize, 10, 20, 41, 50];
    let mut over_corrupted = original;
    for &p in over_erasures.iter().chain(over_unknowns.iter()) {
        if let Some(slot) = over_corrupted.get_mut(p) {
            *slot ^= 0x33;
        }
    }
    assert_eq!(
        correct_rmqr_block(&mut over_corrupted, num_ecc, &over_erasures),
        Err(DeQRError::DataEcc)
    );

    // 2. Multi-block interleaved erasure test on R17x139 ECC=H (ver_idx = 31, ecc_level = 1)
    let ver_idx = 31usize;
    let ecc_level = 1u8;
    let info = RMQR_VERSION_DATA.get(ver_idx).ok_or("invalid version index")?;
    let ecc_info = info.ecc.get(usize::from(ecc_level)).ok_or("missing ecc level")?;
    let ns = ecc_info.ns;
    let ecc_per_block = (ecc_info.bs - ecc_info.dw) / ns;
    let payload = "ERASURE-MULTIBLOCK-R17x139-H-VERIFICATION-PAYLOAD";

    let mut cw = encode_rmqr_codewords(ver_idx, ecc_level, payload.as_bytes())
        .ok_or("failed to encode codewords")?;

    // Corrupt block 0 in interleaved positions: E = ecc_per_block - 10 erasures + T = 4 unknown errors.
    // Total errors in block 0 = ecc_per_block - 6 > ecc_per_block / 2, while E + 2T = ecc_per_block - 2 <= ecc_per_block.
    let base = ecc_info.dw / ns;
    let num_e = ecc_per_block - 10;
    let num_t = 4usize;
    let mut global_erasures = Vec::with_capacity(num_e);
    let data_erasures = num_e.min(base);
    let ecc_erasures = num_e.saturating_sub(data_erasures);
    for k in 0..data_erasures {
        global_erasures.push(k * ns);
    }
    for j in 0..ecc_erasures {
        global_erasures.push(ecc_info.dw + j * ns);
    }
    for &idx in &global_erasures {
        if let Some(slot) = cw.get_mut(idx) {
            *slot ^= 0x7E;
        }
    }
    for j in ecc_erasures..(ecc_erasures + num_t) {
        let idx = ecc_info.dw + j * ns;
        if let Some(slot) = cw.get_mut(idx) {
            *slot ^= 0xE7;
        }
    }

    let mut raw = RmqrRawData::new();
    for &b in &cw {
        for s in (0..8).rev() {
            raw.push(((b >> s) & 1) != 0);
        }
    }
    let meta = rrmqr::RmqrMetaData {
        version: rrmqr::RmqrVersion::from_dimensions(info.height, info.width)?,
        ecc_level,
    };

    assert!(
        rmqr_ecc_candidates(&meta, &raw, &[]).is_empty(),
        "error-only RS should fail when block 0 has {} > {} errors",
        num_e + num_t,
        ecc_per_block / 2
    );
    let recovered = rmqr_ecc_candidates(&meta, &raw, &global_erasures);
    assert!(!recovered.is_empty(), "erasure-assisted RS should recover multi-block R17x139 ECC=H");

    Ok(())
}

#[test]
fn test_rmqr_confidence_based_erasure_end_to_end() -> Result<(), Box<dyn Error>> {
    rrmqr::debug::disable_debug();
    let ver_idx = 31usize;
    let ecc_level = 1u8;
    let info = RMQR_VERSION_DATA.get(ver_idx).ok_or("invalid version index")?;
    let ecc_info = info.ecc.get(usize::from(ecc_level)).ok_or("missing ecc level")?;
    let ns = ecc_info.ns;
    let ecc_per_block = (ecc_info.bs - ecc_info.dw) / ns;
    let payload = "END-TO-END-CONFIDENCE-ERASURE-DECODE-TEST-0123456789";

    let mut cw = encode_rmqr_codewords(ver_idx, ecc_level, payload.as_bytes())
        .ok_or("failed to encode codewords")?;

    // Corrupt (ecc_per_block - 4) bytes in block 0 (spanning both its data and ECC bytes):
    // exceeds error-only limit (ecc_per_block / 2) but stays within erasure capacity (ecc_per_block).
    let base = ecc_info.dw / ns;
    let corrupt_count = ecc_per_block - 4;
    let mut corrupted_indices = Vec::with_capacity(corrupt_count);
    for k in 0..base.min(corrupt_count) {
        corrupted_indices.push(k * ns);
    }
    for j in 0..corrupt_count.saturating_sub(base) {
        corrupted_indices.push(ecc_info.dw + j * ns);
    }
    for &idx in &corrupted_indices {
        if let Some(slot) = cw.get_mut(idx) {
            *slot ^= 0xFF;
        }
    }

    // Without confidence metadata (all bits confidence 255), decode_rmqr must fail with DataEcc
    let plain_grid = build_rmqr_grid(ver_idx, ecc_level, &cw).ok_or("failed to build grid")?;
    let mut out_plain = Vec::new();
    assert_eq!(decode_rmqr(&plain_grid, &mut out_plain).err(), Some(DeQRError::DataEcc));

    // With low confidence on the corrupted bytes, decode_rmqr must recover the exact payload
    let conf_grid = build_rmqr_confidence_grid(ver_idx, ecc_level, &cw, &corrupted_indices)
        .ok_or("failed to build confidence grid")?;
    let mut out_conf = Vec::new();
    decode_rmqr(&conf_grid, &mut out_conf)?;
    assert_eq!(out_conf, payload.as_bytes());

    Ok(())
}

#[test]
fn test_rmqr_wolf_jolion_uneven_illumination_and_low_contrast() -> Result<(), Box<dyn Error>> {
    rrmqr::debug::disable_debug();
    let ver_idx = 18usize; // R13x59
    let payload = "WOLF-JOLION-UNEVEN-SHADING-OK";
    let cw = encode_rmqr_codewords(ver_idx, 0, payload.as_bytes())
        .ok_or("failed to encode codewords")?;
    let grid = build_rmqr_grid(ver_idx, 0, &cw).ok_or("failed to build grid")?;
    let clean = render_grid(&grid, 8, 4).ok_or("failed to render grid")?;

    // Apply strong uneven illumination + low-contrast shadow across the symbol:
    // left side dark shadow (black=30, white=95), right side bright glare (black=140, white=245).
    // Global Otsu cannot separate both sides with a single threshold, whereas Wolf-Jolion can.
    let w = clean.width();
    let h = clean.height();
    let mut shaded = GrayImage::new(w, h);
    for y in 0..h {
        let fy = f64::from(y) / f64::from(h.max(1));
        for x in 0..w {
            let fx = f64::from(x) / f64::from(w.max(1));
            let t = (0.8 * fx + 0.2 * fy).clamp(0.0, 1.0);
            let dark_luma = 30.0 + 110.0 * t;
            let light_luma = 95.0 + 150.0 * t;
            let is_white = clean.get_pixel(x, y).0[0] > 128;
            let val = if is_white { light_luma } else { dark_luma };
            #[expect(
                clippy::cast_possible_truncation,
                reason = "shaded luma is clamped to [0, 255]"
            )]
            let byte = val.round().clamp(0.0, 255.0) as u8;
            shaded.put_pixel(x, y, Luma([byte]));
        }
    }

    let cfg = PreparationConfig { use_wolf_jolion: true, wolf_jolion_k: 0.5, ..Default::default() };
    let mut prepared = PreparedImage::prepare_with_config(shaded, cfg);
    let grids = prepared.detect_rmqr_grids();
    let decoded = grids.iter().find_map(|g| g.decode().ok()).map(|(_, s)| s);
    assert_eq!(decoded.as_deref(), Some(payload));

    Ok(())
}

#[test]
fn test_rmqr_alignment_strip_homography_curved_wide_symbol() -> Result<(), Box<dyn Error>> {
    rrmqr::debug::disable_debug();
    let ver_idx = 31usize; // R17x139 (5 alignment pattern pairs)
    let payload = "CURVED-WIDE-R17x139-ALIGNMENT-STRIP-HOMOGRAPHY-TEST";
    let cw = encode_rmqr_codewords(ver_idx, 0, payload.as_bytes())
        .ok_or("failed to encode codewords")?;
    let grid = build_rmqr_grid(ver_idx, 0, &cw).ok_or("failed to build grid")?;
    let mod_px = 8u32;
    let src = render_grid(&grid, mod_px, 4).ok_or("failed to render grid")?;

    // Apply a non-planar sinusoidal bow warp (~2.2 modules vertical bow in the center)
    // that exceeds a single global planar homography's tolerance.
    let bow_px = 2.2 * f64::from(mod_px);
    let pad_y = 40u32;
    let dst_w = src.width();
    let dst_h = src.height() + 2 * pad_y;
    let sw_f = f64::from(src.width().max(1));
    let mut curved = GrayImage::from_pixel(dst_w, dst_h, Luma([255]));

    for y in 0..dst_h {
        for x in 0..dst_w {
            let phase = std::f64::consts::PI * (f64::from(x) / sw_f);
            let sy = f64::from(y) - f64::from(pad_y) - bow_px * phase.sin();
            if sy >= 0.0 && sy < f64::from(src.height()) {
                #[expect(
                    clippy::cast_possible_truncation,
                    reason = "sy is bounds-checked within src height"
                )]
                let sy_u32 = sy as u32;
                curved.put_pixel(x, y, *src.get_pixel(x, sy_u32));
            }
        }
    }

    let mut prepared = PreparedImage::prepare(curved);
    let grids = prepared.detect_rmqr_grids();
    let decoded = grids.iter().find_map(|g| g.decode().ok()).map(|(_, s)| s);
    assert_eq!(decoded.as_deref(), Some(payload));

    Ok(())
}

#[test]
fn test_rmqr_camera_fixture_no_phantoms_and_rotations() -> Result<(), Box<dyn Error>> {
    rrmqr::debug::disable_debug();
    let img =
        image::load_from_memory(include_bytes!("data/rmqr_v32_H_corrupt_and_working_camera.jpg"))?
            .to_luma8();
    let expected = "VER32 1auEEzhZS2adfrn3mxEdAdApUaYwVoLU8TaY7d65yhDK96RYyah4mHbUCIdw5V726MSKO";

    // Default Otsu across key rotations including formerly phantom-prone (40°, 70°) and 140°
    for deg in [0.0f64, 40.0, 70.0, 140.0, 250.0] {
        let rotated = if deg == 0.0 { img.clone() } else { rotate_gray_padded(&img, deg, 255) };
        let mut prepared = PreparedImage::prepare(rotated);
        let grids = prepared.detect_rmqr_grids();
        assert_eq!(grids.len(), 2, "expected exactly 2 grids (zero phantoms) with Otsu at {deg}°");
        for (idx, g) in grids.iter().enumerate() {
            let (meta, content) = g.decode()?;
            assert_eq!(meta.version.height, 17);
            assert_eq!(meta.version.width, 139);
            assert_eq!(content, expected, "Otsu decode mismatch for grid #{idx} at {deg}°");
        }
    }

    // Wolf-Jolion binarizer on camera fixture (0° and 140°)
    for deg in [0.0f64, 140.0] {
        let rotated = if deg == 0.0 { img.clone() } else { rotate_gray_padded(&img, deg, 255) };
        let cfg =
            PreparationConfig { use_wolf_jolion: true, wolf_jolion_k: 0.5, ..Default::default() };
        let mut prepared = PreparedImage::prepare_with_config(rotated, cfg);
        let grids = prepared.detect_rmqr_grids();
        assert_eq!(
            grids.len(),
            2,
            "expected exactly 2 grids (zero phantoms) with Wolf-Jolion at {deg}°"
        );
        for (idx, g) in grids.iter().enumerate() {
            let (meta, content) = g.decode()?;
            assert_eq!(meta.version.height, 17);
            assert_eq!(meta.version.width, 139);
            assert_eq!(content, expected, "Wolf-Jolion decode mismatch for grid #{idx} at {deg}°");
        }
    }

    Ok(())
}
