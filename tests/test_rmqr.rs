use std::error::Error;

use g2p::{GaloisField, g2p};
use image::{GrayImage, Luma, imageops};
use rrmqr::{
    PreparedImage,
    rmqr_decode::{RectBitGrid, RmqrRawData, decode_rmqr},
    rmqr_ecc::rmqr_ecc_candidates,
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
