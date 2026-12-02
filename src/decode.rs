use std::{io::Write, mem};

use g2p::{GaloisField, g2p};

use crate::{
    BitGrid, DeQRError, DeQRResult,
    version_db::{RSParameters, VERSION_DATA_BASE},
};

g2p!(GF16, 4, modulus: 0b1_0011);
g2p!(GF256, 8, modulus: 0b1_0001_1101);

pub const MAX_PAYLOAD_SIZE: usize = 8896;

/// Version of a QR Code which determines its size
#[derive(Debug, Clone, Copy, Eq, PartialEq)]
pub struct Version(pub usize);

impl Version {
    /// Given the grid size, determine the likely grid size
    pub fn from_size(b: usize) -> DeQRResult<Self> {
        let computed_version = b.saturating_sub(17) / 4;

        if computed_version > 0 && computed_version <= 40 {
            Ok(Version(computed_version))
        } else {
            Err(DeQRError::InvalidVersion)
        }
    }

    /// Return the size of a grid of the given version
    pub fn to_size(&self) -> usize {
        self.0 * 4 + 17
    }
}

/// MetaData for a QR grid
///
/// Stores information about the size/version of given grid. Also contains
/// information about the error correction level and bit mask used.
#[derive(Debug, Clone, Copy)]
pub struct MetaData {
    /// The version/size of the grid
    pub version: Version,
    /// the error correction leven, between 0 and 3
    pub ecc_level: u16,
    /// The mask that was used, value between 0 and 7
    pub mask: u16,
}

/// The bit stream contained in the QR Code
#[derive(Clone)]
pub struct RawData {
    /// The bits of the QR Code
    pub data: [u8; MAX_PAYLOAD_SIZE],
    /// Length of the bit stream in bits.
    pub len: usize,
}

impl RawData {
    /// Push a new bit into the bit stream
    pub fn push(&mut self, bit: bool) {
        assert!((self.len >> 3) < MAX_PAYLOAD_SIZE);
        let bitpos = self.len & 7;
        let bytepos = self.len >> 3;

        if bit && let Some(slot) = self.data.get_mut(bytepos) {
            *slot |= 0x80_u8 >> bitpos;
        }
        self.len += 1;
    }
}

#[derive(Clone)]
pub struct CorrectedDataStream {
    data: [u8; MAX_PAYLOAD_SIZE],
    ptr: usize,
    bit_len: usize,
}

impl CorrectedDataStream {
    pub fn bits_remaining(&self) -> usize {
        assert!(self.bit_len >= self.ptr);
        self.bit_len - self.ptr
    }

    pub fn take_bits(&mut self, nbits: usize) -> usize {
        let mut ret = 0;
        let max_len = ::std::cmp::min(self.bits_remaining(), nbits);
        assert!(max_len <= mem::size_of::<usize>() * 8);
        for _ in 0..max_len {
            let Some(&b) = self.data.get(self.ptr >> 3) else {
                break;
            };
            let bitpos = self.ptr & 7;
            ret <<= 1;
            if 0 != (b << bitpos) & 0x80 {
                ret |= 1
            }
            self.ptr += 1;
        }

        ret
    }
}

/// Given a grid try to decode and write it to the output writer
///
/// This tries to read the bit patterns from a [Grid](trait.Grid.html), correct
/// errors and/or missing bits and write the result to the output. If successful
/// also returns [MetaData](struct.MetaData.html) of the read grid.
pub fn decode<W>(code: &dyn BitGrid, writer: W) -> DeQRResult<MetaData>
where
    W: Write,
{
    crate::debug_log!("=== Starting QR decode ===");
    crate::debug_log!("Grid size: {}x{}", code.size(), code.size());

    // Output the grid for visualization
    crate::debug::log_grid_ascii(code, None);
    crate::debug::log_grid_binary(code);

    fn _decode(c: &dyn BitGrid, is_mirrored: bool) -> DeQRResult<(MetaData, CorrectedDataStream)> {
        crate::debug_log!("Attempting decode (mirrored={})", is_mirrored);
        let (meta, raw) = get_raw(c, true)?;
        crate::debug::log_metadata(&meta);
        crate::debug::log_raw_data(&raw.data, raw.len);
        let stream = codestream_ecc(&meta, raw)?;
        Ok((meta, stream))
    }

    let (meta, stream, was_mirrored) = match _decode(code, false) {
        Ok((meta, stream)) => {
            crate::debug_log!("Normal orientation decode SUCCEEDED");
            crate::debug::log_decode_result(true, false, None);
            (meta, stream, false)
        }
        Err(original) => {
            crate::debug_log!("Normal orientation decode FAILED: {:?}", original);
            crate::debug_log!("Trying mirrored orientation...");
            match _decode(&crate::MirroredGrid(code), true) {
                Ok((meta, stream)) => {
                    crate::debug_log!("MIRRORED orientation decode SUCCEEDED");
                    crate::debug::log_decode_result(true, true, None);
                    (meta, stream, true)
                }
                Err(mirror_err) => {
                    crate::debug_log!("MIRRORED orientation decode also FAILED: {:?}", mirror_err);
                    crate::debug::log_decode_result(false, false, Some(&format!("{:?}", original)));
                    return Err(original);
                }
            }
        }
    };

    if was_mirrored {
        crate::debug_log!("NOTE: Final decode used MIRRORED grid");
    }

    decode_payload(&meta, stream, writer)?;
    Ok(meta)
}

/// Return extracted metadata and the raw, uncorrected bit stream.
///
/// Optionally, you can keep the stream masked, so the data appears as it was in the image.
pub fn get_raw(code: &dyn BitGrid, remove_masked: bool) -> DeQRResult<(MetaData, RawData)> {
    let meta = read_format(code)?;
    let raw = read_data(code, &meta, remove_masked);
    Ok((meta, raw))
}

fn decode_payload<W>(meta: &MetaData, mut ds: CorrectedDataStream, mut writer: W) -> DeQRResult<()>
where
    W: Write,
{
    crate::debug_log!("=== Decoding payload ===");
    crate::debug_log!("Bits remaining: {}", ds.bits_remaining());

    while ds.bits_remaining() >= 4 {
        let ty = ds.take_bits(4);
        let mode_name = match ty {
            0 => "Terminator",
            1 => "Numeric",
            2 => "Alphanumeric",
            4 => "Byte",
            7 => "ECI",
            8 => "Kanji",
            _ => "Unknown",
        };
        crate::debug_log!(
            "Mode indicator: {} ({}), bits remaining: {}",
            ty,
            mode_name,
            ds.bits_remaining()
        );

        match ty {
            0 => {
                crate::debug_log!("Reached terminator, stopping decode");
                break;
            }
            1 => decode_numeric(meta, &mut ds, &mut writer),
            2 => decode_alpha(meta, &mut ds, &mut writer),
            4 => decode_byte(meta, &mut ds, &mut writer),
            8 => decode_kanji(meta, &mut ds, &mut writer),
            7 => decode_eci(meta, &mut ds, &mut writer),
            _ => {
                crate::debug_log!("ERROR: Unknown data type {}", ty);
                Err(DeQRError::UnknownDataType)?
            }
        }?;
    }
    crate::debug_log!("Payload decode complete");
    Ok(())
}

fn decode_eci<W>(_meta: &MetaData, ds: &mut CorrectedDataStream, mut _writer: W) -> DeQRResult<()>
where
    W: Write,
{
    if ds.bits_remaining() < 8 {
        Err(DeQRError::DataUnderflow)?
    }

    let mut _eci = ds.take_bits(8);
    if _eci & 0xc0 == 0x80 {
        if ds.bits_remaining() < 8 {
            Err(DeQRError::DataUnderflow)?
        }
        _eci = (_eci << 8) | ds.take_bits(8)
    } else if _eci & 0xe0 == 0xc0 {
        if ds.bits_remaining() < 16 {
            Err(DeQRError::DataUnderflow)?
        }

        _eci = (_eci << 16) | ds.take_bits(16)
    }
    Ok(())
}

fn decode_kanji<W>(meta: &MetaData, ds: &mut CorrectedDataStream, mut writer: W) -> DeQRResult<()>
where
    W: Write,
{
    let nbits = match meta.version {
        Version(0..=9) => 8,
        Version(10..=26) => 10,
        _ => 12,
    };

    let count = ds.take_bits(nbits);
    if ds.bits_remaining() < count * 13 {
        Err(DeQRError::DataUnderflow)?
    }

    for _ in 0..count {
        let d = ds.take_bits(13);
        let ms_b = d / 0xc0;
        let ls_b = d % 0xc0;
        let intermediate = (ms_b << 8) | ls_b;
        let sjw_val = if intermediate + 0x8140 <= 0x9ffc {
            /* bytes are in the range 0x8140 to 0x9FFC */
            intermediate + 0x8140
        } else {
            intermediate + 0xc140
        };
        let sjw = u16::try_from(sjw_val).map_err(|_| DeQRError::DataOverflow)?;
        writer.write_all(&sjw.to_be_bytes()).map_err(|_| DeQRError::IoError)?;
    }
    Ok(())
}

fn decode_byte<W>(meta: &MetaData, ds: &mut CorrectedDataStream, mut writer: W) -> DeQRResult<()>
where
    W: Write,
{
    let nbits = match meta.version {
        Version(0..=9) => 8,
        _ => 16,
    };

    let count = ds.take_bits(nbits);
    if ds.bits_remaining() < count * 8 {
        Err(DeQRError::DataUnderflow)?;
    }

    for _ in 0..count {
        let byte = u8::try_from(ds.take_bits(8)).map_err(|_| DeQRError::DataOverflow)?;
        writer.write_all(&[byte]).map_err(|_| DeQRError::IoError)?;
    }
    Ok(())
}

fn decode_alpha<W>(meta: &MetaData, ds: &mut CorrectedDataStream, mut writer: W) -> DeQRResult<()>
where
    W: Write,
{
    let nbits = match meta.version {
        Version(0..=9) => 9,
        Version(10..=26) => 11,
        _ => 13,
    };
    let mut count = ds.take_bits(nbits);
    let mut buf = [0; 2];

    while count >= 2 {
        alpha_tuple(&mut buf, ds, 11, 2)?;
        writer.write_all(&buf[..]).map_err(|_| DeQRError::IoError)?;
        count -= 2;
    }

    if count == 1 {
        alpha_tuple(&mut buf, ds, 6, 1)?;
        writer.write_all(&buf[..1]).map_err(|_| DeQRError::IoError)?;
    }

    Ok(())
}

fn alpha_tuple(
    buf: &mut [u8; 2],
    ds: &mut CorrectedDataStream,
    nbits: usize,
    digits: usize,
) -> DeQRResult<()> {
    if ds.bits_remaining() < nbits {
        Err(DeQRError::DataUnderflow)
    } else {
        let mut tuple = ds.take_bits(nbits);
        const ALPHA_MAP: &[u8; 46] = b"0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ $%*+-./:\x00";
        for slot in buf.iter_mut().take(digits).rev() {
            if let Some(&ch) = ALPHA_MAP.get(tuple % 45) {
                *slot = ch;
            }
            tuple /= 45;
        }
        Ok(())
    }
}

fn decode_numeric<W>(meta: &MetaData, ds: &mut CorrectedDataStream, mut writer: W) -> DeQRResult<()>
where
    W: Write,
{
    let nbits = match meta.version {
        Version(0..=9) => 10,
        Version(10..=26) => 12,
        _ => 14,
    };

    let mut count = ds.take_bits(nbits);
    let mut buf = [0; 3];
    while count >= 3 {
        numeric_tuple(&mut buf, ds, 10, 3)?;
        writer.write_all(&buf[..]).map_err(|_| DeQRError::IoError)?;
        count -= 3;
    }

    if count == 2 {
        numeric_tuple(&mut buf, ds, 7, 2)?;
        writer.write_all(&buf[..2]).map_err(|_| DeQRError::IoError)?;
        count -= 2;
    }
    if count == 1 {
        numeric_tuple(&mut buf, ds, 4, 1)?;
        writer.write_all(&buf[..1]).map_err(|_| DeQRError::IoError)?;
    }

    Ok(())
}

fn numeric_tuple(
    buf: &mut [u8; 3],
    ds: &mut CorrectedDataStream,
    nbits: usize,
    digits: usize,
) -> DeQRResult<()> {
    if ds.bits_remaining() < nbits {
        Err(DeQRError::DataUnderflow)
    } else {
        let mut tuple = ds.take_bits(nbits);
        for slot in buf.iter_mut().take(digits).rev() {
            let digit = u8::try_from(tuple % 10).unwrap_or(0);
            *slot = digit + b'0';
            tuple /= 10;
        }
        Ok(())
    }
}

fn codestream_ecc(meta: &MetaData, ds: RawData) -> DeQRResult<CorrectedDataStream> {
    crate::debug_log!("=== ECC Processing ===");

    let mut out = CorrectedDataStream { data: [0; MAX_PAYLOAD_SIZE], ptr: 0, bit_len: 0 };

    let ver = VERSION_DATA_BASE.get(meta.version.0).ok_or(DeQRError::InvalidVersion)?;
    let sb_ecc = ver.ecc.get(meta.ecc_level as usize).ok_or(DeQRError::FormatEcc)?;
    let lb_ecc = RSParameters { bs: sb_ecc.bs + 1, dw: sb_ecc.dw + 1, ns: sb_ecc.ns };

    let lb_count = (ver.data_bytes - sb_ecc.bs * sb_ecc.ns) / (sb_ecc.bs + 1);
    let bc = lb_count + sb_ecc.ns;
    let ecc_offset = sb_ecc.dw * bc + lb_count;

    crate::debug_log!("ECC Configuration:");
    crate::debug_log!("  Version: {}", meta.version.0);
    crate::debug_log!("  ECC level: {}", meta.ecc_level);
    crate::debug_log!("  Total data bytes: {}", ver.data_bytes);
    crate::debug_log!("  Small block: bs={}, dw={}, ns={}", sb_ecc.bs, sb_ecc.dw, sb_ecc.ns);
    crate::debug_log!("  Large block: bs={}, dw={}, ns={}", lb_ecc.bs, lb_ecc.dw, lb_count);
    crate::debug_log!("  Total blocks (bc): {}", bc);
    crate::debug_log!("  ECC offset: {}", ecc_offset);

    let mut dst_offset = 0;
    let mut blocks_with_errors = 0;

    for i in 0..bc {
        let ecc = if i < sb_ecc.ns { sb_ecc } else { &lb_ecc };
        let dst =
            out.data.get_mut(dst_offset..(dst_offset + ecc.bs)).ok_or(DeQRError::DataOverflow)?;
        let (data_part, ec_part) = dst.split_at_mut(ecc.dw);
        for (j, slot) in data_part.iter_mut().enumerate() {
            *slot = *ds.data.get(j * bc + i).ok_or(DeQRError::DataUnderflow)?;
        }
        for (j, slot) in ec_part.iter_mut().enumerate() {
            *slot = *ds.data.get(ecc_offset + j * bc + i).ok_or(DeQRError::DataUnderflow)?;
        }

        let block_had_errors = correct_block(dst, ecc, i)?;
        if block_had_errors {
            blocks_with_errors += 1;
        }

        dst_offset += ecc.dw;
    }

    out.bit_len = dst_offset * 8;

    crate::debug_log!("ECC Processing complete:");
    crate::debug_log!("  Output bit length: {}", out.bit_len);
    crate::debug_log!("  Blocks with corrected errors: {}", blocks_with_errors);

    Ok(out)
}

fn correct_block(block: &mut [u8], ecc: &RSParameters, block_idx: usize) -> DeQRResult<bool> {
    assert!(ecc.bs > ecc.dw);

    let npar = ecc.bs - ecc.dw;
    let mut sigma_deriv = [GF256::ZERO; 64];

    // Calculate syndromes. If all 0 there is nothing to do.
    let block_slice = block.get(..ecc.bs).ok_or(DeQRError::DataEcc)?;
    let s = match block_syndromes(block_slice, npar) {
        Ok(_) => {
            crate::debug::log_ecc_correction(block_idx, ecc.bs, false, true);
            return Ok(false);
        }
        Err(s) => {
            crate::debug_log!("Block {}: syndromes non-zero, attempting correction", block_idx);
            s
        }
    };

    let sigma = berlekamp_massey(&s, npar);
    /* Compute derivative of sigma */
    for (dst_slot, &src_val) in
        sigma_deriv.iter_mut().step_by(2).zip(sigma.iter().skip(1).step_by(2))
    {
        *dst_slot = src_val;
    }

    /* Compute error evaluator polynomial */
    let omega = eloc_poly(&s, &sigma, npar - 1);

    /* Find error locations and magnitudes */
    let mut corrections = 0;
    for i in 0..ecc.bs {
        let xinv = GF256::GENERATOR.pow(255 - i);
        if poly_eval(&sigma, xinv) == GF256::ZERO {
            let sd_x = poly_eval(&sigma_deriv, xinv);
            let omega_x = poly_eval(&omega, xinv);
            if sd_x == GF256::ZERO {
                crate::debug_log!("Block {}: ECC correction FAILED - sd_x is zero", block_idx);
                crate::debug::log_ecc_correction(block_idx, ecc.bs, true, false);
                return Err(DeQRError::DataEcc);
            }
            let error = omega_x / sd_x;
            if let Some(slot) = block.get_mut(ecc.bs - i - 1) {
                *slot = (GF256(*slot) + error).0;
            }
            corrections += 1;
        }
    }

    crate::debug_log!("Block {}: corrected {} byte(s)", block_idx, corrections);

    let block_slice = block.get(..ecc.bs).ok_or(DeQRError::DataEcc)?;
    match block_syndromes(block_slice, npar) {
        Ok(_) => {
            crate::debug::log_ecc_correction(block_idx, ecc.bs, true, true);
            Ok(true)
        }
        Err(_) => {
            crate::debug_log!("Block {}: ECC verification FAILED after correction", block_idx);
            crate::debug::log_ecc_correction(block_idx, ecc.bs, true, false);
            Err(DeQRError::DataEcc)
        }
    }
}
/* ***********************************************************************
 * Code stream error correction
 *
 * Generator polynomial for GF(2^8) is x^8 + x^4 + x^3 + x^2 + 1
 */
fn block_syndromes(block: &[u8], npar: usize) -> Result<[GF256; 64], [GF256; 64]> {
    let mut nonzero: bool = false;
    let mut s = [GF256::ZERO; 64];

    for (i, si) in s.iter_mut().take(npar).enumerate() {
        let mut acc = GF256::ZERO;
        for (j, &byte) in block.iter().rev().enumerate() {
            let c = GF256(byte);
            acc += c * GF256::GENERATOR.pow(i * j);
        }
        *si = acc;
        if acc != GF256::ZERO {
            nonzero = true;
        }
    }
    if nonzero { Err(s) } else { Ok(s) }
}

fn poly_eval<G>(s: &[G; 64], x: G) -> G
where
    G: GaloisField,
{
    let mut sum = G::ZERO;
    let mut x_pow = G::ONE;

    for &coeff in s {
        sum += coeff * x_pow;
        x_pow *= x;
    }
    sum
}

fn eloc_poly(s: &[GF256; 64], sigma: &[GF256; 64], npar: usize) -> [GF256; 64] {
    let mut omega = [GF256::ZERO; 64];
    for (i, &a) in sigma.iter().take(npar).enumerate() {
        for (dst, &b) in omega.iter_mut().skip(i).zip(s.iter().skip(1)).take(npar - i) {
            *dst += a * b;
        }
    }
    omega
}
/* ***********************************************************************
 * Berlekamp-Massey algorithm for finding error locator polynomials.
 */
fn berlekamp_massey<G>(s: &[G; 64], n: usize) -> [G; 64]
where
    G: GaloisField,
{
    let mut ts: [G; 64] = [G::ZERO; 64];
    let mut cs: [G; 64] = [G::ZERO; 64];
    let mut bs: [G; 64] = [G::ZERO; 64];
    let mut l: usize = 0;
    let mut m: usize = 1;
    let mut b = G::ONE;
    bs[0] = G::ONE;
    cs[0] = G::ONE;

    for (n, &sn) in s.iter().take(n).enumerate() {
        let mut d = sn;

        // Calculate in GF(p):
        // d = s[n] + \Sum_{i=1}^{l} c[i] * s[n - i]
        if let Some(s_prefix) = s.get(..n) {
            for (&ci, &sni) in cs.iter().skip(1).take(l).zip(s_prefix.iter().rev()) {
                d += ci * sni;
            }
        }
        // Pre-calculate d * b^-1 in GF(p)
        let mult = d / b;

        if d == G::ZERO {
            m += 1
        } else if l * 2 <= n {
            ts.copy_from_slice(&cs);
            poly_add(&mut cs, &bs, mult, m);
            bs.copy_from_slice(&ts);
            l = n + 1 - l;
            b = d;
            m = 1
        } else {
            poly_add(&mut cs, &bs, mult, m);
            m += 1
        }
    }
    cs
}
/* ***********************************************************************
 * Polynomial operations
 */
fn poly_add<G>(dst: &mut [G; 64], src: &[G; 64], c: G, shift: usize)
where
    G: GaloisField,
{
    if c == G::ZERO {
        return;
    }

    for (d, &v) in dst.iter_mut().skip(shift).zip(src.iter()) {
        *d += v * c;
    }
}

/// Reads the code in the "zigzag" pattern, optionally removing the mask
fn read_data(code: &dyn BitGrid, meta: &MetaData, remove_mask: bool) -> RawData {
    let mut ds = RawData { data: [0; MAX_PAYLOAD_SIZE], len: 0 };

    let mut y = code.size() - 1;
    let mut x = code.size() - 1;
    let mut neg_dir = true;

    while x > 0 {
        if x == 6 {
            x -= 1;
        }
        if !reserved_cell(meta.version, y, x) {
            ds.push(read_bit(code, meta, y, x, remove_mask));
        }
        if !reserved_cell(meta.version, y, x - 1) {
            ds.push(read_bit(code, meta, y, x - 1, remove_mask));
        }

        let (new_y, new_neg_dir) = match (y, neg_dir) {
            (0, true) => {
                x = x.saturating_sub(2);
                (0, false)
            }
            (y, false) if y == code.size() - 1 => {
                x = x.saturating_sub(2);
                (code.size() - 1, true)
            }
            (y, true) => (y - 1, true),
            (y, false) => (y + 1, false),
        };

        y = new_y;
        neg_dir = new_neg_dir;
    }

    ds
}

// The read_bit() function can optionally consider the mask.
// This allows bits to be read as they appear "physically" in the QR code or with the mask removed, reflecting the actual code.
fn read_bit(code: &dyn BitGrid, meta: &MetaData, y: usize, x: usize, remove_mask: bool) -> bool {
    let mut v = code.bit(y, x) as u8;
    if remove_mask && mask_bit(meta.mask, y, x) {
        v ^= 1
    }

    v != 0
}

fn mask_bit(mask: u16, y: usize, x: usize) -> bool {
    match mask {
        0 => (y + x).is_multiple_of(2),
        1 => y.is_multiple_of(2),
        2 => x.is_multiple_of(3),
        3 => (y + x).is_multiple_of(3),
        4 => ((y / 2) + (x / 3)).is_multiple_of(2),
        5 => 0 == ((y * x) % 2 + (y * x) % 3),
        6 => ((y * x) % 2 + (y * x) % 3).is_multiple_of(2),
        7 => ((y * x) % 3 + (y + x) % 2).is_multiple_of(2),
        _ => false,
    }
}

fn reserved_cell(version: Version, i: usize, j: usize) -> bool {
    let Some(ver) = VERSION_DATA_BASE.get(version.0) else {
        return true;
    };
    let size = version.0 * 4 + 17;

    /* Finder + format: top left */
    if i < 9 && j < 9 {
        return true;
    }

    /* Finder + format: bottom left */
    if i + 8 >= size && j < 9 {
        return true;
    }

    /* Finder + format: top right */
    if i < 9 && j + 8 >= size {
        return true;
    }

    /* Exclude timing patterns */
    if i == 6 || j == 6 {
        return true;
    }

    /* Exclude version info, if it exists. Version info sits adjacent to
     * the top-right and bottom-left finders in three rows, bounded by
     * the timing pattern.
     */
    if version.0 >= 7 {
        #[allow(clippy::if_same_then_else)]
        if i < 6 && j + 11 >= size {
            return true;
        } else if i + 11 >= size && j < 6 {
            return true;
        }
    }

    /* Exclude alignment patterns */
    let mut ai = None;
    let mut aj = None;

    let mut len = 0;
    for (a, &pattern) in ver.apat.iter().take_while(|&&x| x != 0).enumerate() {
        len = a;
        if pattern.abs_diff(i) < 3 {
            ai = Some(a)
        }
        if pattern.abs_diff(j) < 3 {
            aj = Some(a)
        }
    }

    match (ai, aj) {
        (Some(x), Some(y)) if x == len && y == len => true,
        (Some(x), Some(_)) if 0 < x && x < len => true,
        (Some(_), Some(x)) if 0 < x && x < len => true,
        _ => false,
    }
}

fn correct_format(mut word: u16) -> DeQRResult<u16> {
    /* Evaluate U (received codeword) at each of alpha_1 .. alpha_6
     * to get S_1 .. S_6 (but we index them from 0).
     */
    if let Err(s) = format_syndromes(word) {
        let sigma = berlekamp_massey(&s, 6);

        /* Now, find the roots of the polynomial */
        for i in 0..15 {
            if poly_eval(&sigma, GF16::GENERATOR.pow(15 - i)) == GF16::ZERO {
                word ^= 1 << i;
            }
        }

        // Double CHECK syndromes
        format_syndromes(word).map_err(|_| DeQRError::FormatEcc)?;
    }
    Ok(word)
}

fn read_format(code: &dyn BitGrid) -> DeQRResult<MetaData> {
    crate::debug_log!("=== Reading format information ===");

    let mut format = 0;

    // Try first location
    const XS: [usize; 15] = [8, 8, 8, 8, 8, 8, 8, 8, 7, 5, 4, 3, 2, 1, 0];
    const YS: [usize; 15] = [0, 1, 2, 3, 4, 5, 7, 8, 8, 8, 8, 8, 8, 8, 8];

    crate::debug_log!("Reading format bits from primary location:");
    let mut format_bits_str = String::new();
    for (&y, &x) in YS.iter().zip(XS.iter()).rev() {
        let bit = code.bit(y, x);
        format = (format << 1) | u16::from(bit);
        if crate::debug::is_debug_enabled() {
            format_bits_str.push(if bit { '1' } else { '0' });
        }
    }
    crate::debug_log!("  Raw format bits: {} (0x{:04X})", format_bits_str, format);

    let _format_before_xor = format;
    format ^= 0x5412;
    crate::debug_log!("  After XOR with 0x5412: 0x{:04X}", format);

    crate::debug::log_format_info(format, Ok(0), "primary location (before correction)");

    // Check format, try other location if needed
    let verified_format = correct_format(format).or_else(|_e| {
        crate::debug_log!("Primary format location correction failed, trying secondary...");

        let mut format = 0;
        for i in 0..7 {
            format = (format << 1) | code.bit(code.size() - 1 - i, 8) as u16;
        }
        for i in 0..8 {
            format = (format << 1) | code.bit(8, code.size() - 8 + i) as u16;
        }
        crate::debug_log!("  Secondary location raw: 0x{:04X}", format);
        format ^= 0x5412;
        crate::debug_log!("  Secondary after XOR: 0x{:04X}", format);

        correct_format(format)
    });

    match &verified_format {
        Ok(vf) => {
            crate::debug_log!("Format verification SUCCEEDED");
            crate::debug::log_format_info(*vf, Ok(*vf), "verified");
        }
        Err(e) => {
            crate::debug_log!("Format verification FAILED: {:?}", e);
            crate::debug::log_format_info(format, Err("correction failed"), "failed");
        }
    }

    let verified_format = verified_format?;

    let fdata = verified_format >> 10;
    let ecc_level = fdata >> 3;
    let mask = fdata & 7;
    let version = Version::from_size(code.size())?;

    crate::debug_log!("Parsed format data:");
    crate::debug_log!("  fdata: 0b{:05b}", fdata);
    crate::debug_log!("  ECC level: {}", ecc_level);
    crate::debug_log!("  Mask: {}", mask);
    crate::debug_log!("  Version (from size {}): {}", code.size(), version.0);

    Ok(MetaData { version, ecc_level, mask })
}
/* ***********************************************************************
 * Format value error correction
 *
 * Generator polynomial for GF(2^4) is x^4 + x + 1
 */
fn format_syndromes(u: u16) -> Result<[GF16; 64], [GF16; 64]> {
    let mut result = [GF16(0); 64];
    let mut nonzero = false;

    for (i, slot) in result.iter_mut().take(6).enumerate() {
        for j in 0..15 {
            if u & (1 << j) != 0 {
                *slot += GF16::GENERATOR.pow((i + 1) * j);
            }
        }
        if slot.0 != 0 {
            nonzero = true;
        }
    }

    if nonzero { Err(result) } else { Ok(result) }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn assert_mask(mask: u16, test: &[[u8; 7]; 7]) {
        for (y, row) in test.iter().enumerate() {
            for (x, &expected) in row.iter().enumerate() {
                assert_eq!(expected != 0, mask_bit(mask, y, x));
            }
        }
    }

    #[test]
    fn test_mask_0() {
        let test = [
            [1, 0, 1, 0, 1, 0, 1],
            [0, 1, 0, 1, 0, 1, 0],
            [1, 0, 1, 0, 1, 0, 1],
            [0, 1, 0, 1, 0, 1, 0],
            [1, 0, 1, 0, 1, 0, 1],
            [0, 1, 0, 1, 0, 1, 0],
            [1, 0, 1, 0, 1, 0, 1],
        ];
        assert_mask(0, &test);
    }

    #[test]
    fn test_mask_1() {
        let test = [
            [1, 1, 1, 1, 1, 1, 1],
            [0, 0, 0, 0, 0, 0, 0],
            [1, 1, 1, 1, 1, 1, 1],
            [0, 0, 0, 0, 0, 0, 0],
            [1, 1, 1, 1, 1, 1, 1],
            [0, 0, 0, 0, 0, 0, 0],
            [1, 1, 1, 1, 1, 1, 1],
        ];
        assert_mask(1, &test);
    }

    #[test]
    fn test_mask_2() {
        let test = [
            [1, 0, 0, 1, 0, 0, 1],
            [1, 0, 0, 1, 0, 0, 1],
            [1, 0, 0, 1, 0, 0, 1],
            [1, 0, 0, 1, 0, 0, 1],
            [1, 0, 0, 1, 0, 0, 1],
            [1, 0, 0, 1, 0, 0, 1],
            [1, 0, 0, 1, 0, 0, 1],
        ];
        assert_mask(2, &test);
    }

    #[test]
    fn test_mask_3() {
        let test = [
            [1, 0, 0, 1, 0, 0, 1],
            [0, 0, 1, 0, 0, 1, 0],
            [0, 1, 0, 0, 1, 0, 0],
            [1, 0, 0, 1, 0, 0, 1],
            [0, 0, 1, 0, 0, 1, 0],
            [0, 1, 0, 0, 1, 0, 0],
            [1, 0, 0, 1, 0, 0, 1],
        ];
        assert_mask(3, &test);
    }

    #[test]
    fn test_mask_4() {
        let test = [
            [1, 1, 1, 0, 0, 0, 1],
            [1, 1, 1, 0, 0, 0, 1],
            [0, 0, 0, 1, 1, 1, 0],
            [0, 0, 0, 1, 1, 1, 0],
            [1, 1, 1, 0, 0, 0, 1],
            [1, 1, 1, 0, 0, 0, 1],
            [0, 0, 0, 1, 1, 1, 0],
        ];
        assert_mask(4, &test);
    }

    #[test]
    fn test_mask_5() {
        let test = [
            [1, 1, 1, 1, 1, 1, 1],
            [1, 0, 0, 0, 0, 0, 1],
            [1, 0, 0, 1, 0, 0, 1],
            [1, 0, 1, 0, 1, 0, 1],
            [1, 0, 0, 1, 0, 0, 1],
            [1, 0, 0, 0, 0, 0, 1],
            [1, 1, 1, 1, 1, 1, 1],
        ];
        assert_mask(5, &test);
    }

    #[test]
    fn test_mask_6() {
        let test = [
            [1, 1, 1, 1, 1, 1, 1],
            [1, 1, 1, 0, 0, 0, 1],
            [1, 1, 0, 1, 1, 0, 1],
            [1, 0, 1, 0, 1, 0, 1],
            [1, 0, 1, 1, 0, 1, 1],
            [1, 0, 0, 0, 1, 1, 1],
            [1, 1, 1, 1, 1, 1, 1],
        ];
        assert_mask(6, &test);
    }

    #[test]
    fn test_mask_7() {
        let test = [
            [1, 0, 1, 0, 1, 0, 1],
            [0, 0, 0, 1, 1, 1, 0],
            [1, 0, 0, 0, 1, 1, 1],
            [0, 1, 0, 1, 0, 1, 0],
            [1, 1, 1, 0, 0, 0, 1],
            [0, 1, 1, 1, 0, 0, 0],
            [1, 0, 1, 0, 1, 0, 1],
        ];
        assert_mask(7, &test);
    }
}
