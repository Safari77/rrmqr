/* rmqr_decode.rs */
//! rMQR (Rectangular Micro QR Code) decoding

use std::io::Write;

use crate::{
    DeQRError, DeQRResult, rmqr_ecc,
    rmqr_version_db::{
        RMQR_VERSION_DATA, RmqrCharacterCountBits, RmqrVersionInfo, correct_rmqr_format_pattern,
        extract_format_data, is_rmqr_reserved, rmqr_mask_bit, rmqr_version_from_dimensions,
    },
};

/// Maximum rMQR payload size in bytes
pub const RMQR_MAX_PAYLOAD_SIZE: usize = 256;

// ============================================================================
// CONFIGURABLE DEBUG PARAMETERS
// ============================================================================

const DEBUG_SHOW_BIT_POSITIONS: bool = true;
const DEBUG_BIT_SAMPLE_COUNT: usize = 64;

// ============================================================================
// DATA STRUCTURES
// ============================================================================

/// rMQR version information
// ADDED: PartialEq to allow comparison (==)
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RmqrVersion {
    pub version_indicator: u8,
    pub height: usize,
    pub width: usize,
}

impl RmqrVersion {
    pub fn from_dimensions(height: usize, width: usize) -> DeQRResult<Self> {
        rmqr_version_from_dimensions(height, width)
            .and_then(|idx| RMQR_VERSION_DATA.get(idx))
            .map(|info| RmqrVersion { version_indicator: info.version_indicator, height, width })
            .ok_or(DeQRError::InvalidVersion)
    }

    pub fn info(&self) -> &'static RmqrVersionInfo {
        RMQR_VERSION_DATA.get(usize::from(self.version_indicator)).unwrap_or(&RMQR_VERSION_DATA[0])
    }
}

#[derive(Debug, Clone, Copy)]
pub struct RmqrMetaData {
    pub version: RmqrVersion,
    pub ecc_level: u8,
}

#[derive(Clone)]
pub struct RmqrRawData {
    pub data: [u8; RMQR_MAX_PAYLOAD_SIZE],
    pub len: usize,
}

impl RmqrRawData {
    pub fn new() -> Self {
        RmqrRawData { data: [0; RMQR_MAX_PAYLOAD_SIZE], len: 0 }
    }

    pub fn push(&mut self, bit: bool) {
        assert!((self.len >> 3) < RMQR_MAX_PAYLOAD_SIZE);
        let bitpos = self.len & 7;
        let bytepos = self.len >> 3;
        if bit && let Some(slot) = self.data.get_mut(bytepos) {
            *slot |= 0x80_u8 >> bitpos;
        }
        self.len += 1;
    }
}

impl Default for RmqrRawData {
    fn default() -> Self {
        Self::new()
    }
}

#[derive(Clone)]
pub struct RmqrCorrectedStream {
    pub data: [u8; RMQR_MAX_PAYLOAD_SIZE],
    pub ptr: usize,
    pub bit_len: usize,
}

impl RmqrCorrectedStream {
    pub fn bits_remaining(&self) -> usize {
        self.bit_len.saturating_sub(self.ptr)
    }

    pub fn take_bits(&mut self, nbits: usize) -> usize {
        let mut ret = 0;
        let max_len = self.bits_remaining().min(nbits);
        for _ in 0..max_len {
            let Some(&b) = self.data.get(self.ptr >> 3) else {
                break;
            };
            let bitpos = self.ptr & 7;
            ret <<= 1;
            if 0 != (b << bitpos) & 0x80 {
                ret |= 1;
            }
            self.ptr += 1;
        }
        ret
    }
}

/// Trait for rectangular bit grid access
pub trait RectBitGrid {
    fn width(&self) -> usize;
    fn height(&self) -> usize;
    fn bit(&self, row: usize, col: usize) -> bool;
    fn get_pixel_coords(&self, _row: usize, _col: usize) -> Option<(f64, f64)> {
        None
    }
    /// Confidence score for module `(row, col)` in `0..=255` (`255` = completely certain).
    /// Lower values mark ambiguous or damaged modules for RS erasure-assisted decoding.
    fn bit_confidence(&self, _row: usize, _col: usize) -> u8 {
        255
    }
}

// ============================================================================
// FORMAT READING
// ============================================================================

fn read_format_from_finder<G>(grid: &G) -> u32
where
    G: RectBitGrid,
{
    let mut format = 0u32;
    for y in (1..=3).rev() {
        if 11 < grid.width() && y < grid.height() {
            let bit = grid.bit(y, 11);
            format = (format << 1) | (bit as u32);
        }
    }
    for x in (8..=10).rev() {
        for y in (1..=5).rev() {
            if x < grid.width() && y < grid.height() {
                let bit = grid.bit(y, x);
                format = (format << 1) | (bit as u32);
            }
        }
    }
    format
}

fn read_format_from_sub_finder<G>(grid: &G) -> u32
where
    G: RectBitGrid,
{
    let mut format = 0u32;
    let width = grid.width();
    let height = grid.height();
    if width < 8 || height < 7 {
        return 0;
    }

    let row_top = height - 6;
    format = (format << 1) | (grid.bit(row_top, width - 3) as u32);
    format = (format << 1) | (grid.bit(row_top, width - 4) as u32);
    format = (format << 1) | (grid.bit(row_top, width - 5) as u32);

    for x_off in 6..=8 {
        let col = width - x_off;
        for y_off in 2..=6 {
            let row = height - y_off;
            format = (format << 1) | (grid.bit(row, col) as u32);
        }
    }
    format
}

// ============================================================================
// MAIN DECODE ENTRY POINT
// ============================================================================

pub fn decode_rmqr<W, G>(grid: &G, writer: W) -> DeQRResult<RmqrMetaData>
where
    W: Write,
    G: RectBitGrid,
{
    decode_rmqr_with_index(grid, writer, 0)
}

pub fn decode_rmqr_with_index<W, G>(
    grid: &G,
    mut writer: W,
    grid_index: usize,
) -> DeQRResult<RmqrMetaData>
where
    W: Write,
    G: RectBitGrid,
{
    crate::debug_log!("=== Starting rMQR decode ===");
    let gw = grid.width();
    let gh = grid.height();
    crate::debug_log!("Grid #{}: size {}x{}", grid_index, gw, gh);

    // 1. Read Format Info (Treat as a HINT, not absolute truth)
    let format_hint = read_rmqr_format(grid).ok();

    if let Some(ref fmt) = format_hint {
        crate::debug_log!(
            "[rMQR] Format bits Hint: version={:?}, ecc={}",
            fmt.version.version_indicator,
            if fmt.ecc_level == 0 { "M" } else { "H" }
        );
    }

    // 2. Identify Version from Physical Grid Dimensions
    let physical_version = RmqrVersion::from_dimensions(gh, gw).ok();

    if let Some(ref v) = physical_version {
        crate::debug_log!(
            "[rMQR] Physical grid dimensions implies Version: {:?}",
            v.version_indicator
        );
        // Check for mismatch
        if let Some(ref fmt) = format_hint
            && fmt.version != *v
        {
            crate::debug_log!(
                "[rMQR] WARNING: Mismatch! Grid says v{} but Format bits say v{}. Prioritizing Grid.",
                v.version_indicator,
                fmt.version.version_indicator
            );
        }
    } else {
        crate::debug_log!(
            "[rMQR] Warning: Grid dimensions {}x{} do not match any standard rMQR version.",
            gw,
            gh
        );
    }

    // 3. Build Candidates Queue
    let mut attempts = Vec::new();

    // Default ECC to try first (M=0) if we have absolutely no info
    let hint_ecc = format_hint.as_ref().map(|m| m.ecc_level).unwrap_or(0);

    // PRIORITY 1: Physical Version (Try Hint ECC, then the other)
    if let Some(ver) = physical_version {
        // Attempt 1: Physical version + Hint ECC
        attempts.push((
            RmqrMetaData { version: ver, ecc_level: hint_ecc },
            "Physical/Hint".to_string(),
        ));
        // Attempt 2: Physical version + Swapped ECC
        attempts.push((
            RmqrMetaData { version: ver, ecc_level: 1 - hint_ecc },
            "Physical/Swap".to_string(),
        ));
    }

    // PRIORITY 2: Format Info Version (Only if different from Physical)
    if let Some(fmt) = &format_hint {
        let fmt_ver_already_covered = attempts.iter().any(|(m, _)| m.version == fmt.version);
        if !fmt_ver_already_covered {
            attempts.push((
                RmqrMetaData { version: fmt.version, ecc_level: fmt.ecc_level },
                "Format/Hint".to_string(),
            ));
            attempts.push((
                RmqrMetaData { version: fmt.version, ecc_level: 1 - fmt.ecc_level },
                "Format/Swap".to_string(),
            ));
        }
    }

    if attempts.is_empty() {
        return Err(DeQRError::FormatEcc);
    }

    // 4. Iterate and Decode
    for (idx, (meta, source)) in attempts.into_iter().enumerate() {
        // If the version we are trying to decode doesn't match the grid we found,
        // it is physically impossible for the decode to work. Skip it.
        if meta.version.width != gw || meta.version.height != gh {
            crate::debug_log!(
                "[rMQR] Skipping Attempt #{} [{}]: Version {}x{} does not match Grid {}x{}",
                idx + 1,
                source,
                meta.version.width,
                meta.version.height,
                gw,
                gh
            );
            continue;
        }

        crate::debug_log!(
            "[rMQR] Attempt #{} [{}]: Version={} ({:?}x{:?}), ECC={}",
            idx + 1,
            source,
            meta.version.version_indicator,
            meta.version.width,
            meta.version.height,
            if meta.ecc_level == 0 { "M" } else { "H" }
        );

        // Call read_rmqr_data inside loop to respect the Version in 'meta'
        let (raw, byte_conf) = read_rmqr_data(grid, &meta, grid_index);

        if raw.len == 0 {
            crate::debug_log!("[rMQR] Attempt produced 0 bits. Skipping.");
            continue;
        }

        let try_decode_candidates = |candidates: Vec<(RmqrCorrectedStream, usize)>,
                                     label: &str,
                                     writer: &mut W|
         -> Option<DeQRResult<RmqrMetaData>> {
            for (stream, error_count) in candidates {
                let mut temp_buf = Vec::new();
                match decode_rmqr_payload(&meta, stream, &mut temp_buf) {
                    Ok(_) => {
                        // Reject empty terminator-only payloads produced by erasure-assisted
                        // RS decoding (high false-positive risk when a mislocalized grid lands
                        // on a 000 terminator prefix).
                        if label == "erasure" && temp_buf.is_empty() {
                            crate::debug_log!(
                                "[rMQR] Warning: Ignoring empty payload from erasure RS (errors={}).",
                                error_count
                            );
                            continue;
                        }
                        crate::debug_log!(
                            "[rMQR] SUCCESS: Decoded using {} [{}] (errors={}). Payload valid.",
                            source,
                            label,
                            error_count
                        );
                        if writer.write_all(&temp_buf).is_err() {
                            return Some(Err(DeQRError::IoError));
                        }
                        return Some(Ok(meta));
                    }
                    Err(e) => {
                        crate::debug_log!(
                            "[rMQR] Warning: ECC Valid [{}] (errors={}) but Payload Failed ({:?}).",
                            label,
                            error_count,
                            e
                        );
                    }
                }
            }
            None
        };

        // Pass 1: Standard error-only RS decoding (zero erasure overhead on clean codes).
        let candidates = rmqr_ecc::rmqr_ecc_candidates(&meta, &raw, &[]);
        if candidates.is_empty() {
            crate::debug_log!("[rMQR] No valid ECC solutions for this config.");
        } else if let Some(res) = try_decode_candidates(candidates, "standard", &mut writer) {
            return res;
        }

        // Pass 2: Confidence-ordered progressive erasure-assisted RS decoding.
        if let Some(ecc_params) = meta.version.info().ecc.get(usize::from(meta.ecc_level)) {
            let total_ecc = ecc_params.bs.saturating_sub(ecc_params.dw);
            let max_safe_erasures = total_ecc.saturating_sub(2 * ecc_params.ns.max(1));
            let mut low_conf: Vec<(u8, usize)> = byte_conf
                .iter()
                .enumerate()
                .filter_map(|(byte_idx, &conf)| (conf < 200).then_some((conf, byte_idx)))
                .collect();

            if !low_conf.is_empty() && max_safe_erasures > 0 {
                low_conf.sort_unstable();
                let sorted_indices: Vec<usize> = low_conf.iter().map(|&(_, idx)| idx).collect();
                let limit = sorted_indices.len().min(max_safe_erasures);
                let quarter_cap = (total_ecc / 4).max(1).min(limit);
                let half_cap = (total_ecc / 2).max(1).min(limit);
                let three_quarter_cap = ((total_ecc * 3) / 4).max(1).min(limit);

                let mut prev_n = 0usize;
                for count in [quarter_cap, half_cap, three_quarter_cap, limit] {
                    if count == 0 || count <= prev_n {
                        continue;
                    }
                    prev_n = count;
                    if let Some(erasure_slice) = sorted_indices.get(..count) {
                        crate::debug_log!(
                            "[rMQR] Retrying RS with {} low-confidence erasures",
                            erasure_slice.len()
                        );
                        let erasure_cands =
                            rmqr_ecc::rmqr_ecc_candidates(&meta, &raw, erasure_slice);
                        if let Some(res) =
                            try_decode_candidates(erasure_cands, "erasure", &mut writer)
                        {
                            return res;
                        }
                    }
                }
            }
        }
    }

    crate::debug_log!("[rMQR] Failed to decode on all Version/ECC candidates.");
    Err(DeQRError::DataEcc)
}

fn read_rmqr_format<G>(grid: &G) -> DeQRResult<RmqrMetaData>
where
    G: RectBitGrid,
{
    crate::debug_log!("[rMQR] Reading format information...");
    let width = grid.width();
    let height = grid.height();

    // ATTEMPT 1: Main Finder (Top-Left)
    let format1 = read_format_from_finder(grid);
    crate::debug_log!("[rMQR] Raw bits from finder: 0x{:05X}", format1);

    if let Some(corrected) = correct_rmqr_format_pattern(format1, false) {
        let data_val = extract_format_data(corrected, false);
        if let Ok(meta) = decode_format_bits(data_val, width, height) {
            return Ok(meta);
        }
    }

    // ATTEMPT 2: Sub Finder (Bottom-Right)
    let format2 = read_format_from_sub_finder(grid);
    crate::debug_log!("[rMQR] Raw bits from sub-finder: 0x{:05X}", format2);

    if let Some(corrected) = correct_rmqr_format_pattern(format2, true) {
        let data_val = extract_format_data(corrected, true);
        if let Ok(meta) = decode_format_bits(data_val, width, height) {
            return Ok(meta);
        }
    }

    crate::debug_log!("[rMQR] Format reading failed (or version mismatch)");
    Err(DeQRError::FormatEcc)
}

fn decode_format_bits(data_val: u32, width: usize, height: usize) -> DeQRResult<RmqrMetaData> {
    let ecc_level = ((data_val >> 5) & 1) as u8;
    let version_indicator = (data_val & 0x1F) as u8;

    // Construct version from indicator (trusting bits)
    let info = RMQR_VERSION_DATA.get(usize::from(version_indicator)).ok_or(DeQRError::FormatEcc)?;

    let version = RmqrVersion { version_indicator, width: info.width, height: info.height };

    if info.width != width || info.height != height {
        crate::debug_log!(
            "[rMQR] WARNING: format version {} ({}x{}) mismatches grid ({}x{}). Trusting format.",
            version_indicator,
            info.width,
            info.height,
            width,
            height
        );
    }

    crate::debug_log!(
        "[rMQR] Decoded format: ecc_level={}, version_indicator={}",
        ecc_level,
        version_indicator
    );

    Ok(RmqrMetaData { version, ecc_level })
}

// ============================================================================
// DATA READING
// ============================================================================

fn read_rmqr_data<G>(grid: &G, meta: &RmqrMetaData, grid_index: usize) -> (RmqrRawData, Vec<u8>)
where
    G: RectBitGrid,
{
    let mut data = RmqrRawData::new();
    let width = grid.width();
    let height = grid.height();
    let info = meta.version.info();
    let Some(ecc_params) = info.ecc.get(usize::from(meta.ecc_level)) else {
        return (data, Vec::new());
    };
    let total_codewords = ecc_params.bs;
    let capacity_bits = total_codewords * 8;
    let mut byte_conf = vec![255u8; total_codewords];
    let debug_enabled = crate::debug::is_debug_enabled();

    if debug_enabled {
        // Print the entire grid
        crate::debug_log!("[rMQR] Grid #{} contents ({}x{}):", grid_index, width, height);
        for row in 0..height {
            let mut row_str = String::new();
            for col in 0..width {
                let bit = grid.bit(row, col);
                let reserved = is_rmqr_reserved(height, width, row, col);
                if reserved {
                    row_str.push(if bit { 'X' } else { '.' });
                } else {
                    row_str.push(if bit { '1' } else { '0' });
                }
            }
            crate::debug_log!("[rMQR] Row {:2}: {}", row, row_str);
        }

        // Print reserved area map
        crate::debug_log!("[rMQR] Reserved area map:");
        for row in 0..height {
            let mut row_str = String::new();
            for col in 0..width {
                row_str.push(if is_rmqr_reserved(height, width, row, col) { 'R' } else { 'D' });
            }
            crate::debug_log!("[rMQR] Row {:2}: {}", row, row_str);
        }
    }

    crate::debug_log!(
        "[rMQR] Reading data: Capacity = {} bytes ({} bits)",
        total_codewords,
        capacity_bits
    );

    // Collect bit positions for debug (bit_idx, row, col, px, py, raw_bit, masked_bit)
    let mut bit_positions: Vec<(usize, usize, usize, f64, f64, bool, bool)> = Vec::new();

    let mut push_cell = |row: usize, col: usize| -> bool {
        if is_rmqr_reserved(height, width, row, col) {
            return false;
        }
        let raw_bit = grid.bit(row, col);
        let mask_bit = rmqr_mask_bit(row, col);
        let final_bit = raw_bit ^ mask_bit;
        let bit_conf = grid.bit_confidence(row, col);
        let byte_idx = data.len >> 3;
        if let Some(slot) = byte_conf.get_mut(byte_idx) {
            *slot = (*slot).min(bit_conf);
        }
        if debug_enabled {
            let (px, py) = grid.get_pixel_coords(row, col).unwrap_or((-1.0, -1.0));
            bit_positions.push((data.len, row, col, px, py, raw_bit, final_bit));
        }
        data.push(final_bit);
        data.len >= capacity_bits
    };

    let mut col = width - 2;
    let mut full = false;
    while col > 0 && !full {
        let col_right = col;
        let col_left = col - 1;
        let pair_index = (width - 1 - col) / 2;
        let going_up = pair_index.is_multiple_of(2);

        if going_up {
            for row in (0..height).rev() {
                if push_cell(row, col_right) || (col_left > 0 && push_cell(row, col_left)) {
                    full = true;
                    break;
                }
            }
        } else {
            for row in 0..height {
                if push_cell(row, col_right) || (col_left > 0 && push_cell(row, col_left)) {
                    full = true;
                    break;
                }
            }
        }
        if col < 2 {
            break;
        }
        col -= 2;
    }

    if DEBUG_SHOW_BIT_POSITIONS {
        crate::debug_log!(
            "[rMQR] First {} bit positions (of {}):",
            DEBUG_BIT_SAMPLE_COUNT.min(bit_positions.len()),
            bit_positions.len()
        );
        for (bit_idx, row, col, px, py, raw, masked) in
            bit_positions.iter().take(DEBUG_BIT_SAMPLE_COUNT)
        {
            crate::debug_log!(
                "[rMQR]   Bit {}: grid[{},{}] -> img({:.1},{:.1}) raw={} masked={}",
                bit_idx,
                row,
                col,
                px,
                py,
                if *raw { '1' } else { '0' },
                if *masked { '1' } else { '0' }
            );
        }
    }

    if debug_enabled {
        crate::debug_log!("[rMQR] Total bits read: {}", data.len);
        let mut all_bytes = String::new();
        for &byte in data.data.iter().take(data.len / 8) {
            all_bytes.push_str(&format!("{:02X} ", byte));
        }
        crate::debug_log!("[rMQR] All bytes: {}", all_bytes);
    }

    (data, byte_conf)
}

// ============================================================================
// PAYLOAD DECODING
// ============================================================================

fn decode_rmqr_payload<W>(
    meta: &RmqrMetaData,
    mut stream: RmqrCorrectedStream,
    mut writer: W,
) -> DeQRResult<()>
where
    W: Write,
{
    let info = meta.version.info();
    crate::debug_log!("[rMQR] Decoding payload");

    while stream.bits_remaining() >= 3 {
        crate::debug_log!("[rMQR]   {} bits remaining", stream.bits_remaining());

        let mode = stream.take_bits(3);
        match mode {
            0b000 => {
                crate::debug_log!("[rMQR]   Terminator Mode");
                break;
            }
            0b001 => {
                crate::debug_log!("[rMQR]   Numeric Mode");
                decode_rmqr_numeric(&info.char_count_bits, &mut stream, &mut writer)?;
            }
            0b010 => {
                crate::debug_log!("[rMQR]   Alphanumeric Mode");
                decode_rmqr_alpha(&info.char_count_bits, &mut stream, &mut writer)?;
            }
            0b011 => {
                crate::debug_log!("[rMQR]   Byte Mode");
                decode_rmqr_byte(&info.char_count_bits, &mut stream, &mut writer)?;
            }
            0b100 => {
                crate::debug_log!("[rMQR]   Kanji Mode");
                decode_rmqr_kanji(&info.char_count_bits, &mut stream, &mut writer)?;
            }
            0b111 => {
                crate::debug_log!("[rMQR]   ECI Mode");
                decode_rmqr_eci(&mut stream)?;
            }
            0b101 | 0b110 => {
                crate::debug_log!("[rMQR]   Reserved Mode (skipping)");
                if mode == 0b110 && stream.bits_remaining() >= 8 {
                    stream.take_bits(8);
                }
            }
            _ => return Err(DeQRError::UnknownDataType),
        }
    }
    Ok(())
}

fn decode_rmqr_numeric<W>(
    c: &RmqrCharacterCountBits,
    s: &mut RmqrCorrectedStream,
    w: &mut W,
) -> DeQRResult<()>
where
    W: Write,
{
    let count = s.take_bits(c.numeric);
    let mut remaining = count;
    while remaining >= 3 {
        if s.bits_remaining() < 10 {
            return Err(DeQRError::DataUnderflow);
        }
        write!(w, "{:03}", s.take_bits(10)).map_err(|_| DeQRError::IoError)?;
        remaining -= 3;
    }
    if remaining == 2 {
        if s.bits_remaining() < 7 {
            return Err(DeQRError::DataUnderflow);
        }
        write!(w, "{:02}", s.take_bits(7)).map_err(|_| DeQRError::IoError)?;
    } else if remaining == 1 {
        if s.bits_remaining() < 4 {
            return Err(DeQRError::DataUnderflow);
        }
        write!(w, "{}", s.take_bits(4)).map_err(|_| DeQRError::IoError)?;
    }
    Ok(())
}

fn decode_rmqr_alpha<W>(
    c: &RmqrCharacterCountBits,
    s: &mut RmqrCorrectedStream,
    w: &mut W,
) -> DeQRResult<()>
where
    W: Write,
{
    const ALPHA_MAP: &[u8; 45] = b"0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ $%*+-./:";
    let count = s.take_bits(c.alphanumeric);
    let mut remaining = count;

    while remaining >= 2 {
        if s.bits_remaining() < 11 {
            return Err(DeQRError::DataUnderflow);
        }
        let val = s.take_bits(11);
        if val >= 2025 {
            return Err(DeQRError::UnknownDataType);
        }

        let (Some(&c1), Some(&c2)) = (ALPHA_MAP.get(val / 45), ALPHA_MAP.get(val % 45)) else {
            return Err(DeQRError::UnknownDataType);
        };
        w.write_all(&[c1, c2]).map_err(|_| DeQRError::IoError)?;
        remaining -= 2;
    }

    if remaining == 1 {
        if s.bits_remaining() < 6 {
            return Err(DeQRError::DataUnderflow);
        }
        let val = s.take_bits(6);

        let Some(&ch) = ALPHA_MAP.get(val) else {
            return Err(DeQRError::UnknownDataType);
        };

        w.write_all(&[ch]).map_err(|_| DeQRError::IoError)?;
    }
    Ok(())
}

fn decode_rmqr_byte<W>(
    c: &RmqrCharacterCountBits,
    s: &mut RmqrCorrectedStream,
    w: &mut W,
) -> DeQRResult<()>
where
    W: Write,
{
    let count = s.take_bits(c.byte);
    for _ in 0..count {
        if s.bits_remaining() < 8 {
            return Err(DeQRError::DataUnderflow);
        }
        let byte = u8::try_from(s.take_bits(8)).map_err(|_| DeQRError::DataOverflow)?;
        w.write_all(&[byte]).map_err(|_| DeQRError::IoError)?;
    }
    Ok(())
}

fn decode_rmqr_kanji<W>(
    c: &RmqrCharacterCountBits,
    s: &mut RmqrCorrectedStream,
    w: &mut W,
) -> DeQRResult<()>
where
    W: Write,
{
    let count = s.take_bits(c.kanji);
    for _ in 0..count {
        if s.bits_remaining() < 13 {
            return Err(DeQRError::DataUnderflow);
        }
        let d = s.take_bits(13);
        let ms_b = d / 0xc0;
        let ls_b = d % 0xc0;
        let intermediate = (ms_b << 8) | ls_b;
        let sjw_val = if intermediate + 0x8140 <= 0x9ffc {
            intermediate + 0x8140
        } else {
            intermediate + 0xc140
        };
        let sjw = u16::try_from(sjw_val).map_err(|_| DeQRError::DataOverflow)?;
        w.write_all(&sjw.to_be_bytes()).map_err(|_| DeQRError::IoError)?;
    }
    Ok(())
}

fn decode_rmqr_eci(s: &mut RmqrCorrectedStream) -> DeQRResult<()> {
    if s.bits_remaining() < 8 {
        return Err(DeQRError::DataUnderflow);
    }

    let first = s.take_bits(8);

    // Case 1: 1-byte ECI (0xxxxxxx)
    if (first & 0x80) == 0 {
        return Ok(());
    }

    // Case 2: 2-byte ECI (10xxxxxx xxxxxxxx)
    if (first & 0xC0) == 0x80 {
        if s.bits_remaining() < 8 {
            return Err(DeQRError::DataUnderflow);
        }
        s.take_bits(8);
        return Ok(());
    }

    // Case 3: 3-byte ECI (110xxxxx xxxxxxxx xxxxxxxx)
    if (first & 0xE0) == 0xC0 {
        if s.bits_remaining() < 16 {
            return Err(DeQRError::DataUnderflow);
        }
        s.take_bits(16);
        return Ok(());
    }

    Err(DeQRError::UnknownDataType)
}
