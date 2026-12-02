#![cfg(feature = "img")]

use std::io::{Error, ErrorKind, Write};

use rrmqr::{DeQRError, PreparedImage};

struct BrokenWriter {}

impl Write for BrokenWriter {
    fn write(&mut self, buf: &[u8]) -> Result<usize, Error> {
        println!("Writer got this data: {:?} (decoded: {:?})", buf, String::from_utf8_lossy(buf));
        Err(Error::new(ErrorKind::PermissionDenied, "testing IoError"))
    }
    fn flush(&mut self) -> Result<(), Error> {
        println!("Writer was flushed");
        Err(Error::new(ErrorKind::PermissionDenied, "testing IoError"))
    }
}

#[test]
fn test_io_error() -> Result<(), Box<dyn std::error::Error>> {
    let img = image::open("tests/data/errors/io_error.png")?.to_luma8();

    let mut search_img = PreparedImage::prepare(img);
    let grids = search_img.detect_grids();

    assert_eq!(grids.len(), 1);

    let writer = BrokenWriter {};

    let grid = grids.first().ok_or("expected 1 grid")?;
    let result = grid.decode_to(writer);
    assert_eq!(result.err(), Some(DeQRError::IoError));
    Ok(())
}

#[test]
fn test_invalid_version() -> Result<(), Box<dyn std::error::Error>> {
    let img = image::open("tests/data/errors/invalid_version.gif")?.to_luma8();

    let mut search_img = PreparedImage::prepare(img);
    let grids = search_img.detect_grids();
    assert_eq!(grids.len(), 0);
    Ok(())
}

#[test]
fn test_format_ecc() -> Result<(), Box<dyn std::error::Error>> {
    let img = image::open("tests/data/errors/format_ecc.png")?.to_luma8();

    let mut search_img = PreparedImage::prepare(img);
    let grids = search_img.detect_grids();
    assert_eq!(grids.len(), 1);

    let grid = grids.first().ok_or("expected 1 grid")?;
    let decoded = grid.decode();
    println!("{:?}", decoded);
    assert_eq!(decoded.err(), Some(DeQRError::FormatEcc));
    Ok(())
}

#[test]
fn test_data_ecc() -> Result<(), Box<dyn std::error::Error>> {
    let img = image::open("tests/data/errors/data_ecc.png")?.to_luma8();

    let mut search_img = PreparedImage::prepare(img);
    let grids = search_img.detect_grids();
    assert_eq!(grids.len(), 1);

    let grid = grids.first().ok_or("expected 1 grid")?;
    let decoded = grid.decode();
    println!("{:?}", decoded);
    assert_eq!(decoded.err(), Some(DeQRError::DataEcc));
    Ok(())
}

#[test]
fn test_should_not_panic() -> Result<(), Box<dyn std::error::Error>> {
    let img = image::open("tests/data/errors/should-not-panic-1.jpg")?.to_luma8();

    let mut search_img = PreparedImage::prepare(img);
    let _ = search_img.detect_grids();

    let img = image::open("tests/data/errors/should-not-panic-2.jpg")?.to_luma8();

    let mut search_img = PreparedImage::prepare(img);
    let _ = search_img.detect_grids();
    Ok(())
}

// As of commit 956686877c964731559463dc645aa14e44e691b3, the following elements
// of the DeQRError enum are not used anywhere:
// - InvalidGridSize
// - EncodingError

// Also, these errors require grids to be manipulated at a deep level, which
// requires involved knowledge of the QR code structure:
// - DataUnderflow
// - DataOverflow
// - UnknownDataType
