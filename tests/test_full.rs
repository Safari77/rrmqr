#![cfg(feature = "img")]

use std::collections::HashSet;

#[test]
fn test_full_time() -> Result<(), Box<dyn std::error::Error>> {
    let jpg = image::open("tests/data/full/gogh.jpg")?.to_luma8();

    let mut search_img = rrmqr::PreparedImage::prepare(jpg);
    let grids = search_img.detect_grids();
    assert_eq!(grids.len(), 3);

    let mut codes = HashSet::new();
    for grid in grids {
        let (_meta, content) = grid.decode()?;
        codes.insert(content);
    }
    let mut ref_set = HashSet::new();
    ref_set.insert("https://github.com/WanzenBug/rqrr".to_string());
    ref_set.insert("rqrr".to_string());
    ref_set.insert("1234567891011121314151617181920".to_string());
    assert_eq!(codes, ref_set);
    Ok(())
}

#[test]
fn test_full_large_version() -> Result<(), Box<dyn std::error::Error>> {
    let gif = image::open("tests/data/full/superlong.gif")?.to_luma8();

    let mut search_img = rrmqr::PreparedImage::prepare(gif);
    let grids = search_img.detect_grids();
    assert_eq!(grids.len(), 1);

    let (meta, content) = grids.first().ok_or("expected 1 grid")?.decode()?;
    assert_eq!(meta.version, rrmqr::Version(14));
    assert_eq!(
        content,
        "superlongdatasuperlongdatasuperlongdatasuperlongdatasuperlongdatasuperlongdatasuperlongdatasuperlongdatasuperlongdatasuperlongdatasuperlongdatasuperlongdatasuperlongdatasuperlongdatasuperlongdatasuperlongdatasuperlongdatasuperlongdatasuperlongdatasuperlongdatasuperlongdatasuperlongdatasuperlongdatasuperlongdatasuperlongdatasuperlongdata"
    );
    Ok(())
}

#[test]
fn test_full_multi() -> Result<(), Box<dyn std::error::Error>> {
    let png = image::open("tests/data/full/multiple.png")?.to_luma8();

    let mut search_img = rrmqr::PreparedImage::prepare(png);
    let grids = search_img.detect_grids();
    let [g0, g1, g2] = grids.as_slice() else {
        assert_eq!(grids.len(), 3);
        return Ok(());
    };

    let (meta, content) = g0.decode()?;
    assert_eq!(meta.version, rrmqr::Version(13));
    assert_eq!(
        content,
        "Lorem ipsum dolor sit amet, consectetur adipiscing elit, sed do eiusmod tempor incididunt ut labore et dolore magna aliqua. Ut enim ad minim veniam, quis nostrud exercitation ullamco laboris nisi ut aliquip ex ea commodo consequat. Duis aute irure dolor in reprehenderit in voluptate velit esse cillum dolore eu fugiat nulla pariat"
    );

    let (meta, content) = g1.decode()?;
    assert_eq!(meta.version, rrmqr::Version(13));
    assert_eq!(
        content,
        "ur. Excepteur sint occaecat cupidatat non proident, sunt in culpa qui officia deserunt mollit anim id est laborum.Lorem ipsum dolor sit amet, consectetur adipiscing elit, sed do eiusmod tempor incididunt ut labore et dolore magna aliqua. Ut enim ad minim veniam, quis nostrud exercitation ullamco laboris nisi ut aliquip ex ea comm"
    );

    let (meta, content) = g2.decode()?;
    assert_eq!(meta.version, rrmqr::Version(11));
    assert_eq!(
        content,
        "odo consequat. Duis aute irure dolor in reprehenderit in voluptate velit esse cillum dolore eu fugiat nulla pariatur. Excepteur sint occaecat cupidatat non proident, sunt in culpa qui officia deserunt mollit anim id est laborum."
    );
    Ok(())
}

#[test]
fn test_full_multi_rotated() -> Result<(), Box<dyn std::error::Error>> {
    let png = image::open("tests/data/full/multiple_rotated.png")?.to_luma8();

    let mut search_img = rrmqr::PreparedImage::prepare(png);
    let grids = search_img.detect_grids();
    let [g0, g1, g2] = grids.as_slice() else {
        assert_eq!(grids.len(), 3);
        return Ok(());
    };

    let (meta, content) = g0.decode()?;
    assert_eq!(meta.version, rrmqr::Version(13));
    assert_eq!(
        content,
        "Lorem ipsum dolor sit amet, consectetur adipiscing elit, sed do eiusmod tempor incididunt ut labore et dolore magna aliqua. Ut enim ad minim veniam, quis nostrud exercitation ullamco laboris nisi ut aliquip ex ea commodo consequat. Duis aute irure dolor in reprehenderit in voluptate velit esse cillum dolore eu fugiat nulla pariat"
    );

    let (meta, content) = g1.decode()?;
    assert_eq!(meta.version, rrmqr::Version(13));
    assert_eq!(
        content,
        "ur. Excepteur sint occaecat cupidatat non proident, sunt in culpa qui officia deserunt mollit anim id est laborum.Lorem ipsum dolor sit amet, consectetur adipiscing elit, sed do eiusmod tempor incididunt ut labore et dolore magna aliqua. Ut enim ad minim veniam, quis nostrud exercitation ullamco laboris nisi ut aliquip ex ea comm"
    );

    let (meta, content) = g2.decode()?;
    assert_eq!(meta.version, rrmqr::Version(11));
    assert_eq!(
        content,
        "odo consequat. Duis aute irure dolor in reprehenderit in voluptate velit esse cillum dolore eu fugiat nulla pariatur. Excepteur sint occaecat cupidatat non proident, sunt in culpa qui officia deserunt mollit anim id est laborum."
    );
    Ok(())
}

#[test]
fn test_mirrored() -> Result<(), Box<dyn std::error::Error>> {
    let img = image::open("tests/data/mirrored.gif")?.to_luma8();

    let mut search_img = rrmqr::PreparedImage::prepare(img);
    let grids = search_img.detect_grids();
    assert_eq!(grids.len(), 1);

    let (meta, raw) = grids.first().ok_or("expected 1 grid")?.decode()?;
    assert_eq!(meta.version, rrmqr::Version(1));
    assert_eq!(meta.ecc_level, 0);
    assert_eq!(meta.mask, 0);
    assert_eq!(raw, "rqrr");
    Ok(())
}
