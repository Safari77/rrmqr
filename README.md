# rrmqr - Find and read QR-Codes and rMQR-Codes

This crates exports functions and types that can be used to search for QR-Codes
and rMQR-Codes in images and decode them.

QR code is from rqrr, rMQR code was added on 2026 Jan-Mar.
rMQR code needs improvements for finding the rMQR code's corners robustly.
This library drifted away from the rqrr crate so it is not a fork anymore.

## Testing & Distortion Sweep

Run the test suite (including the 200-sample cylindrical/tilt/blur/JPEG rMQR sweep when Python 3 with `opencv-python` and `numpy` is installed):

```bash
cargo test
```

Generate a distorted rMQR dataset with `ground_truth.json` (4 outer corners plus sampled top/bottom curved edges) using `tests/sweep_rmqr.py` and batch-test it with `examples/rqrtest.rs`:

```bash
python3 tests/sweep_rmqr.py \
  --quiet-zone-px 60 \
  --radii 0,1.5,0.9,0.65 \
  --yaws -30,-15,0,15,30 \
  --pitches -20,0,20 \
  --rolls -10,0,10 \
  --blurs 0,0.8,1.6,2.4 \
  --qualities 95,70,45,25 \
  --max-samples 200 \
  tests/data/rmqr_versions/rmqr_v11_H.png ./tmp/suite

cargo run --release --example rqrtest -- --rmqr --nodebug ./tmp/suite/*.jpg
# Or drive directly from ground_truth.json:
cargo run --release --example rqrtest -- --rmqr --nodebug --ground-truth ./tmp/suite/ground_truth.json
```

`rqrtest` accepts one or more `FILE` arguments, `--expected <TEXT>` or `--expected-file <TXT>`, automatically loads a sibling `ground_truth.json` (or `--ground-truth <JSON>`) to report corner/curved-edge localization errors, and on rMQR detection/decode failures prints ground-truth parameters, candidate geometry error, and a ground-truth-guided curved-surface decode check to separate localization failures from binarization/distortion failures.

Run the sweep script directly against the default `rmqr_v11_H.png` or any file in `tests/data/rmqr_versions/` (the matching `.txt` is loaded automatically, and the release `rqrtest` example is built automatically unless `TESTBIN` is set):

```bash
./test-sweep.sh
./test-sweep.sh rmqr_v19_M
./test-sweep.sh tests/data/rmqr_versions/rmqr_v14_H.png
SWEEP_RMQR_FILE=rmqr_v19_M cargo test --test test_sweep_rmqr
```

## License
Either [APACHE](LICENSE-APACHE) or [MIT](LICENSE-MIT)

## Attribution
This library was made on the base of [quirc](https://github.com/dlbeer/quirc)
and [rqrr](https://github.com/WanzenBug/rqrr)
