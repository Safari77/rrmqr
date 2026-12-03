#!/bin/sh
set -euo pipefail

cargo deny check
cargo +nightly udeps --all-targets
cargo build --release
cargo build --release --example rqrtest
cargo test --release
cargo release patch --no-publish --execute
