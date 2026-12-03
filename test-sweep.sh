#!/bin/bash
set -euo pipefail

VERSIONS_DIR="tests/data/rmqr_versions"
DEFAULT_INPUT="${INPUT_PNG:-${VERSIONS_DIR}/rmqr_v11_H.png}"
OUT_DIR="${OUT_DIR:-tmp/suite}"
QUIET_ZONE_PX="${QUIET_ZONE_PX:-60}"
MAX_SAMPLES="${MAX_SAMPLES:-200}"
LOCKFILE="tmp/.sweep.lock"

usage() {
    cat <<EOF
Usage: $0 [TEST_FILE...] [-- RQRTEST_ARGS...]

Generate distorted rMQR sweep images and verify them with rqrtest.

Each TEST_FILE may be:
  - a path to a PNG (e.g. tests/data/rmqr_versions/rmqr_v19_M.png)
  - a filename in ${VERSIONS_DIR}/ (e.g. rmqr_v19_M.png)
  - a stem in ${VERSIONS_DIR}/ (e.g. rmqr_v19_M)

Defaults to ${DEFAULT_INPUT}. The sibling .txt file (if present) is passed
to rqrtest via --expected-file to verify the decoded payload.

Environment variables:
  TESTBIN          Override path to rqrtest binary (default: builds release example)
  OUT_DIR          Output directory (default: tmp/suite)
  QUIET_ZONE_PX    Quiet-zone width in px (default: 60)
  MAX_SAMPLES      Max sweep samples per input (default: 200)
  SWEEP_EXTRA_ARGS Extra flags passed to tests/sweep_rmqr.py (e.g. "--clutter --shadow-darkness 0.30")
EOF
}

resolve_input_png() {
    local spec="$1"
    local stem="${spec%.txt}"
    stem="${stem%.png}"

    if [[ -f "${spec}" && "${spec}" == *.png ]]; then
        printf '%s\n' "${spec}"
    elif [[ -f "${stem}.png" ]]; then
        printf '%s\n' "${stem}.png"
    elif [[ -f "${VERSIONS_DIR}/${spec}" && "${spec}" == *.png ]]; then
        printf '%s\n' "${VERSIONS_DIR}/${spec}"
    elif [[ -f "${VERSIONS_DIR}/${stem}.png" ]]; then
        printf '%s\n' "${VERSIONS_DIR}/${stem}.png"
    else
        echo "test image not found: '${spec}' (checked directly and in '${VERSIONS_DIR}')" >&2
        return 1
    fi
}

INPUT_SPECS=()
RQRTEST_EXTRA_ARGS=()
PARSING_EXTRA=0

for arg in "$@"; do
    if [[ "${PARSING_EXTRA}" -eq 1 ]]; then
        RQRTEST_EXTRA_ARGS+=("${arg}")
    elif [[ "${arg}" == "--" ]]; then
        PARSING_EXTRA=1
    elif [[ "${arg}" == "-h" || "${arg}" == "--help" ]]; then
        usage
        exit 0
    else
        INPUT_SPECS+=("${arg}")
    fi
done

if [[ ${#INPUT_SPECS[@]} -eq 0 ]]; then
    INPUT_SPECS+=("${DEFAULT_INPUT}")
fi

INPUT_FILES=()
for spec in "${INPUT_SPECS[@]}"; do
    INPUT_FILES+=("$(resolve_input_png "${spec}")")
done

if [[ -z "${TESTBIN:-}" ]]; then
    cargo build --release --example rqrtest
    TESTBIN="./target/release/examples/rqrtest"
elif [[ ! -x "${TESTBIN}" ]]; then
    echo "test binary '${TESTBIN}' not found or not executable" >&2
    exit 1
fi

mkdir -p tmp

exec 200>"${LOCKFILE}"
if ! flock -n 200; then
    exit 0
fi

MULTI_INPUT=0
if [[ ${#INPUT_FILES[@]} -gt 1 ]]; then
    MULTI_INPUT=1
fi

for input_png in "${INPUT_FILES[@]}"; do
    stem="$(basename "${input_png}" .png)"
    if [[ "${MULTI_INPUT}" -eq 1 ]]; then
        suite_dir="${OUT_DIR}/${stem}"
    else
        suite_dir="${OUT_DIR}"
    fi

    rm -rf "${suite_dir}"

    sweep_extra_args=()
    if [[ -n "${SWEEP_EXTRA_ARGS:-}" ]]; then
        read -r -a sweep_extra_args <<< "${SWEEP_EXTRA_ARGS}"
    fi

    python3 tests/sweep_rmqr.py \
        --quiet-zone-px "${QUIET_ZONE_PX}" \
        --radii 0,1.5,0.9,0.65 \
        --yaws -30,-15,0,15,30 \
        --pitches -20,0,20 \
        --rolls 45,135,225 \
        --blurs 0,0.8,1.6,2.4 \
        --qualities 95,70,45,25 \
        --noise 10 \
        --glare 40 --thermal-defects --scratches 50 --contrast 0.65 --shadow-darkness 0.80 --shadow-softness 4.0 \
        --max-samples "${MAX_SAMPLES}" \
        "${sweep_extra_args[@]}" \
        "${input_png}" \
        "${suite_dir}"

    expected_args=()
    expected_txt="${input_png%.png}.txt"
    if [[ -f "${expected_txt}" ]]; then
        expected_args+=(--expected-file "${expected_txt}")
    fi

    "${TESTBIN}" --rmqr --nodebug "${expected_args[@]}" "${RQRTEST_EXTRA_ARGS[@]}" "${suite_dir}"/*.jpg
done
