#!/bin/bash
set -euo pipefail

export NOW=$(date +%s)
export DUMPOUT=tmp/qrtests-"${NOW}".txt
export TESTBIN=./target/release/examples/rqrtest
export LOCKFILE=tmp/.test.lock

if [[ ! -x ${TESTBIN} ]]; then
  echo test binary "${TESTBIN}" not found
  exit 1
fi
mkdir -p tmp

exec 200> "${LOCKFILE}"
if ! flock -n 200; then
  exit 0
fi

for ecc in M H; do
    (echo ECC level $ecc; for i in $(seq 1 32); do
        if [[ -f tests/data/rmqr_versions/rmqr_v"${i}"_"${ecc}".png ]]; then
            export CORRECT=$(cat tests/data/rmqr_versions/rmqr_v"${i}"_"${ecc}".txt)
            "${TESTBIN}" --rmqr tests/data/rmqr_versions/rmqr_v"${i}"_"${ecc}".png >& tmp/output-rmqr_v"${i}"_"${ecc}".txt
            pcre2grep "^Found rMQR.*: ${CORRECT}$" tmp/output-rmqr_v"${i}"_"${ecc}".txt
        fi
    done; echo) 2>&1 >> "${DUMPOUT}"
done
echo "${DUMPOUT}"
cat "${DUMPOUT}"
