#!/bin/bash
# Runs the simulation tests (C1-C4) and the calibration test (C5) and prints the outcome of each criterion.
# The exit code tells if the working parts (C1, C3, guidance of C4) work; with STRICT=1, if all criteria are met.
cd "$(dirname "$0")" || exit 1
export OUT_DIR="${OUT_DIR:-$(mktemp -d)}"
rm -f "$OUT_DIR/sim_tests.json" "$OUT_DIR/calibration.json"
python3 sim_tests.py
python3 calibration_test.py
python3 summary.py
