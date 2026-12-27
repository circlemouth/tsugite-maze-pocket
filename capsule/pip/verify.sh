#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
python validate.py
python meshcheck.py
python dynamic.py
python orbitgap.py
python layout_test.py
python joint_test.py
python snap_check.py
