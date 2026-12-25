#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
cd "$(dirname "$(readlink -f "$0")")"
export OMP_NUM_THREADS=3 OPENBLAS_NUM_THREADS=1
export PYTHONUNBUFFERED=1
exec .venv/bin/python -m rs4_person_tracker.node "$@"
