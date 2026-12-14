#!/usr/bin/env bash
# Runs the NEO motion-planning benchmark headlessly; prints [demo] RESULT: PASS|FAIL.
set -euo pipefail
cd "$(dirname "$(readlink -f "$0")")/.."
exec python3 docker/neo_benchmark.py "$@"
