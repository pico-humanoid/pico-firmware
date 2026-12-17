#!/usr/bin/env bash
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
if (( $# > 0 )); then echo "Usage: $0 (PICO_TEST_SANITIZERS=ON optional)" >&2; exit 2; fi
# The shared Windows data partition may not grant execute bits to host binaries.
out="$(mktemp -d)"
trap 'rm -rf -- "$out"' EXIT
cmake -S "$root/tests" -B "$out" -G Ninja \
    -DCMAKE_BUILD_TYPE=Debug -DPICO_TEST_SANITIZERS="${PICO_TEST_SANITIZERS:-OFF}"
cmake --build "$out" --parallel 4
ctest --test-dir "$out" --output-on-failure
