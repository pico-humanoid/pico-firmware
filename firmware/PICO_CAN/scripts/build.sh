#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
suffix=""
if [[ ${1:-} == --release ]]; then
    suffix="-Release"
    shift
fi
if (( $# == 0 )); then set -- RcBench Robot14-FSM7 Robot14-FSM14; fi
for preset in "$@"; do
    case "$preset" in
        RcBench|Robot14-FSM7|Robot14-FSM14) ;;
        *) echo "Unknown preset: $preset" >&2; exit 2 ;;
    esac
    preset+="$suffix"
    cmake --preset "$preset"
    cmake --build --preset "$preset" --parallel 4
done
