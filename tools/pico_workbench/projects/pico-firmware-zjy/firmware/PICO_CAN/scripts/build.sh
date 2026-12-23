#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
if (( $# == 0 )); then set -- RcBench Robot14-FSM3 Robot14-FSM4 Robot14-FSM7 Robot14-FSM14; fi
for preset in "$@"; do
    case "$preset" in
        RcBench|Robot14-FSM3|Robot14-FSM4|Robot14-FSM7|Robot14-FSM14) ;;
        *) echo "Unknown preset: $preset" >&2; exit 2 ;;
    esac
    cmake --preset "$preset"
    cmake --build --preset "$preset" --parallel 4
done
