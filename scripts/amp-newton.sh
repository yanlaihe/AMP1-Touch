#!/usr/bin/env bash
set -euo pipefail
repo="$(cd "$(dirname "$0")/.." && pwd)"
root="${AMP_NEWTON_ROOT:-$repo/external/newton-w01}"
export PYTHONPATH="$repo/src${PYTHONPATH:+:$PYTHONPATH}"
export AMP_NEWTON_ASSETS="${AMP_NEWTON_ASSETS:-$root/flexiv_rizon4s_sharpa_wave}"
export AMP_NEWTON_ROBOT="${AMP_NEWTON_ROBOT:-$root/Robots/franka_sharpa_right}"
py="${AMP_NEWTON_PYTHON:-$root/venv/bin/python}"
if [[ ${1:-} == --grasp-cube ]]; then
    exec "$py" "$repo/scripts/grasp_newton_cube.py" "${2:?supply an output directory}"
fi
if [[ ${1:-} == --validate ]]; then
    exec "$py" "$repo/scripts/validate_newton_amp.py" "${2:?supply an output directory}"
fi
exec "$py" -m amp.robots.newton "$@"
