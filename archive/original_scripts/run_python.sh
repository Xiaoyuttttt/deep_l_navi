#!/usr/bin/env bash
set -euo pipefail
NAVIBRIDGER_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export PYTHONPATH="$NAVIBRIDGER_ROOT/NaiviBridger/train:$NAVIBRIDGER_ROOT/diffusion_policy:$NAVIBRIDGER_ROOT/NaiviBridger/deployment/src${PYTHONPATH:+:$PYTHONPATH}"
export MPLBACKEND=Agg
export WANDB_MODE=disabled
exec "$NAVIBRIDGER_ROOT/inference_env/bin/python" "$@"
