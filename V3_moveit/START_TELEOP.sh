#!/usr/bin/env bash
# One-click fake teleoperation. Never infers hardware mode from saved settings.
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd "$ROOT"
export PYTHONDONTWRITEBYTECODE=1
/usr/bin/python3 -B tools/check_distribution.py --built --quiet || {
  echo '请先运行 bash INSTALL_UBUNTU.sh 完成配置。' >&2
  exit 1
}
exec bash "$ROOT/START_OPERATOR.sh" --start-simulation "$@"
