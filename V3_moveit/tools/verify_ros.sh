#!/usr/bin/env bash
set -euo pipefail
# Scope option never enables the legacy auto-replan fixture and does not mark
# the full hardware-admission suite as passed.
if [[ "${1:-}" == --servo-only ]]; then
  export V3_VERIFY_SERVO_ONLY=1
elif [[ -n "${1:-}" ]]; then
  echo 'usage: verify_ros.sh [--servo-only]' >&2
  exit 2
fi
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
export TMPDIR="$ROOT/.tmp" ROS_LOG_DIR="$ROOT/log/ros" XDG_CACHE_HOME="$ROOT/.cache" PYTHONDONTWRITEBYTECODE=1
export ROS_DOMAIN_ID=73
export ROS_HOME="$ROOT/.ros" COLCON_HOME="$ROOT/.colcon"
mkdir -p "$ROS_HOME" "$COLCON_HOME"
mkdir -p "$TMPDIR" "$ROS_LOG_DIR" "$XDG_CACHE_HOME" artifacts
set +u
source /opt/ros/jazzy/setup.bash
source "$ROOT/install/setup.bash"
set -u
python3 -B - <<'PY_INVALIDATE'
import json
from pathlib import Path
Path('artifacts/ros_smoke_pass.json').write_text(json.dumps(dict(passed=False,reason='full verification started')))
PY_INVALIDATE
# Resolve the installed plugin and all relocations without creating hardware or calling SDK APIs.
PLUGIN="$ROOT/install/v3_moveit/lib/libv3_jaka_system.so"
if ! ldd -r "$PLUGIN" > artifacts/hardware_plugin_dependencies.txt 2>&1; then
  cat artifacts/hardware_plugin_dependencies.txt
  exit 1
fi
if grep -Eq 'not found|undefined symbol:' artifacts/hardware_plugin_dependencies.txt; then
  cat artifacts/hardware_plugin_dependencies.txt
  exit 1
fi
python3 -B - "$PLUGIN" <<'PY_LOAD'
import ctypes
import os
import sys
ctypes.CDLL(sys.argv[1], mode=os.RTLD_NOW | os.RTLD_LOCAL)
print('PASS: hardware plugin loaded with all symbols resolved; no SDK functions called')
PY_LOAD
python3 -B tools/verify_offline.py
g++ -std=c++17 -Wall -Wextra -I src/v3_moveit/include -I vendor/jaka/include tools/guard_tests.cpp -o artifacts/guard_tests
./artifacts/guard_tests
python3 -B tools/supervisor_tests.py
python3 -B tools/target_semantics_tests.py
python3 -B tools/quest_target_stream_tests.py
python3 -B tools/stage2_contract_tests.py
python3 -B tools/stage3_supervisor_tests.py
python3 -B tools/diagnostics_tests.py
cmake --build build/v3_moveit --target v3_observed_servo_tests v3_path_retime_tests v3_stop_envelope_tests v3_servo_interval_tests v3_edg_feedback_tests v3_controller_activation_tests v3_following_governor_tests v3_singularity_governor_tests v3_joint_limit_governor_tests v3_guarded_generic_tests --parallel 2
python3 -B tools/guarded_generic_tests.py
./build/v3_moveit/v3_observed_servo_tests src/v3_moveit
./build/v3_moveit/v3_path_retime_tests
./build/v3_moveit/v3_stop_envelope_tests
./build/v3_moveit/v3_servo_interval_tests
./build/v3_moveit/v3_edg_feedback_tests
./build/v3_moveit/v3_following_governor_tests
./build/v3_moveit/v3_joint_limit_governor_tests src/v3_moveit/description/s5.urdf src/v3_moveit/description/s5.srdf
./build/v3_moveit/v3_singularity_governor_tests artifacts/teleop_slow_pose_20261123T125718Z
./build/v3_moveit/v3_controller_activation_tests src/v3_moveit/description/s5.urdf
python3 -B tools/hardware_lifecycle_tests.py
python3 -B tools/smooth_controller_ros_test.py
python3 -B tools/ros_smoke.py
if [[ "${V3_VERIFY_SERVO_ONLY:-0}" == 1 ]]; then
  python3 -B tools/fixed_servo_ros_test.py --case pure_servo
  echo 'Servo-only scope finished; automatic planning and full admission NOT verified.'
else
  python3 -B tools/fixed_servo_ros_test.py
  python3 -B tools/stage3_ros_test.py --output "artifacts/stage3_ros_$(date +%Y%m%dT%H%M%S)"
  python3 -B tools/check_ros_pass.py
fi
