#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd "$ROOT"
export TMPDIR="$ROOT/.tmp" ROS_LOG_DIR="$ROOT/log/ros" XDG_CACHE_HOME="$ROOT/.cache" PYTHONDONTWRITEBYTECODE=1
export ROS_HOME="$ROOT/.ros" COLCON_HOME="$ROOT/.colcon"
export V3_PAYLOAD_CONFIG="$ROOT/src/v3_moveit/config/payload.json"
mkdir -p "$ROS_HOME" "$COLCON_HOME"
mkdir -p "$TMPDIR" "$ROS_LOG_DIR" "$XDG_CACHE_HOME"
set +u
source /opt/ros/jazzy/setup.bash
source "$ROOT/install/setup.bash"
set -u
# 与上位机的日常仿真一致：最终输出也执行严格 Guard。每次启动独立保存
# 审计，避免把旧会话的成功或故障记录混到本次。此后端不加载机器人 SDK。
mkdir -p "$ROOT/artifacts/sim_sessions"
SIM_AUDIT_DIR="$(mktemp -d "$ROOT/artifacts/sim_sessions/$(date -u +%Y%m%dT%H%M%SZ)_XXXXXX")"
exec ros2 launch v3_moveit bringup.launch.py mode:=fake guarded_fake:=true guard_strict:=true "guard_audit_path:=$SIM_AUDIT_DIR/guard.jsonl" "diagnostic_output:=$SIM_AUDIT_DIR/decisions" "$@"
