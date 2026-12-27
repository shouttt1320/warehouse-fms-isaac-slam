#!/usr/bin/env bash
# =============================================================================
# Step 2: 3D Warehouse SLAM Mapping Launcher (Isaac Sim RTX LiDAR + slam_toolbox)
#
# Usage:
#   ./run_warehouse_slam.sh --auto             # Automated full-warehouse tour -> saves maps/warehouse_realistic.{pgm,yaml}
#   ./run_warehouse_slam.sh --auto --headless  # Fast headless automated mapping
#   ./run_warehouse_slam.sh                    # Interactive GUI + RViz2 + teleop keyboard
# =============================================================================
set -euo pipefail

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
AUTO_MODE=0
HEADLESS=""
ODOM_NOISE="low"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --auto) AUTO_MODE=1; shift ;;
    --headless) HEADLESS="--headless"; shift ;;
    --odom-noise) ODOM_NOISE="$2"; shift 2 ;;
    *) echo "Unknown arg: $1"; exit 1 ;;
  esac
done

set +u
source /opt/ros/jazzy/setup.bash
set -u
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp

PIDS=()
cleanup() {
  echo ""
  echo "[warehouse_slam] Stopping processes..."
  for pid in "${PIDS[@]}"; do
    kill "$pid" 2>/dev/null || true
  done
  wait 2>/dev/null || true
}
trap cleanup EXIT INT TERM

echo "================================================================"
echo "  3D Warehouse SLAM Mapping (Isaac Sim RTX LiDAR + slam_toolbox)"
echo "  Mode: $([ "$AUTO_MODE" -eq 1 ] && echo 'AUTO TOUR' || echo 'INTERACTIVE') | Odom noise: $ODOM_NOISE"
echo "================================================================"

# 1. Start Isaac Sim in single-robot SLAM mapping mode (starts paused in GUI mode for easy screen recording!)
PAUSE_FLAG=$([[ -z "$HEADLESS" ]] && echo "--start-paused" || echo "")
/home/jw/isaacsim/python.sh "$PROJECT_DIR/sim/isaac_fleet_sim.py" \
  --config "$PROJECT_DIR/config/warehouse_realistic.yaml" \
  --realistic --robot amr --slam-map --odom-noise "$ODOM_NOISE" $HEADLESS $PAUSE_FLAG &
PIDS+=($!)

# Wait until /scan topic appears
echo "[warehouse_slam] Waiting for Isaac Sim RTX LiDAR (/scan)..."
for i in $(seq 1 90); do
  if ros2 topic list 2>/dev/null | grep -q "^/scan$"; then
    echo "[warehouse_slam] /scan is live!"
    break
  fi
  sleep 1
done

# 2. Start slam_toolbox (async online mapping)
ros2 launch slam_toolbox online_async_launch.py \
  use_sim_time:=true \
  slam_params_file:="$PROJECT_DIR/config/slam_warehouse.yaml" &
PIDS+=($!)
sleep 3

if [[ "$AUTO_MODE" -eq 1 ]]; then
  if [[ -z "$HEADLESS" ]]; then
    rviz2 -d "$PROJECT_DIR/config/warehouse_slam.rviz" --ros-args -p use_sim_time:=true &
    PIDS+=($!)
    sleep 2
  fi
  python3 "$PROJECT_DIR/tools/auto_map_warehouse.py" \
    --config "$PROJECT_DIR/config/warehouse_realistic.yaml" \
    --out "$PROJECT_DIR/maps/warehouse_realistic"
  echo "[warehouse_slam] Done! Map saved to $PROJECT_DIR/maps/warehouse_realistic.{pgm,yaml}"
else
  echo "[warehouse_slam] Use teleop_twist_keyboard in another terminal to drive robot_1, then save with:"
  echo "  ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap \"{name: {data: '$PROJECT_DIR/maps/warehouse_realistic'}}\""
  rviz2 -d "$PROJECT_DIR/config/warehouse_slam.rviz" --ros-args -p use_sim_time:=true &
  PIDS+=($!)
  wait
fi
