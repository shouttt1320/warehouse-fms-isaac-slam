#!/usr/bin/env bash
# =============================================================================
# Warehouse Multi-Robot FMS 통합 실행 스크립트 (2D Sim <-> Isaac Sim 6.2 전환!)
# =============================================================================
# 사용 예시:
#   # 1) 경량 2D 시뮬레이터 (로봇 5대 + 교차로 락 + 웹 대시보드)
#   ./run_fms.sh --sim sim2d --robots 5 --dispatch nearest --traffic zone_lock
#
#   # 2) 관제 OFF로 좁은 통로 교착/충돌 직접 관찰하기
#   ./run_fms.sh --sim sim2d --robots 5 --dispatch round_robin --traffic none
#
#   # 3) 시공간 예약(Space-Time A*) + 비용 기반 할당
#   ./run_fms.sh --sim sim2d --robots 6 --dispatch cost_based --traffic space_time
#
#   # 4) Isaac Sim 6.2 3D 물리 창고 + Waffle Pi 3대 (동일 FMS 서버!)
#   ./run_fms.sh --sim isaac --robots 3 --dispatch nearest --traffic space_time
# =============================================================================
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

SIM_BACKEND="sim2d"       # sim2d | isaac
GRAPH_MODE="twoway"       # twoway | oneway | realistic
ROBOT_MODEL="amr"         # amr | waffle
NUM_ROBOTS="4"
DISPATCH="nearest"        # round_robin | nearest | cost_based | hungarian
TRAFFIC="zone_lock"       # none | zone_lock | space_time | cbs
PORT="8080"
HEADLESS=false
DYN_OBS=false
REALISTIC=false
USE_AMCL=false
ODOM_NOISE="low"
DRAW_LIDAR=false
MAP_YAML="${SCRIPT_DIR}/maps/warehouse_realistic.yaml"
VDA_MQTT=false
MQTT_HOST="localhost"
MQTT_PORT="1883"
NAV2_ROBOTS=""
UNEXPECTED_BOX=false

usage() {
    cat <<EOF
Usage: ./run_fms.sh [options]

Options:
  --sim <sim2d|isaac>         Simulator backend (default: sim2d)
  --graph <twoway|oneway|realistic> Warehouse graph layout (default: twoway)
  --robot <amr|waffle>        Isaac Sim robot model (default: amr = Industrial Lift AMR)
  --realistic                 Enable realistic 3D warehouse props + narrow ~1.15m aisles + AMR
  --robots <N>                Number of robots: sim2d 1..8, isaac 2..5 (default: 4)
  --dispatch <policy>         round_robin | nearest | cost_based | hungarian (default: nearest)
  --traffic <policy>          none | zone_lock | space_time | cbs (default: zone_lock)
  --dynamic-obstacle          Spawn moving worker + hand-cart obstacle in central aisle
  --amcl                      Enable RTX 2D LiDAR + noisy wheel odom + multi-robot AMCL localization!
  --odom-noise <off|low|high> Wheel odom noise preset in AMCL mode (default: low)
  --map <yaml>                Saved SLAM map YAML for AMCL (default: maps/warehouse_realistic.yaml)
  --draw-lidar                Visualize 3D RTX LiDAR hit points in Isaac Sim viewport
  --vda-mqtt                  Use real Mosquitto MQTT broker for VDA 5050 v2.0 decentralized control!
  --nav2-robots <list|all>    Use Nav2 Local Planner (DWB + LiDAR Costmap) for listed robots (e.g. robot_1 or all)
  --unexpected-box            Spawn unmapped crate on aisle edge to test Nav2 real-time obstacle avoidance
  --mqtt-host <host>          MQTT broker host (default: localhost)
  --mqtt-port <port>          MQTT broker port (default: 1883)
  --port <port>               Web dashboard port (default: 8080)
  --headless                  Run Isaac Sim headless
  -h, --help                  Show help
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --sim) SIM_BACKEND="$2"; shift 2 ;;
        --graph) GRAPH_MODE="$2"; shift 2 ;;
        --robot) ROBOT_MODEL="$2"; shift 2 ;;
        --realistic) REALISTIC=true; GRAPH_MODE="realistic"; shift ;;
        --robots) NUM_ROBOTS="$2"; shift 2 ;;
        --dispatch) DISPATCH="$2"; shift 2 ;;
        --traffic) TRAFFIC="$2"; shift 2 ;;
        --dynamic-obstacle) DYN_OBS=true; shift ;;
        --amcl) USE_AMCL=true; shift ;;
        --odom-noise) ODOM_NOISE="$2"; shift 2 ;;
        --map) MAP_YAML="$2"; shift 2 ;;
        --draw-lidar) DRAW_LIDAR=true; shift ;;
        --vda-mqtt) VDA_MQTT=true; shift ;;
        --nav2-robots) NAV2_ROBOTS="$2"; VDA_MQTT=true; USE_AMCL=true; shift 2 ;;
        --unexpected-box) UNEXPECTED_BOX=true; shift ;;
        --mqtt-host) MQTT_HOST="$2"; shift 2 ;;
        --mqtt-port) MQTT_PORT="$2"; shift 2 ;;
        --port) PORT="$2"; shift 2 ;;
        --headless) HEADLESS=true; shift ;;
        -h|--help) usage; exit 0 ;;
        *) echo "Unknown option: $1"; usage; exit 1 ;;
    esac
done

set +u
source /opt/ros/jazzy/setup.bash
set -u
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp

SIM_PID=""
AMCL_PID=""
NAV2_PID=""
AGENT_PID=""
FMS_PID=""

cleanup() {
    echo ""
    echo "[run_fms] Stopping FMS, VDA Agent, Nav2, AMCL, and Simulator..."
    [[ -n "${FMS_PID}" ]] && kill -SIGINT "${FMS_PID}" 2>/dev/null || true
    [[ -n "${AGENT_PID}" ]] && kill -SIGINT "${AGENT_PID}" 2>/dev/null || true
    [[ -n "${NAV2_PID}" ]] && kill -SIGINT "${NAV2_PID}" 2>/dev/null || true
    [[ -n "${AMCL_PID}" ]] && kill -SIGINT "${AMCL_PID}" 2>/dev/null || true
    [[ -n "${SIM_PID}" ]] && kill -SIGINT "${SIM_PID}" 2>/dev/null || true
    wait "${FMS_PID}" 2>/dev/null || true
    wait "${AGENT_PID}" 2>/dev/null || true
    wait "${NAV2_PID}" 2>/dev/null || true
    wait "${AMCL_PID}" 2>/dev/null || true
    wait "${SIM_PID}" 2>/dev/null || true
    echo "[run_fms] Stopped cleanly."
}
trap cleanup EXIT INT TERM

if [[ "${GRAPH_MODE}" == "realistic" ]]; then
    GRAPH_CFG="${SCRIPT_DIR}/config/warehouse_realistic.yaml"
elif [[ "${GRAPH_MODE}" == "oneway" ]]; then
    GRAPH_CFG="${SCRIPT_DIR}/config/warehouse_oneway.yaml"
else
    GRAPH_CFG="${SCRIPT_DIR}/config/warehouse_graph.yaml"
fi

echo "=================================================================="
echo "  Warehouse Multi-Robot FMS"
echo "  sim=${SIM_BACKEND} | robot=${ROBOT_MODEL} | graph=${GRAPH_MODE} | robots=${NUM_ROBOTS} | dispatch=${DISPATCH} | traffic=${TRAFFIC}"
echo "  Dashboard: http://localhost:${PORT}"
echo "=================================================================="

if [[ "${SIM_BACKEND}" == "sim2d" ]]; then
    MAX_LINEAR="0.95"
    python3 "${SCRIPT_DIR}/sim/sim2d_node.py" --config "${GRAPH_CFG}" --robots "${NUM_ROBOTS}" &
    SIM_PID=$!
    sleep 1
elif [[ "${SIM_BACKEND}" == "isaac" ]]; then
    MAX_LINEAR=$([[ "${ROBOT_MODEL}" == "amr" ]] && echo "0.55" || echo "0.25")
    ISAAC_ARGS=(--config "${GRAPH_CFG}" --robots "${NUM_ROBOTS}" --robot "${ROBOT_MODEL}")
    [[ "${REALISTIC}" == "true" ]] && ISAAC_ARGS+=(--realistic)
    [[ "${HEADLESS}" == "true" ]] && ISAAC_ARGS+=(--headless)
    [[ "${DYN_OBS}" == "true" ]] && ISAAC_ARGS+=(--dynamic-obstacle)
    [[ "${UNEXPECTED_BOX}" == "true" ]] && ISAAC_ARGS+=(--unexpected-box)
    if [[ "${USE_AMCL}" == "true" ]]; then
        if [[ ! -f "${MAP_YAML}" ]]; then
            echo "[run_fms] Error: SLAM map not found at ${MAP_YAML}. Run ./run_warehouse_slam.sh --auto first!"
            exit 1
        fi
        ISAAC_ARGS+=(--sensors --odom-noise "${ODOM_NOISE}")
        [[ "${DRAW_LIDAR}" == "true" ]] && ISAAC_ARGS+=(--draw-lidar)
    fi
    /home/jw/isaacsim/python.sh "${SCRIPT_DIR}/sim/isaac_fleet_sim.py" "${ISAAC_ARGS[@]}" &
    SIM_PID=$!

    WAIT_TOPIC=$([[ "${USE_AMCL}" == "true" ]] && echo "/robot_1/gt_pose" || echo "/robot_1/pose")
    echo "[run_fms] Waiting for Isaac Sim ${WAIT_TOPIC}..."
    for _ in $(seq 1 90); do
        if ! kill -0 "${SIM_PID}" 2>/dev/null; then
            echo "[run_fms] Error: Isaac Sim exited unexpectedly."
            exit 1
        fi
        if ros2 topic list 2>/dev/null | grep -q "^${WAIT_TOPIC}$"; then
            break
        fi
        sleep 1
    done

    if [[ "${USE_AMCL}" == "true" ]]; then
        echo "[run_fms] Launching Multi-Robot AMCL (${NUM_ROBOTS} robots) over ${MAP_YAML}..."
        ros2 launch "${SCRIPT_DIR}/fms/amcl_fleet_launch.py" \
            robots:="${NUM_ROBOTS}" \
            map:="${MAP_YAML}" \
            config:="${GRAPH_CFG}" &
        AMCL_PID=$!
        sleep 4
    fi

    if [[ -n "${NAV2_ROBOTS}" ]]; then
        NAV2_LIST="${NAV2_ROBOTS}"
        if [[ "${NAV2_ROBOTS}" == "all" ]]; then
            NAV2_LIST=""
            for i in $(seq 1 "${NUM_ROBOTS}"); do
                NAV2_LIST="${NAV2_LIST}${NAV2_LIST:+,}robot_${i}"
            done
        fi
        echo "[run_fms] Launching Namespaced Nav2 Local Planner for: ${NAV2_LIST}..."
        ros2 launch "${SCRIPT_DIR}/fms/nav2_fleet_launch.py" nav2_robots:="${NAV2_LIST}" &
        NAV2_PID=$!
        sleep 5
    fi
else
    echo "Unknown --sim backend: ${SIM_BACKEND} (use 'sim2d' or 'isaac')"
    exit 1
fi

LOC_MODE=$([[ "${USE_AMCL}" == "true" ]] && echo "amcl" || echo "gt")
FMS_EXTRA_ARGS=()
if [[ "${VDA_MQTT}" == "true" ]]; then
    echo "[run_fms] Starting On-Robot VDA 5050 MQTT Agents (${NUM_ROBOTS} robots -> ${MQTT_HOST}:${MQTT_PORT}, nav2=${NAV2_ROBOTS:-none})..."
    python3 "${SCRIPT_DIR}/fms/vda5050_robot_agent.py" \
        --config "${GRAPH_CFG}" \
        --robots "${NUM_ROBOTS}" \
        --localization "${LOC_MODE}" \
        --max-linear "${MAX_LINEAR}" \
        --mqtt-host "${MQTT_HOST}" \
        --mqtt-port "${MQTT_PORT}" \
        --nav2-robots "${NAV2_ROBOTS}" &
    AGENT_PID=$!
    sleep 1
    FMS_EXTRA_ARGS+=(--vda-mqtt --mqtt-host "${MQTT_HOST}" --mqtt-port "${MQTT_PORT}")
fi

python3 "${SCRIPT_DIR}/fms/fms_server.py" \
    --config "${GRAPH_CFG}" \
    --robots "${NUM_ROBOTS}" \
    --dispatch "${DISPATCH}" \
    --traffic "${TRAFFIC}" \
    --max-linear "${MAX_LINEAR}" \
    --localization "${LOC_MODE}" \
    --port "${PORT}" \
    "${FMS_EXTRA_ARGS[@]}" &
FMS_PID=$!

echo "[run_fms] Running! Open http://localhost:${PORT} in your browser. Press Ctrl-C to stop."
if [[ "${HEADLESS}" == "false" ]] && [[ -n "${DISPLAY:-}" ]] && command -v xdg-open >/dev/null 2>&1; then
    (sleep 2 && xdg-open "http://localhost:${PORT}" >/dev/null 2>&1) &
fi
wait "${FMS_PID}"
