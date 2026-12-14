#!/usr/bin/env bash
set +u
export AMENT_TRACE_SETUP_FILES=""
export COLCON_TRACE=""
export ROS_DOMAIN_ID=0

PROJ_DIR="/home/admin1/Desktop/Track4_Complete"

MODE_ARG="${1:-stability}"
if [[ "${MODE_ARG}" == "fast" || "${MODE_ARG}" == "test2" ]]; then
    RACE_MODE="fast"
    TARGET_LAPS="${2:-10}"
    BAG_NAME="test2_fastest_bag"
    TEST_LABEL="Test 2: Fastest Lap (${TARGET_LAPS} laps)"
else
    RACE_MODE="stability"
    TARGET_LAPS="${2:-10}"
    BAG_NAME="final_submission_bag"
    TEST_LABEL="Test 1: Stability (${TARGET_LAPS} collision-free laps)"
fi
BAG_PATH="${PROJ_DIR}/05_rosbag/${BAG_NAME}"
BRIDGE_LOG="/tmp/autodrive_bridge.log"

kill_stale() {
    pkill -f "[c]ar_controller_node.py" 2>/dev/null || true
    pkill -f "[r]ace_hud_popup.py" 2>/dev/null || true
    pkill -9 -f "[a]utodrive_incoming_bridge" 2>/dev/null || true
    pkill -9 -f "[a]utodrive_outgoing_bridge" 2>/dev/null || true
    pkill -f "[s]imulator_bringup_headless.launch.py" 2>/dev/null || true
    pkill -f "[A]utoDRIVE Simulator.x86_64" 2>/dev/null || true
    fuser -k -9 4567/tcp 2>/dev/null || true
}

cleanup() {
    echo ""
    echo "Stopping Rosbag, Controllers, Bridge, and Simulator cleanly..."
    pkill -INT -f "ros2 bag record" 2>/dev/null || true
    sleep 2
    kill_stale
    echo "All processes stopped and rosbag saved to ${BAG_PATH}."
}
trap cleanup EXIT INT TERM

# Clean any leftover processes (including orphaned bridge holding port 4567)
kill_stale
sleep 1

echo "[1/4] Starting AutoDRIVE ROS 2 Bridge (port 4567)..."
(
    cd ~/autodrive_ws
    source /opt/ros/humble/setup.bash
    source venv/bin/activate
    source install/setup.bash
    ros2 launch autodrive_f1tenth simulator_bringup_headless.launch.py
) >"${BRIDGE_LOG}" 2>&1 &

BRIDGE_READY=0
for _ in $(seq 1 30); do
    if ss -tln 2>/dev/null | grep -q ":4567 "; then
        BRIDGE_READY=1
        break
    fi
    sleep 0.2
done
if [[ "${BRIDGE_READY}" -ne 1 ]]; then
    echo "[ERROR] AutoDRIVE bridge failed to bind port 4567. Log:"
    tail -n 20 "${BRIDGE_LOG}" || true
    exit 1
fi

echo "[2/4] Starting Track 4 Simulator (${TEST_LABEL})..."
SCREEN_RES="$(xrandr 2>/dev/null | awk '/\*/{print $1; exit}')"
SCREEN_W="${SCREEN_RES%x*}"
SCREEN_H="${SCREEN_RES#*x}"
SCREEN_W="${SCREEN_W:-1920}"
SCREEN_H="${SCREEN_H:-1080}"
"$PROJ_DIR/sim_build/Track4_Sim/AutoDRIVE Simulator.x86_64" -screen-fullscreen 1 -screen-width "${SCREEN_W}" -screen-height "${SCREEN_H}" -screen-quality Ultra >/dev/null 2>&1 &
sleep 3

echo "[3/4] Starting Stage 5 Rosbag2 Recorder (${BAG_NAME})..."
(
    cd "$PROJ_DIR"
    source /opt/ros/humble/setup.bash
    ./05_rosbag/record_dual_bag.sh "${BAG_NAME}"
) >/dev/null 2>&1 &
sleep 1

echo "[4/4] Starting Dual-Car Controller & Terminal Telemetry (${TEST_LABEL})..."
cd "$PROJ_DIR"
source /opt/ros/humble/setup.bash
ros2 launch ./04_controller/dual_car_race.launch.py \
    "race_mode:=${RACE_MODE}" \
    "target_laps:=${TARGET_LAPS}" \
    "bag_path:=${BAG_PATH}"
