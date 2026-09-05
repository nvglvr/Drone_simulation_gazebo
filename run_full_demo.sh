#!/usr/bin/env bash
# ============================================================
# run_full_demo.sh
#
# Runs the full autonomous drone survey pipeline:
#   1. Cleans up stale processes
#   2. Launches Gazebo in its OWN visible terminal window
#   3. Launches ArduCopter SITL in its OWN visible terminal window
#      (this fixes the "no heartbeat" issue caused by running
#       sim_vehicle.py backgrounded/non-interactively — its
#       run_in_terminal_window.sh wrapper needs a real terminal)
#   4. Generates the survey mission
#   5. Records the screen
#   6. Flies the mission fully autonomously
#   7. Extracts frames + pulls GPS-tagged camera log
#
# This script auto-detects its own folder as the project directory,
# so it works no matter where you put it (e.g. ~/sih_project).
# Only EDIT the two paths below if ardupilot / ardupilot_gazebo
# live somewhere non-standard.
# ============================================================
set -uo pipefail

# ---- EDIT THESE IF YOUR INSTALL PATHS DIFFER ----
ARDUPILOT_DIR="$HOME/ardupilot"
GZ_DIR="$HOME/ardupilot_gazebo"          # where the built plugin + models/worlds live
WORLD_FILE="city_survey_v2.sdf"
# --------------------------------------------------

# Project directory = wherever this script actually is (works from sih_project, etc.)
PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
TIMESTAMP=$(date +%Y%m%d_%H%M%S)

VIDEOS_DIR="$PROJECT_DIR/videos"
FRAMES_DIR="$PROJECT_DIR/frames/run_$TIMESTAMP"
LOGS_DIR="$PROJECT_DIR/logs"
MISSIONS_DIR="$PROJECT_DIR/missions"

VIDEO_FILE="$VIDEOS_DIR/recorded_$TIMESTAMP.mp4"
MISSION_FILE="$MISSIONS_DIR/mission_$TIMESTAMP.waypoints"
GZ_LOG="$LOGS_DIR/gz_sim_$TIMESTAMP.log"
CAMERA_LOG="$LOGS_DIR/drone_camera_$TIMESTAMP.log"
CAMERA_PID_FILE="$LOGS_DIR/drone_camera_$TIMESTAMP.pid"

mkdir -p "$VIDEOS_DIR" "$FRAMES_DIR" "$LOGS_DIR" "$MISSIONS_DIR"

# The drone-camera recorder writes PNGs from Gazebo's image topic and then
# finalizes its MP4 on SIGINT.  It runs in its own terminal/session, so the
# mission runner and camera processing do not contend for one terminal.
CAMERA_TERMINAL_PID=""
CAMERA_RECORDER_PID=""
stop_recording() {
    local status=0

    [ -n "$CAMERA_TERMINAL_PID" ] || return 0

    if [ -n "$CAMERA_RECORDER_PID" ] && kill -0 "$CAMERA_RECORDER_PID" 2>/dev/null; then
        echo "Finalizing drone-camera recording..."
        # Signal Python only. It stops subscribing, runs FFmpeg to finalize the
        # MP4, and exits normally. Do not interrupt that encoding step.
        kill -INT "$CAMERA_RECORDER_PID" 2>/dev/null || true
    fi

    echo "Waiting for drone-camera MP4 finalization..."
    wait "$CAMERA_TERMINAL_PID" || status=$?
    CAMERA_TERMINAL_PID=""
    CAMERA_RECORDER_PID=""
    rm -f "$CAMERA_PID_FILE"
    if [ "$status" -ne 0 ]; then
        echo "WARNING: camera recorder exited with status $status; inspect $CAMERA_LOG."
        return "$status"
    fi
}

# Covers mission failures, shell exits, and Ctrl+C. SIGKILL is deliberately
# never used because it would interrupt video finalization.
trap 'stop_recording || true' EXIT

echo "Project directory: $PROJECT_DIR"
echo "This run's outputs will be tagged: $TIMESTAMP"
echo ""

echo "=== [1/8] Cleaning up any stale processes ==="
pkill -9 -f arducopter    2>/dev/null
pkill -9 -f mavproxy      2>/dev/null
pkill -9 -f sim_vehicle   2>/dev/null
pkill -9 -f "gz sim"      2>/dev/null
sleep 2

echo "=== [2/8] Launching Gazebo in its own terminal window ==="
xterm -T "Gazebo - $WORLD_FILE" -e bash -c "
  export GZ_SIM_SYSTEM_PLUGIN_PATH=\"$GZ_DIR/build:\${GZ_SIM_SYSTEM_PLUGIN_PATH:-}\";
  export GZ_SIM_RESOURCE_PATH=\"$GZ_DIR/models:$GZ_DIR/worlds:\${GZ_SIM_RESOURCE_PATH:-}\";
  cd '$GZ_DIR';
  gz sim -v4 -r '$WORLD_FILE' 2>&1 | tee '$GZ_LOG';
  echo; echo 'Gazebo exited — press Enter to close this window.'; read
" &
echo "Gazebo window launching... waiting for it to finish loading."
sleep 10

echo "=== [3/8] Launching ArduCopter SITL in its own terminal window ==="
xterm -T "ArduCopter SITL" -e bash -c "
  export PATH=\"\$PATH:$ARDUPILOT_DIR/Tools/autotest\";
  cd '$ARDUPILOT_DIR/ArduCopter';
  sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --console --map;
  echo; echo 'SITL exited — press Enter to close this window.'; read
" &
echo "SITL window launching... waiting for it to boot (this can take ~20-30s on first build)."
sleep 25

echo "=== [4/8] Verifying SITL heartbeat before continuing ==="
python3 - <<PYEOF
from pymavlink import mavutil
import sys
for attempt in range(1, 4):
    print(f"Heartbeat check attempt {attempt}/3...")
    m = mavutil.mavlink_connection('udp:127.0.0.1:14550')
    if m.wait_heartbeat(timeout=20):
        print("Heartbeat OK.")
        sys.exit(0)
    m.close()
print("ERROR: no heartbeat after 3 attempts. Check the SITL terminal window for errors.")
sys.exit(1)
PYEOF
if [ $? -ne 0 ]; then
    echo "Aborting — SITL never came up. Leaving Gazebo/SITL windows open for you to inspect."
    exit 1
fi

echo "=== [5/8] Generating survey mission ==="
python3 "$PROJECT_DIR/generate_survey_mission_v2.py" "$MISSION_FILE"
if [ ! -f "$MISSION_FILE" ]; then
    echo "ERROR: mission file was not created. Aborting."
    exit 1
fi

echo "=== [6/8] Starting drone-mounted camera recording ==="
echo "Recording Gazebo camera topic into $FRAMES_DIR and $VIDEO_FILE"
# setsid makes $! a process-group leader, so stop_recording can signal the
# recorder even though it runs in its own visible terminal.
setsid xterm -T "Drone Camera Recording" -e bash -c "
  exec > >(tee '$CAMERA_LOG') 2>&1
  echo \$\$ > '$CAMERA_PID_FILE'
  exec python3 '$PROJECT_DIR/record_camera_feed.py' '$FRAMES_DIR' '$VIDEO_FILE'
" &
CAMERA_TERMINAL_PID=$!
for _ in {1..10}; do
    if [ -s "$CAMERA_PID_FILE" ]; then
        CAMERA_RECORDER_PID=$(<"$CAMERA_PID_FILE")
        break
    fi
    sleep 1
done
if [ -z "$CAMERA_RECORDER_PID" ]; then
    echo "ERROR: drone-camera recorder did not start. Check $CAMERA_LOG"
    exit 1
fi

echo "=== Flying the autonomous mission (blocks until landed) ==="
python3 "$PROJECT_DIR/run_autonomous_survey.py" "$MISSION_FILE" "udp:127.0.0.1:14550" "$LOGS_DIR"
FLY_STATUS=$?

echo "=== [7/8] Stopping drone-camera recording ==="
stop_recording || true

if [ $FLY_STATUS -ne 0 ]; then
    echo "WARNING: run_autonomous_survey.py exited with an error (status $FLY_STATUS). Check $LOGS_DIR"
fi

echo "=== [8/8] Verifying camera frames and pulling flight log ==="
if [ -f "$VIDEO_FILE" ]; then
    echo "Frames saved: $(find "$FRAMES_DIR" -maxdepth 1 -name 'frame_*.png' -type f | wc -l) images in $FRAMES_DIR"
else
    echo "WARNING: camera video file not found — recording may have failed. Check $CAMERA_LOG"
fi

LATEST_BIN=$(ls -t "$ARDUPILOT_DIR/logs"/*.bin 2>/dev/null | head -n1)
if [ -n "$LATEST_BIN" ]; then
    CAM_LOG="$LOGS_DIR/camera_positions_$TIMESTAMP.txt"
    python3 "$ARDUPILOT_DIR/modules/mavlink/pymavlink/tools/mavlogdump.py" --types CAM "$LATEST_BIN" > "$CAM_LOG"
    cp "$LATEST_BIN" "$LOGS_DIR/dataflash_$TIMESTAMP.bin"
    echo "Camera positions saved to $CAM_LOG"
    echo "Raw dataflash log copied to $LOGS_DIR/dataflash_$TIMESTAMP.bin"
else
    echo "WARNING: no .bin dataflash log found in $ARDUPILOT_DIR/logs/"
fi

echo ""
echo "============================================================"
echo " DONE  (run tag: $TIMESTAMP)"
echo " Video:             $VIDEO_FILE"
echo " Frames:            $FRAMES_DIR/"
echo " Mission file:      $MISSION_FILE"
echo " Camera positions:  $LOGS_DIR/camera_positions_$TIMESTAMP.txt"
echo " Flight summary:    $LOGS_DIR/flight_summary.txt"
echo " Gazebo log:        $GZ_LOG"
echo ""
echo " Gazebo and SITL are still running in their own terminal windows."
echo " Close those windows manually, or run:"
echo "   pkill -9 -f 'gz sim'; pkill -9 -f arducopter; pkill -9 -f mavproxy"
echo "============================================================"
