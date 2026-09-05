#!/usr/bin/env python3
"""
Fully autonomous survey flight:
 1. Connects to the running SITL instance (with retries — SITL can take a while to boot)
 2. Uploads the mission
 3. Arms, takes off, switches to AUTO
 4. Waits for the mission to complete
 5. Writes a short run summary log

Usage:
    python3 run_autonomous_survey.py [mission_file] [connection_string] [log_dir]
    Defaults: mission.waypoints, udp:127.0.0.1:14550, current directory
"""

import sys
import time
import datetime
from pymavlink import mavutil, mavwp

MISSION_FILE = sys.argv[1] if len(sys.argv) > 1 else "mission.waypoints"
CONNECTION_STRING = sys.argv[2] if len(sys.argv) > 2 else "udp:127.0.0.1:14550"
LOG_DIR = sys.argv[3] if len(sys.argv) > 3 else "."

def connect(retries=3, timeout_per_try=30):
    for attempt in range(1, retries + 1):
        print(f"Connecting to SITL at {CONNECTION_STRING} (attempt {attempt}/{retries})...")
        master = mavutil.mavlink_connection(CONNECTION_STRING)
        msg = master.wait_heartbeat(timeout=timeout_per_try)
        if msg is not None:
            print(f"Heartbeat received (system {master.target_system}, component {master.target_component})")
            return master
        print(f"No heartbeat within {timeout_per_try}s, retrying...")
        master.close()
    raise RuntimeError(
        f"Could not get a heartbeat from SITL after {retries} attempts. "
        "Check that Gazebo and sim_vehicle.py are actually running and connected "
        "(look at their terminal windows for errors)."
    )

def load_mission(master, filename):
    print(f"Loading mission from {filename}...")
    loader = mavwp.MAVWPLoader()
    loader.load(filename)
    master.waypoint_clear_all_send()
    master.waypoint_count_send(loader.count())
    for i in range(loader.count()):
        msg = master.recv_match(type=['MISSION_REQUEST'], blocking=True, timeout=10)
        if msg is None:
            raise RuntimeError("Timed out waiting for MISSION_REQUEST")
        master.mav.send(loader.wp(msg.seq))
    ack = master.recv_match(type=['MISSION_ACK'], blocking=True, timeout=10)
    print(f"Mission upload result: {ack}")
    return loader.count()

def set_mode(master, mode_name):
    mode_id = master.mode_mapping()[mode_name]
    master.mav.set_mode_send(
        master.target_system,
        mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
        mode_id
    )
    ack = master.recv_match(type='COMMAND_ACK', blocking=True, timeout=5)
    print(f"Set mode {mode_name}: {ack}")

def ensure_frame_params(master):
    """Safety net: some fresh EEPROM states reset FRAME_CLASS to 0, which blocks arming."""
    master.mav.param_request_read_send(master.target_system, master.target_component, b'FRAME_CLASS', -1)
    msg = master.recv_match(type='PARAM_VALUE', blocking=True, timeout=5)
    if msg and msg.param_id.strip('\x00') == 'FRAME_CLASS' and msg.param_value == 0:
        print("FRAME_CLASS is 0 — setting to 1 (Quad) and FRAME_TYPE to 1 (X)...")
        master.mav.param_set_send(master.target_system, master.target_component,
                                   b'FRAME_CLASS', 1, mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
        master.mav.param_set_send(master.target_system, master.target_component,
                                   b'FRAME_TYPE', 1, mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
        time.sleep(2)

def arm(master):
    print("Arming...")
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
        1, 0, 0, 0, 0, 0, 0
    )
    master.motors_armed_wait()
    print("Armed.")

def monitor_mission(master, poll_interval=5):
    print("Monitoring mission progress...")
    last_seq = -1
    while True:
        msg = master.recv_match(type=['MISSION_CURRENT', 'HEARTBEAT'], blocking=True, timeout=poll_interval)
        if msg is None:
            continue
        if msg.get_type() == 'MISSION_CURRENT' and msg.seq != last_seq:
            last_seq = msg.seq
            print(f"Now flying to waypoint #{msg.seq}")
        if msg.get_type() == 'HEARTBEAT':
            armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            if not armed and last_seq > 0:
                print("Disarmed — mission complete and landed.")
                break

def main():
    start_time = datetime.datetime.now()
    master = connect()
    ensure_frame_params(master)
    wp_count = load_mission(master, MISSION_FILE)

    set_mode(master, "GUIDED")
    arm(master)

    print("Taking off to 25m before starting mission...")
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0,
        0, 0, 0, 0, 0, 0, 25
    )
    time.sleep(15)

    print("Starting mission (AUTO mode)...")
    set_mode(master, "AUTO")
    monitor_mission(master)

    end_time = datetime.datetime.now()
    summary_path = f"{LOG_DIR}/flight_summary.txt"
    with open(summary_path, "w") as f:
        f.write(f"Mission file: {MISSION_FILE}\n")
        f.write(f"Waypoint count: {wp_count}\n")
        f.write(f"Start time: {start_time}\n")
        f.write(f"End time: {end_time}\n")
        f.write(f"Duration: {end_time - start_time}\n")
    print(f"Flight summary written to {summary_path}")
    print("Survey flight complete.")

if __name__ == "__main__":
    main()
