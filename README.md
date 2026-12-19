# Autonomous Drone Survey — ArduPilot SITL + Gazebo

## 🎥 Demo
[![Drone Simulation Demo](https://img.youtube.com/vi/9sdASTUyidY/maxresdefault.jpg)](https://youtu.be/9sdASTUyidY)

A fully autonomous aerial **photogrammetry / survey** pipeline that flies a simulated
multirotor over a small city, captures the drone's onboard gimbal-camera feed, and
produces video + GPS-tagged imagery — end to end, in simulation, with a clean path to
real **Raspberry Pi + Pixhawk** hardware.

Built for **Smart India Hackathon (Problem Statement 158)**.

One command — `./run_full_demo.sh` — cleans up, launches the simulator and flight
controller, generates a survey mission, arms and flies it fully autonomously, records
the camera, and encodes the result.

---

## What it does

1. Launches a **Gazebo** city world and **ArduCopter SITL** (a simulated flight controller — the same firmware that runs on a real Pixhawk).
2. Generates a photogrammetry survey mission (a top-down grid pass + viewpoints around every building).
3. Uploads the mission over **MAVLink**, arms, takes off, and flies it **fully autonomously** in `AUTO` mode.
4. Records the **drone's gimbal camera** feed frame by frame and encodes it to MP4.
5. Pulls the **GPS-tagged camera-trigger log** from ArduPilot's dataflash log, so every photo has a position.

Because it talks plain MAVLink to a standard ArduPilot firmware and reads a standard
Gazebo camera topic, the same logic moves onto real hardware with minimal changes
(see [Path to hardware](#path-to-hardware)).

---

## Pipeline

```
        ┌─────────────────────────────────────────────────────────┐
        │  Gazebo  —  city_survey world + iris_with_gimbal drone    │
        │            (physics, buildings, camera sensor)            │
        └───────────────┬───────────────────────┬──────────────────┘
             camera images │                     │ flight dynamics
          (gz-transport topic)                   │ (JSON model link)
                        │                         ▼
                        │              ┌────────────────────────┐
                        │              │   ArduCopter SITL       │
                        │              │  (simulated Pixhawk)    │
                        │              └───────────┬────────────┘
                        │                          │ MAVLink (UDP :14550)
                        ▼                          ▼
        ┌───────────────────────────┐   ┌──────────────────────────────┐
        │  record_camera_feed.py    │   │  run_autonomous_survey.py     │
        │  RGB8 frames → PNG → MP4  │   │  upload mission, arm, takeoff,│
        │  (ffmpeg)                 │   │  AUTO, monitor to landing     │
        └───────────────────────────┘   └──────────────┬───────────────┘
                                                        │ dataflash .bin
                                                        ▼
                                          GPS-tagged CAM positions (mavlogdump)
```

All of this is orchestrated by **`run_full_demo.sh`** in an 8-step sequence.

---

## Repository layout

| Path | Purpose |
|------|---------|
| `run_full_demo.sh` | One-shot orchestrator: cleanup → Gazebo → SITL → heartbeat check → generate mission → record camera → fly → finalize video → extract frames + GPS-tagged camera log. |
| `generate_survey_mission_v2.py` | **Current** mission generator — a compact 30-item photogrammetry mission (grid pass + 4 cardinal viewpoints per building, buildings ordered nearest-neighbor). Outputs `QGC WPL 110`. |
| `generate_survey_mission.py` | Original, denser mission (grid pass + double orbit around each building, ~104 items). |
| `run_autonomous_survey.py` | Connects to SITL, uploads the mission, arms, takes off to 25 m, switches to `AUTO`, monitors mission progress until the vehicle lands and disarms, then writes a flight summary. |
| `record_camera_feed.py` | Subscribes to the Gazebo gimbal-camera image topic and writes each RGB8 frame as a PNG using **only the Python standard library** (no Pillow/OpenCV needed), then encodes an MP4 with `ffmpeg` on stop. |
| `city_survey_v2.sdf` | The Gazebo world (see below). |
| `mission.waypoints` | Example generated mission (30 items, `QGC WPL 110`) for reference. |
| `requirements.txt` | Python dependencies. |

Generated per-run output (`frames/`, `logs/`, `missions/`, telemetry logs) is
**git-ignored** — it is recreated every run. The demo MP4 in `videos/` is kept as a
showcase.

---

## The simulated world (`city_survey_v2.sdf`)

A compact urban block designed to exercise aerial survey and vision tasks:

- **5 buildings**, heights 10–30 m, with contrasting facades and window bands — good targets for facade photogrammetry.
- A **runway and road network** with painted lane markings.
- **4 parked cars** and **5 pedestrian figures** in varied colors — objects for detection / mapping tasks.
- An **`iris_with_gimbal`** quadrotor carrying a gimbal-mounted RGB camera.

---

## The survey mission (`generate_survey_mission_v2.py`)

A photogrammetry-friendly flight path:

- **Lawnmower grid pass** at 35 m for nadir / top-down coverage of the whole block.
- **4 cardinal viewpoints** around each building for oblique / facade coverage.
- **`DO_SET_CAM_TRIGG_DIST` = 3 m**, so ArduPilot logs a `CAM` event (with GPS) every 3 m of travel — dense, evenly-spaced overlap.
- Buildings visited in **nearest-neighbor order** to keep the path short.
- Output in **`QGC WPL 110`** format (loadable in MAVProxy with `wp load`, or in QGroundControl).

```bash
python3 generate_survey_mission_v2.py mission.waypoints
```

---

## Requirements

**System components** (not installable via pip):

- Ubuntu 20.04 / 22.04
- [ArduPilot](https://ardupilot.org/dev/docs/building-setup-linux.html) SITL — `sim_vehicle.py` for ArduCopter
- [Gazebo](https://gazebosim.org/) (`gz sim`) + the [`ardupilot_gazebo`](https://github.com/ArduPilot/ardupilot_gazebo) plugin and the `iris_with_gimbal` model
- `ffmpeg` and `xterm`

**Python:**

```bash
pip install -r requirements.txt
```

`requirements.txt` installs **`pymavlink`**. The camera recorder additionally imports the
**Gazebo Python bindings** (`gz.transport`, `gz.msgs`), which ship with your Gazebo
installation rather than from PyPI.

---

## Quick start

1. Install the system components above.
2. If your ArduPilot / `ardupilot_gazebo` live in non-standard locations, edit the two
   paths at the top of `run_full_demo.sh` (`ARDUPILOT_DIR`, `GZ_DIR`).
3. Run the whole pipeline:

```bash
./run_full_demo.sh
```

Outputs for each run are tagged with a timestamp and land in `videos/`,
`frames/run_<timestamp>/`, `missions/`, and `logs/` (flight summary + GPS-tagged camera
positions).

### Running the pieces individually

```bash
# 1. generate a mission
python3 generate_survey_mission_v2.py mission.waypoints

# 2. fly a mission against an already-running SITL
python3 run_autonomous_survey.py mission.waypoints udp:127.0.0.1:14550 logs

# 3. record the camera while the sim is running
python3 record_camera_feed.py frames/manual out.mp4
```

---

## Results (sample run)

From the committed demo run:

- **Mission:** 104 waypoints (grid + per-building orbits), flown fully autonomously in `AUTO`.
- **Duration:** ~8 min 18 s (takeoff → survey → return-to-launch → land, auto-disarm detected).
- **Imagery:** ~4,800–5,000 gimbal-camera frames captured per run.
- **Video:** `videos/recorded_*.mp4` (~12 MB, 30 fps) — see the repo.
- **Geotags:** per-shot GPS positions extracted from the ArduPilot `CAM` log.

---

## Path to hardware

The simulation was structured to transfer to a real drone (Raspberry Pi companion
computer + Pixhawk flight controller) with minimal changes:

- **Flight control:** swap the SITL UDP connection for the serial/UDP link to a real Pixhawk. It is the same MAVLink dialect, so `run_autonomous_survey.py` runs essentially unchanged.
- **Camera:** replace the Gazebo camera topic in `record_camera_feed.py` with the Pi/USB camera feed; the PNG→MP4 and frame-handling code stays the same.
- **Mission logic:** `generate_survey_mission_v2.py` is hardware-agnostic and runs unchanged.

Validating the full mission (takeoff → survey → land) in Gazebo first means the transition
to hardware is mostly a matter of changing connection strings and the camera source.

---

## Notes

- Home position uses the ArduPilot SITL default (`-35.363262, 149.165237`, the CMAC field near Canberra) — a standard public simulation location, not a real deployment site.
- `frames/`, `logs/`, `missions/`, `*.tlog`, and `mav.parm` are per-run artifacts and are git-ignored; re-run `run_full_demo.sh` to regenerate them.
