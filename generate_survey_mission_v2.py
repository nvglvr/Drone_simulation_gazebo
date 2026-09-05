#!/usr/bin/env python3
"""
Generates a compact 30-item photogrammetry-style coverage mission: a grid pass
and four drone-camera viewpoints around each building, visited in efficient
nearest-neighbor order.

Usage:
    python3 generate_survey_mission_v2.py [output_path]
    (output_path defaults to "mission.waypoints" in the current directory)
"""

import sys
import math

HOME_LAT = -35.363262
HOME_LON = 149.165237

BUILDINGS = [
    {"name": "building_1", "x": 15,  "y": 10,  "height": 20},
    {"name": "building_2", "x": -15, "y": 10,  "height": 15},
    {"name": "building_3", "x": 0,   "y": -20, "height": 30},
    {"name": "building_4", "x": 20,  "y": -15, "height": 10},
    {"name": "building_5", "x": -25, "y": -25, "height": 24},
]

# This is the number of MAVLink mission commands, excluding QGroundControl's
# mandatory home-position row at index 0.
MISSION_ITEM_COUNT = 30

METERS_PER_DEG_LAT = 111320.0

def meters_per_deg_lon(lat_deg):
    return 111320.0 * math.cos(math.radians(lat_deg))

def offset_latlon(lat, lon, north_m, east_m):
    dlat = north_m / METERS_PER_DEG_LAT
    dlon = east_m / meters_per_deg_lon(lat)
    return lat + dlat, lon + dlon

def nearest_neighbor_order(buildings, start=(0, 0)):
    remaining = buildings.copy()
    ordered = []
    current = start
    while remaining:
        nearest = min(remaining, key=lambda b: (b["x"] - current[0])**2 + (b["y"] - current[1])**2)
        ordered.append(nearest)
        current = (nearest["x"], nearest["y"])
        remaining.remove(nearest)
    return ordered

def generate(output_path):
    waypoints = []

    def add_wp(lat, lon, alt):
        waypoints.append((3, 16, 0, 0, 0, 0, lat, lon, alt))

    def add_cam_trigger_distance(distance_m):
        waypoints.append((3, 206, distance_m, 0, 0, 0, 0, 0, 0))

    def add_takeoff(alt):
        waypoints.append((3, 22, 0, 0, 0, 0, HOME_LAT, HOME_LON, alt))

    def add_rtl():
        waypoints.append((3, 20, 0, 0, 0, 0, 0, 0, 0))

    MARGIN = 8
    xs = [b["x"] for b in BUILDINGS]
    ys = [b["y"] for b in BUILDINGS]
    x_min, x_max = min(xs) - MARGIN, max(xs) + MARGIN
    y_min, y_max = min(ys) - MARGIN, max(ys) + MARGIN

    print(f"Survey area constrained to x:[{x_min}, {x_max}]  y:[{y_min}, {y_max}]")

    ordered_buildings = nearest_neighbor_order(BUILDINGS)

    add_takeoff(25)
    add_cam_trigger_distance(3)

    grid_alt = 35
    # Three lawnmower rows = six compact overhead survey viewpoints.
    grid_spacing = 24
    y = y_min
    direction = 1
    while y <= y_max:
        x_start, x_end = (x_min, x_max) if direction == 1 else (x_max, x_min)
        lat1, lon1 = offset_latlon(HOME_LAT, HOME_LON, y, x_start)
        lat2, lon2 = offset_latlon(HOME_LAT, HOME_LON, y, x_end)
        add_wp(lat1, lon1, grid_alt)
        add_wp(lat2, lon2, grid_alt)
        y += grid_spacing
        direction *= -1

    # Four cardinal views per building give facade coverage without the
    # previous 18-point double-orbit at every building.
    for b in ordered_buildings:
        orbit_alt = b["height"] + 10
        radius = 15
        for i in range(4):
            angle = 2 * math.pi * i / 4
            ox = b["x"] + radius * math.cos(angle)
            oy = b["y"] + radius * math.sin(angle)
            lat, lon = offset_latlon(HOME_LAT, HOME_LON, oy, ox)
            add_wp(lat, lon, orbit_alt)

    # Stop distance triggering before returning home.
    add_cam_trigger_distance(0)
    add_rtl()

    if len(waypoints) != MISSION_ITEM_COUNT:
        raise RuntimeError(
            f"Expected {MISSION_ITEM_COUNT} mission items, generated {len(waypoints)}"
        )

    with open(output_path, "w") as f:
        f.write("QGC WPL 110\n")
        f.write(f"0\t1\t0\t16\t0\t0\t0\t0\t{HOME_LAT}\t{HOME_LON}\t0\t1\n")
        for i, (frame, cmd, p1, p2, p3, p4, lat, lon, alt) in enumerate(waypoints, start=1):
            f.write(f"{i}\t0\t{frame}\t{cmd}\t{p1}\t{p2}\t{p3}\t{p4}\t{lat}\t{lon}\t{alt}\t1\n")

    print(f"Mission written to {output_path} with {len(waypoints)} waypoints, "
          f"visiting buildings in order: {[b['name'] for b in ordered_buildings]}")

if __name__ == "__main__":
    out = sys.argv[1] if len(sys.argv) > 1 else "mission.waypoints"
    generate(out)
