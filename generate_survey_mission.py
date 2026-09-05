#!/usr/bin/env python3
"""
Generates a photogrammetry-style coverage mission:
 - An orbit loop around each building (multiple angles needed for 3D mesh reconstruction)
 - A high-altitude grid pass over the whole area (nadir/top-down coverage)
 - Camera trigger commands so ArduPilot logs a CAM event (with GPS position) at each shot

Output: mission.waypoints (QGC WPL 110 format, loadable in MAVProxy with `wp load mission.waypoints`)
"""

import math

HOME_LAT = -35.363262
HOME_LON = 149.165237

# Approximate building positions relative to home, taken from city_survey_v2.sdf poses (x=East, y=North in meters)
BUILDINGS = [
    {"name": "building_1", "x": 15,  "y": 10,  "height": 20},
    {"name": "building_2", "x": -15, "y": 10,  "height": 15},
    {"name": "building_3", "x": 0,   "y": -20, "height": 30},
    {"name": "building_4", "x": 20,  "y": -15, "height": 10},
    {"name": "building_5", "x": -25, "y": -25, "height": 24},
]

METERS_PER_DEG_LAT = 111320.0

def meters_per_deg_lon(lat_deg):
    return 111320.0 * math.cos(math.radians(lat_deg))

def offset_latlon(lat, lon, north_m, east_m):
    dlat = north_m / METERS_PER_DEG_LAT
    dlon = east_m / meters_per_deg_lon(lat)
    return lat + dlat, lon + dlon

waypoints = []

def add_wp(lat, lon, alt, command=16, param1=0, param2=0, param3=0, param4=0, frame=3):
    """command 16 = MAV_CMD_NAV_WAYPOINT, frame 3 = relative altitude"""
    waypoints.append((frame, command, param1, param2, param3, param4, lat, lon, alt))

def add_cam_trigger_distance(distance_m):
    """command 206 = MAV_CMD_DO_SET_CAM_TRIGG_DIST -> triggers camera every N meters of travel"""
    waypoints.append((3, 206, distance_m, 0, 0, 0, 0, 0, 0))

def add_takeoff(alt):
    waypoints.append((3, 22, 0, 0, 0, 0, HOME_LAT, HOME_LON, alt))

def add_rtl():
    waypoints.append((3, 20, 0, 0, 0, 0, 0, 0, 0))

# --- Mission start ---
add_takeoff(25)

# Trigger camera automatically every 3 meters of flight for dense photogrammetry overlap
add_cam_trigger_distance(3)

# 1) High-altitude grid pass (nadir/top-down coverage of whole city block)
grid_alt = 35
grid_extent = 40  # meters, half-width of survey area
grid_spacing = 15
y = -grid_extent
direction = 1
while y <= grid_extent:
    x_start, x_end = (-grid_extent, grid_extent) if direction == 1 else (grid_extent, -grid_extent)
    lat1, lon1 = offset_latlon(HOME_LAT, HOME_LON, y, x_start)
    lat2, lon2 = offset_latlon(HOME_LAT, HOME_LON, y, x_end)
    add_wp(lat1, lon1, grid_alt)
    add_wp(lat2, lon2, grid_alt)
    y += grid_spacing
    direction *= -1

# 2) Orbit around each building at multiple heights/radii for oblique-angle coverage
#    (this is what actually lets photogrammetry reconstruct building facades, not just roofs)
for b in BUILDINGS:
    for alt_offset, radius in [(5, 12), (0, 18)]:
        orbit_alt = b["height"] + alt_offset + 5
        n_points = 8
        for i in range(n_points + 1):  # +1 to close the loop
            angle = 2 * math.pi * i / n_points
            ox = b["x"] + radius * math.cos(angle)
            oy = b["y"] + radius * math.sin(angle)
            lat, lon = offset_latlon(HOME_LAT, HOME_LON, oy, ox)
            add_wp(lat, lon, orbit_alt)

# 3) Return home and land
add_rtl()

# --- Write QGC WPL 110 file ---
with open("mission.waypoints", "w") as f:
    f.write("QGC WPL 110\n")
    # Home position as seq 0
    f.write(f"0\t1\t0\t16\t0\t0\t0\t0\t{HOME_LAT}\t{HOME_LON}\t0\t1\n")
    for i, (frame, cmd, p1, p2, p3, p4, lat, lon, alt) in enumerate(waypoints, start=1):
        f.write(f"{i}\t0\t{frame}\t{cmd}\t{p1}\t{p2}\t{p3}\t{p4}\t{lat}\t{lon}\t{alt}\t1\n")

print(f"Mission written to mission.waypoints with {len(waypoints)} waypoints "
      f"(grid pass + orbits around {len(BUILDINGS)} buildings)")
