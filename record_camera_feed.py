#!/usr/bin/env python3
"""
Subscribes directly to the drone-mounted Gazebo camera image topic.  This is
the simulated equivalent of saving frames from a camera connected to a
computer onboard the drone: it does not depend on the desktop, Wayland, or the
Gazebo GUI being visible.

If the model/topic name changes, confirm it while Gazebo is running with:

    gz topic -l | grep -i camera

Run manually with:

    python3 record_camera_feed.py [output_dir] [output_video]
"""

import sys
import os
import time
import subprocess
import binascii
import struct
import zlib

from gz.transport import Node
from gz.msgs.image_pb2 import Image

# Update only if `gz topic -l | grep -i camera` reports a different camera.
IMAGE_TOPIC = "/world/city_survey/model/iris_with_gimbal/model/gimbal/link/pitch_link/sensor/camera/image"

OUTPUT_DIR = sys.argv[1] if len(sys.argv) > 1 else "survey_frames"
OUTPUT_VIDEO = sys.argv[2] if len(sys.argv) > 2 else "survey_video.mp4"

frame_count = 0


def _png_chunk(chunk_type, payload):
    """Build one PNG chunk using only the Python standard library."""
    checksum = binascii.crc32(chunk_type + payload) & 0xffffffff
    return struct.pack(">I", len(payload)) + chunk_type + payload + struct.pack(">I", checksum)


def write_rgb_png(filename, width, height, rgb_data):
    """Write an RGB8 Gazebo Image message as a lossless PNG."""
    stride = width * 3
    scanlines = b"".join(
        b"\x00" + rgb_data[offset:offset + stride]
        for offset in range(0, len(rgb_data), stride)
    )
    header = struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)
    with open(filename, "wb") as png:
        png.write(b"\x89PNG\r\n\x1a\n")
        png.write(_png_chunk(b"IHDR", header))
        png.write(_png_chunk(b"IDAT", zlib.compress(scanlines, level=3)))
        png.write(_png_chunk(b"IEND", b""))

def image_callback(msg):
    """msg is a gz.msgs.Image protobuf: has width, height, pixel_format_type, data (bytes)."""
    global frame_count
    try:
        width = msg.width
        height = msg.height
        raw = bytes(msg.data)

        # The configured Gazebo camera sensor publishes 3-channel RGB8.
        expected_size = width * height * 3
        if len(raw) != expected_size:
            print(f"Unexpected buffer size ({len(raw)}, expected {expected_size}) "
                  f"— check camera pixel format in the SDF and adjust this script.")
            return

        filename = os.path.join(OUTPUT_DIR, f"frame_{frame_count:05d}.png")
        write_rgb_png(filename, width, height, raw)
        frame_count += 1
        if frame_count % 30 == 0:
            print(f"Saved {frame_count} frames so far...")
    except Exception as e:
        print(f"Error processing frame: {e}")

def main():
    os.makedirs(OUTPUT_DIR, exist_ok=True)
    node = Node()

    print(f"Subscribing to drone camera topic: {IMAGE_TOPIC}")
    subscribed = node.subscribe(Image, IMAGE_TOPIC, image_callback)
    if not subscribed:
        print("ERROR: failed to subscribe. Check the topic name with: gz topic -l | grep -i camera")
        sys.exit(1)

    print(f"Recording frames into {OUTPUT_DIR}/  (Ctrl+C to stop and build the video)")
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        pass

    print(f"Stopped. {frame_count} frames captured. Combining into {OUTPUT_VIDEO} with ffmpeg...")
    if frame_count == 0:
        print("ERROR: no camera frames were received; video was not created.")
        sys.exit(1)

    subprocess.run([
        "ffmpeg", "-y", "-framerate", "30",
        "-i", os.path.join(OUTPUT_DIR, "frame_%05d.png"),
        "-c:v", "libx264", "-preset", "ultrafast", "-pix_fmt", "yuv420p",
        "-movflags", "+faststart", OUTPUT_VIDEO
    ], check=True)
    print(f"Video saved as {OUTPUT_VIDEO}")

if __name__ == "__main__":
    main()
