"""
Depth camera example: sends a color picture and a depth map of the same size to
the brain. Press Ctrl+C to stop.

FEAGI must already be running. The picture and the depth map are made up:
replace get_rgb_frame() and get_depth_plane() with your camera code.
"""

import os
import time

import numpy as np

from feagi.pns import brain_output

FEAGI_HOST = os.environ.get("FEAGI_HOST", "127.0.0.1")
FEAGI_PORT = int(os.environ.get("FEAGI_PORT", "7446"))
WIDTH, HEIGHT = 320, 240


def get_rgb_frame() -> np.ndarray:
    """A color picture, (height, width, 3), uint8."""
    frame = np.zeros((HEIGHT, WIDTH, 3), dtype=np.uint8)
    frame[:, :, 1] = 180
    return frame


def get_depth_plane() -> np.ndarray:
    """A depth map, (height, width), from 0 to 1. 0 means nothing was measured."""
    return np.full((HEIGHT, WIDTH), 0.2, dtype=np.float32)


def main() -> None:
    brain_output.configure(feagi_host=FEAGI_HOST, feagi_port=FEAGI_PORT, agent_name="rgbd_pair_example")
    groups = brain_output.register_rgbd_sensor_pair(
        rgb_group=0,
        depth_group=1,
        rgb_resolution_xy=(WIDTH, HEIGHT),
        depth_resolution_xy=(WIDTH, HEIGHT),
        bundle_id="front_rgbd",
    )
    brain_output.connect()

    print("Sending pictures and depth maps. Press Ctrl+C to stop.")
    try:
        while True:
            brain_output.write_rgbd_tick(
                rgb_group=groups["Vision"],
                depth_group=groups["DepthMap"],
                channel_index=0,
                frame_rgb=get_rgb_frame(),
                depth_map_xy=get_depth_plane(),
            )
            brain_output.flush_sensory_bytes()
            time.sleep(1 / 15)
    except KeyboardInterrupt:
        print("\nStopping.")
    finally:
        brain_output.disconnect()


if __name__ == "__main__":
    main()
