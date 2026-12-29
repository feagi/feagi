"""
Intel RealSense example: sends the camera's color picture and depth map to the
brain. Press Ctrl+C to stop.

FEAGI must already be running. Install pyrealsense2 first, then set:

    FEAGI_DEPTH_LEVELS      number of depth steps, 2 or more, for example 256
    FEAGI_RGBD_MAX_DEPTH_M  farthest distance in meters, for example 6.0. Anything farther counts as this distance.
"""

import os

import numpy as np

from feagi.pns import brain_output

FEAGI_HOST = os.environ.get("FEAGI_HOST", "127.0.0.1")
FEAGI_PORT = int(os.environ.get("FEAGI_PORT", "7446"))


def depth_to_plane(depth_raw: np.ndarray, depth_scale: float, depth_levels: int, max_depth_m: float) -> np.ndarray:
    """Turn the camera's depth values into 0 to 1, in steps. 0 means nothing was measured."""
    share = np.clip(depth_raw.astype(np.float32) * depth_scale / max_depth_m, 0.0, 1.0)
    plane = ((np.rint(share * (depth_levels - 1)) + 1.0) / depth_levels).astype(np.float32)
    plane[depth_raw == 0] = 0.0
    return plane


def main() -> None:
    depth_levels = int(os.environ.get("FEAGI_DEPTH_LEVELS", "0"))
    max_depth_m = float(os.environ.get("FEAGI_RGBD_MAX_DEPTH_M", "0"))
    if depth_levels < 2 or max_depth_m <= 0.0:
        raise SystemExit("Set FEAGI_DEPTH_LEVELS (2 or more) and FEAGI_RGBD_MAX_DEPTH_M (more than 0).")
    try:
        import pyrealsense2 as rs
    except ImportError as error:
        raise SystemExit("This example needs pyrealsense2. Install it with: pip install pyrealsense2") from error

    pipeline = rs.pipeline()
    streams = rs.config()
    streams.enable_stream(rs.stream.color, rs.format.rgb8)
    streams.enable_stream(rs.stream.depth)
    device = pipeline.start(streams).get_device()
    try:
        depth_scale = float(device.first_depth_sensor().get_depth_scale())
        serial = device.get_info(rs.camera_info.serial_number)
        to_color = rs.align(rs.stream.color)  # makes the depth map match the picture
        first = to_color.process(pipeline.wait_for_frames())
        height, width = np.asanyarray(first.get_color_frame().get_data()).shape[:2]

        brain_output.configure(feagi_host=FEAGI_HOST, feagi_port=FEAGI_PORT, agent_name="rgbd_realsense_example")
        groups = brain_output.register_rgbd_sensor_pair(
            rgb_group=0,
            depth_group=1,
            rgb_resolution_xy=(width, height),
            depth_resolution_xy=(width, height),
            bundle_id=f"realsense_{serial}",
        )
        brain_output.connect()

        print("Sending camera pictures and depth maps. Press Ctrl+C to stop.")
        while True:
            frames = to_color.process(pipeline.wait_for_frames())
            color, depth = frames.get_color_frame(), frames.get_depth_frame()
            if not color or not depth:
                continue
            brain_output.write_rgbd_tick(
                rgb_group=groups["Vision"],
                depth_group=groups["DepthMap"],
                channel_index=0,
                frame_rgb=np.asanyarray(color.get_data()),
                depth_map_xy=depth_to_plane(np.asanyarray(depth.get_data()), depth_scale, depth_levels, max_depth_m),
            )
            brain_output.flush_sensory_bytes()
    except KeyboardInterrupt:
        print("\nStopping.")
    finally:
        brain_output.disconnect()
        pipeline.stop()


if __name__ == "__main__":
    main()
