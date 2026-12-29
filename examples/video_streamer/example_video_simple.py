"""
Video example: sends the videos and pictures in a folder to the brain's vision,
again and again. Press Ctrl+C to stop.

FEAGI must already be running. The files come from the assets folder next to
this program. To use another folder, set FEAGI_ASSETS_DIR.
"""

import logging
import os
import sys
import time
from pathlib import Path

from feagi.agent import VideoStreamAgent
from feagi.pns import brain_input

FEAGI_HOST = os.environ.get("FEAGI_HOST", "127.0.0.1")
FEAGI_PORT = int(os.environ.get("FEAGI_PORT", "7446"))

PICTURE_TYPES = (".jpg", ".jpeg", ".png", ".bmp", ".tiff", ".tif", ".gif")
VIDEO_TYPES = (".mp4", ".m4v", ".avi", ".mov", ".mkv", ".webm", ".wmv", ".flv")
PICTURE_SECONDS = 5


def send_still_picture(agent: VideoStreamAgent) -> None:
    """
    Send a picture for a few seconds. The camera input normally sends only what
    changes. A still picture doesn't change, so that is turned off while the
    picture is sent.
    """
    cache, group, channel = brain_input._cache, agent.camera.group_id, agent.camera.channel
    stages = [cache.sensor_segmented_vision_get_single_stage_properties(group, channel, i) for i in range(3)]
    cache.sensor_segmented_vision_replace_all_stages(group, channel, [stages[0], stages[2]])
    try:
        for _, picture in agent.stream(max_frames=1, progress_interval=0, pace_by_fps=False):
            for _ in range(PICTURE_SECONDS * 30):
                agent.camera.set_frame(picture)
                brain_input.send()
                time.sleep(1 / 30)
    finally:
        cache.sensor_segmented_vision_replace_all_stages(group, channel, stages)


def main() -> None:
    logging.basicConfig(level=logging.INFO, format="%(message)s")
    folder = Path(os.environ.get("FEAGI_ASSETS_DIR") or Path(__file__).resolve().parent / "assets")
    files = sorted(p for p in folder.glob("*") if p.suffix.lower() in PICTURE_TYPES + VIDEO_TYPES)
    if not files:
        sys.exit(f"No videos or pictures in {folder}. Add some files, or set FEAGI_ASSETS_DIR to another folder.")

    agent = VideoStreamAgent(str(files[0]), agent_id="video_streamer")
    agent.start(feagi_host=FEAGI_HOST, feagi_port=FEAGI_PORT)  # raises if FEAGI doesn't answer
    try:
        while True:
            for path in files:
                print(f"Sending {path.name}")
                agent.video_path = path
                agent._detect_video_properties()
                if path.suffix.lower() in PICTURE_TYPES:
                    send_still_picture(agent)
                else:
                    for _ in agent.stream(progress_interval=0):
                        pass
    except KeyboardInterrupt:
        print("\nStopping.")
    finally:
        agent.stop()


if __name__ == "__main__":
    main()
