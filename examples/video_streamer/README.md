# Video and depth camera examples

| Program | What it sends to the brain |
|---------|----------------------------|
| `example_video_simple.py` | Videos and pictures from a folder |
| `example_rgbd_pair.py` | A color picture and a depth map, both made up |
| `example_rgbd_realsense.py` | The color picture and depth map of an Intel RealSense camera |

You need Python 3.10 or newer and the packages in `requirements.txt`.

## Run

Start FEAGI first. Then, from this folder:

```bash
python example_video_simple.py
python example_rgbd_pair.py
FEAGI_DEPTH_LEVELS=256 FEAGI_RGBD_MAX_DEPTH_M=6.0 python example_rgbd_realsense.py
```

On Windows PowerShell, set them first: `$env:FEAGI_DEPTH_LEVELS=256; $env:FEAGI_RGBD_MAX_DEPTH_M=6.0`

The video example plays every video and picture in `assets/`. Set `FEAGI_ASSETS_DIR` to use another folder.

The RealSense example also needs `pip install pyrealsense2`.

The depth of a pixel lands at the same place in the brain as its color. A 320x240 camera gets a depth area 320 wide
and 240 high.

If FEAGI runs on another computer, set `FEAGI_HOST`, and `FEAGI_PORT` if it isn't 7446. On that computer, set `bind_host` and `advertised_host` under `[api]` and `[zenoh]` in FEAGI's configuration. Open FEAGI only to a network you trust.
