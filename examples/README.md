# FEAGI Python SDK examples

| Example | What it does |
|---------|--------------|
| `servo_motor/example_servo_motor.py` | The brain moves three servos |
| `simple_robot/example_simple_robot.py` | A camera and a distance sensor go to the brain, which moves a head servo and two wheels |
| `video_streamer/example_video_simple.py` | Sends videos and pictures to the brain |
| `video_streamer/example_rgbd_pair.py` | Sends a color picture and a depth map to the brain |
| `video_streamer/example_rgbd_realsense.py` | The same with an Intel RealSense camera |

## Run

You need Python 3.10 or newer. Install the packages in the example's `requirements.txt`.

Start FEAGI first. The examples don't start it. `feagi_configuration.toml` in this folder shows FEAGI's settings:

```bash
feagi start --config feagi_configuration.toml
```

Then run an example:

```bash
python servo_motor/example_servo_motor.py
```

The examples connect to FEAGI on this computer. If FEAGI runs on another computer, set `FEAGI_HOST`, and
`FEAGI_PORT` if it isn't 7446. On that computer, set `bind_host` and `advertised_host` under `[api]` and `[zenoh]` in FEAGI's configuration. Open FEAGI only to a network you trust.

## Motors

Motors move only after you press Enter. Before that, set the start angles in the program to where your servos are.

A new motor area stays silent until you wire it in the brain. To do that, open Brain Visualizer with `feagi bv start` and connect a brain area to the motor area. It comes with `pip install feagi`.
