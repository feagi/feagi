# Simple robot example

A camera (640x480) and a distance sensor (0 to 400 cm) go to the brain. The brain moves a head servo and two wheels.
The sensor values are made up, so you can run it without a robot.

You need Python 3.10 or newer and the packages in `requirements.txt`.

## Run

1. Start FEAGI.
2. In `example_simple_robot.py`, set `HEAD_START_ANGLE` to where your head servo is now. A wrong value makes it jump.
3. Put your hardware code in `set_head()` and `set_wheels()`.
4. Run `python example_simple_robot.py`.
5. Check the robot, then press Enter. Only then may the brain move it.

While FEAGI is away the program stops the wheels. After a short gap the brain goes on moving the robot. If FEAGI was restarted, the program asks you again.

A new motor area stays silent until you wire it in the brain. To do that, open Brain Visualizer with `feagi bv start` and connect a brain area to the motor area. It comes with `pip install feagi`. Until then the motors don't move.

If FEAGI runs on another computer, set `FEAGI_HOST`, and `FEAGI_PORT` if it isn't 7446. On that computer, set `bind_host` and `advertised_host` under `[api]` and `[zenoh]` in FEAGI's configuration. Open FEAGI only to a network you trust.
