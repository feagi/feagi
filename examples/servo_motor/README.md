# Servo motor example

The brain moves three servos: head (0 to 180 degrees), arm (0 to 270) and tilt (-90 to 90).

You need Python 3.10 or newer and the packages in `requirements.txt`.

## Run

1. Start FEAGI.
2. In `example_servo_motor.py`, set `START_ANGLES` to where your servos are now. A wrong value makes a servo jump.
3. Put your hardware code in `set_servo()`.
4. Run `python example_servo_motor.py`.
5. Check the servos, then press Enter. Only then may the brain move them.

After a short gap the brain goes on moving the servos. If FEAGI was restarted, the program asks you again.

A new motor area stays silent until you wire it in the brain. To do that, open Brain Visualizer with `feagi bv start` and connect a brain area to the motor area. It comes with `pip install feagi`. Until then the servos don't move.

If FEAGI runs on another computer, set `FEAGI_HOST`, and `FEAGI_PORT` if it isn't 7446. On that computer, set `bind_host` and `advertised_host` under `[api]` and `[zenoh]` in FEAGI's configuration. Open FEAGI only to a network you trust.
