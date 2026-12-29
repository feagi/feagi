"""
Simple robot example: a camera and a distance sensor go to the brain, and the
brain moves a head servo and two wheels.

FEAGI must already be running. The motors move only after you press Enter.
The sensor values are made up: replace them with your hardware code.
"""

import os
import signal
import time

import numpy as np

from feagi.pns import brain_input, brain_output
from feagi.pns.inputs import Camera, Infrared
from feagi.pns.outputs import RotaryMotor, ServoMotor

FEAGI_HOST = os.environ.get("FEAGI_HOST", "127.0.0.1")
FEAGI_PORT = int(os.environ.get("FEAGI_PORT", "7446"))

# Change this to where your head servo really is now, in degrees.
# A wrong value makes the servo jump.
HEAD_START_ANGLE = 90.0


def set_head(angle: float) -> None:
    """Put your servo code here."""


def set_wheels(left: float, right: float) -> None:
    """
    Put your motor code here. Speeds are from -1 to 1, and 0 stops a wheel.
    If your motor board keeps the last speed when this program ends, set a timeout on the board.
    """


def _end(signum, frame) -> None:
    """SIGTERM ends the program as Ctrl+C does, with the same clean-up."""
    raise SystemExit(128 + signum)


def main() -> None:
    signal.signal(signal.SIGTERM, _end)
    camera = Camera.register(resolution=(640, 480))
    infrared = Infrared.register(min_distance=0.0, max_distance=400.0)
    head = ServoMotor.register(range=(0, 180))
    left_wheel = RotaryMotor.register(bidirectional=True)
    right_wheel = RotaryMotor.register(bidirectional=True)

    for connection in (brain_input, brain_output):
        connection.configure(feagi_host=FEAGI_HOST, feagi_port=FEAGI_PORT, agent_name="simple_robot_example")
    brain_input.connect()
    brain_output.connect()

    head_angle = HEAD_START_ANGLE  # where the head is
    lost = False
    ask = True  # A person allows motion: at the start, and when FEAGI was away and the permission is gone
    loop = 0
    try:
        while True:
            loop += 1
            camera.set_frame(np.random.randint(0, 255, (480, 640, 3), dtype=np.uint8))
            distance_cm = 200.0 + 100.0 * np.sin(loop * 0.1)
            infrared.set_distance(distance_cm)
            brain_input.send()
            brain_output.receive()

            if not brain_output.is_registered():
                if not lost:
                    print("Lost FEAGI. The wheels are stopped until it is back.")
                lost = True
                set_wheels(0.0, 0.0)
            else:
                if brain_output.may_move():
                    ask = False
                    if lost:
                        # FEAGI is back and the brain may still move the head. FEAGI may have forgotten where
                        # the head is, so give it the last angle again. This is only right if the servo kept its power
                        # and nothing moved it.
                        brain_output.set_servo_start_positions({(head.group_id, head.channel): head_angle})
                elif lost:
                    ask = True
                lost = False
                # Not asked again during a pause: the permission is kept
                if ask and not brain_output.may_move():
                    set_wheels(0.0, 0.0)
                    brain_output.set_servo_start_positions({(head.group_id, head.channel): head_angle})
                    print(
                        f"Check that the head servo is at {head_angle:.0f} degrees now. "
                        "If not, press Ctrl+C and correct HEAD_START_ANGLE in this program."
                    )
                    input(
                        "Make sure nothing is in the way and the robot can't drive off an edge. "
                        "Then press Enter to let the brain move it: "
                    )
                    if brain_output.allow_motion():
                        ask = False
                    else:
                        print("The brain can't move the motors yet. Check that FEAGI is running a brain, then try again.")

            angle = head.get_angle()
            if angle is not None:  # None: the brain commands nothing, so send nothing
                set_head(angle)
                head_angle = angle
            if brain_output.may_move():
                set_wheels(left_wheel.get_speed(), right_wheel.get_speed())
            else:
                set_wheels(0.0, 0.0)  # Not allowed yet, or paused

            if loop % 20 == 0:
                print(
                    f"Distance {distance_cm:.0f} cm, head {head_angle:.1f} degrees, "
                    f"wheels {left_wheel.get_speed():+.2f} {right_wheel.get_speed():+.2f}"
                )
            time.sleep(0.04)
    except (KeyboardInterrupt, EOFError):
        print("\nStopping.")
    finally:
        set_wheels(0.0, 0.0)
        brain_input.disconnect()
        brain_output.disconnect()


if __name__ == "__main__":
    main()
