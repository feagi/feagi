"""
Servo motor example: the brain moves three servos.

FEAGI must already be running. The servos move only after you press Enter.
"""

import os
import signal
import time

from feagi.pns import brain_output
from feagi.pns.outputs import ServoMotor

FEAGI_HOST = os.environ.get("FEAGI_HOST", "127.0.0.1")
FEAGI_PORT = int(os.environ.get("FEAGI_PORT", "7446"))

# Change these to where your servos really are now, in degrees.
# A wrong value makes a servo jump.
START_ANGLES = {"head": 90.0, "arm": 135.0, "tilt": 0.0}


def set_servo(name: str, angle: float) -> None:
    """Put your hardware code here (for example pigpio or an Adafruit library)."""


def _end(signum, frame) -> None:
    """SIGTERM ends the program as Ctrl+C does, with the same clean-up."""
    raise SystemExit(128 + signum)


def main() -> None:
    signal.signal(signal.SIGTERM, _end)
    servos = {
        "head": ServoMotor.register(range=(0, 180)),
        "arm": ServoMotor.register(range=(0, 270)),
        "tilt": ServoMotor.register(range=(-90, 90)),
    }
    brain_output.configure(feagi_host=FEAGI_HOST, feagi_port=FEAGI_PORT, agent_name="servo_motor_example")
    brain_output.connect()

    angles = dict(START_ANGLES)  # where the servos are
    lost = False
    ask = True  # A person allows motion: at the start, and when FEAGI was away and the permission is gone
    loop = 0
    try:
        while True:
            brain_output.receive()

            if not brain_output.is_registered():
                if not lost:
                    print("Lost FEAGI. The servos get no commands until it is back.")
                lost = True
            else:
                if brain_output.may_move():
                    ask = False
                    if lost:
                        # FEAGI is back and the brain may still move the servos. FEAGI may have forgotten where
                        # the servos are, so give them the last angles again. This is only right if the servos kept their power
                        # and nothing moved them.
                        brain_output.set_servo_start_positions(
                            {(servo.group_id, servo.channel): angles[name] for name, servo in servos.items()}
                        )
                elif lost:
                    ask = True
                lost = False
                # Not asked again during a pause: the permission is kept
                if ask and not brain_output.may_move():
                    brain_output.set_servo_start_positions(
                        {(servo.group_id, servo.channel): angles[name] for name, servo in servos.items()}
                    )
                    print(
                        "Check that the servos are at these angles now: "
                        + ", ".join(f"{n} {a:.0f}" for n, a in angles.items())
                        + ". If not, press Ctrl+C and correct START_ANGLES in this program."
                    )
                    input("Make sure nothing is in the way, then press Enter to let the brain move the servos: ")
                    if brain_output.allow_motion():
                        ask = False
                    else:
                        print("The brain can't move the servos yet. Check that FEAGI is running a brain, then try again.")

            for name, servo in servos.items():
                angle = servo.get_angle()
                if angle is not None:  # None: the brain commands nothing, so send nothing
                    set_servo(name, angle)
                    angles[name] = angle

            loop += 1
            if loop % 20 == 0:
                print("Servo angles: " + ", ".join(f"{n} {a:.1f}" for n, a in angles.items()))
            time.sleep(0.04)
    except (KeyboardInterrupt, EOFError):
        print("\nStopping.")
    finally:
        brain_output.disconnect()


if __name__ == "__main__":
    main()
