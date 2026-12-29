"""
FEAGI Peripheral Nervous System (PNS)

- brain_input: sensors written as input objects (Camera, SmartImu, Infrared)
- brain_output: motors, and sensor values written one by one
- outputs: ServoMotor, RotaryMotor

A body moves only after ``brain_output.allow_motion()``, which a person decides.

Example:
    from feagi.pns import brain_output
    from feagi.pns.outputs import ServoMotor

    brain_output.configure(feagi_host="localhost", agent_name="servo_sweep")
    servo = ServoMotor.register(range=(0, 180))
    brain_output.connect()
    brain_output.set_servo_start_positions({(0, 0): 90.0})
    input("Press Enter to let the brain move the body")
    brain_output.allow_motion()
    while True:
        brain_output.receive()
        angle = servo.get_angle()
        if angle is not None:  # None: the brain commands nothing
            print(angle)  # here: move your hardware
    """

# Global singletons and helpers
from feagi.pns.brain_input import (
    brain_input,
    decode_cortical_id_to_subtype,
)
from feagi.pns.brain_output import brain_output

# Import submodules for convenient access
from feagi.pns import inputs
from feagi.pns import outputs

# Client for agent integration
from feagi.pns.client import FeagiAgentClient, AgentType

# Health-monitoring + reconnect primitives (health is read over HTTP)
from feagi.pns.health_monitor import (
    FeagiHealthMonitor,
    FeagiHealthMonitorTickResult,
    FeagiReconnectDecision,
    FeagiHealthEvent,
    FeagiHealthSnapshot,
    fetch_health_snapshot_blocking,
)

# Also export common classes directly
from feagi.pns.inputs import Camera, Infrared, SmartImu
from feagi.pns.outputs import SPEED_BY_CONTROLLER, ServoMotor, RotaryMotor

__all__ = [
    # Global singletons
    "brain_input",
    "brain_output",
    # Cortical cache helpers
    "decode_cortical_id_to_subtype",
    # Client
    "FeagiAgentClient",
    "AgentType",
    # Health monitor / reconnect
    "FeagiHealthMonitor",
    "FeagiHealthMonitorTickResult",
    "FeagiReconnectDecision",
    "FeagiHealthEvent",
    "FeagiHealthSnapshot",
    "fetch_health_snapshot_blocking",
    # Submodules
    "inputs",
    "outputs",
    # Common inputs
    "Camera",
    "Infrared",
    "SmartImu",
    # Common outputs
    "ServoMotor",
    "SPEED_BY_CONTROLLER",
    "RotaryMotor",
]
