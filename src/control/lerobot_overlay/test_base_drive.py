"""Drive only the LeKiwi base wheels forward, then backward.

Expects STS3215 IDs already set: left=7, back=8, right=9.
Lift the chassis before running so the wheels can spin freely.
"""

import time

from lerobot.motors import Motor, MotorNormMode
from lerobot.motors.feetech import FeetechMotorsBus, OperatingMode
from lerobot.robots.lekiwi import LeKiwi, LeKiwiConfig

PORT = "/dev/ttyACM0"
SPEED_MPS = 0.1
HOLD_S = 2.0

WHEELS = {
    "base_left_wheel": Motor(7, "sts3215", MotorNormMode.RANGE_M100_100),
    "base_back_wheel": Motor(8, "sts3215", MotorNormMode.RANGE_M100_100),
    "base_right_wheel": Motor(9, "sts3215", MotorNormMode.RANGE_M100_100),
}

kinematics = LeKiwi(LeKiwiConfig(port=PORT, cameras={}))
bus = FeetechMotorsBus(port=PORT, motors=WHEELS)


def command(x_mps: float) -> dict[str, int]:
    raw = kinematics._body_to_wheel_raw(x_mps, 0.0, 0.0)
    print(f"x={x_mps:+.2f} m/s -> {raw}")
    bus.sync_write("Goal_Velocity", raw)
    return raw


def stop() -> None:
    bus.sync_write("Goal_Velocity", dict.fromkeys(WHEELS, 0), num_retry=5)


try:
    print(f"Connecting {PORT}, expecting IDs 7, 8, 9 ...")
    bus.connect()
    bus.disable_torque()
    for name in WHEELS:
        bus.write("Operating_Mode", name, OperatingMode.VELOCITY.value)
        bus.write("Maximum_Acceleration", name, 254)
        bus.write("Acceleration", name, 254)
    bus.enable_torque()

    command(SPEED_MPS)
    time.sleep(HOLD_S)
    print("present velocity:", bus.sync_read("Present_Velocity", list(WHEELS)))
    stop()
    time.sleep(0.5)

    command(-SPEED_MPS)
    time.sleep(HOLD_S)
    print("present velocity:", bus.sync_read("Present_Velocity", list(WHEELS)))
    stop()
    print("done")
finally:
    if bus.is_connected:
        try:
            stop()
        finally:
            bus.disconnect(disable_torque=True)
