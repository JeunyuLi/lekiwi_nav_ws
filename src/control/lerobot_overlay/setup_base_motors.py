"""Set LeKiwi base wheel IDs only. Connect one STS3215 at a time."""

from lerobot.motors import Motor, MotorNormMode
from lerobot.motors.feetech import FeetechMotorsBus

PORT = "/dev/ttyACM0"

bus = FeetechMotorsBus(
    port=PORT,
    motors={
        "base_right_wheel": Motor(9, "sts3215", MotorNormMode.RANGE_M100_100),
        "base_back_wheel": Motor(8, "sts3215", MotorNormMode.RANGE_M100_100),
        "base_left_wheel": Motor(7, "sts3215", MotorNormMode.RANGE_M100_100),
    },
)

for name in ("base_right_wheel", "base_back_wheel", "base_left_wheel"):
    input(f"只接 '{name}' 这一颗，接好后按回车...")
    bus.setup_motor(name)
    print(f"{name} -> ID {bus.motors[name].id}")
