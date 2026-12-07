"""Lock the LeRobot wheel kinematics this package calls.

These methods are private. If a LeRobot upgrade changes them, this test
should fail before the base is driven with the new code.
"""

from lerobot.robots.lekiwi import LeKiwi, LeKiwiConfig

WHEEL_RADIUS = 0.05
BASE_RADIUS = 0.125
MAX_RAW = 3000
WHEEL_KEYS = ("base_left_wheel", "base_back_wheel", "base_right_wheel")


def _robot() -> LeKiwi:
    return LeKiwi(LeKiwiConfig(port="/dev/null", cameras={}))


def test_forward_command_and_round_trip():
    robot = _robot()
    raw = robot._body_to_wheel_raw(
        0.1, 0.0, 0.0, wheel_radius=WHEEL_RADIUS, base_radius=BASE_RADIUS, max_raw=MAX_RAW
    )
    assert tuple(raw) == WHEEL_KEYS
    assert all(isinstance(value, int) for value in raw.values())
    assert raw["base_back_wheel"] == 0
    assert raw["base_left_wheel"] * raw["base_right_wheel"] < 0

    body = robot._wheel_raw_to_body(
        raw["base_left_wheel"],
        raw["base_back_wheel"],
        raw["base_right_wheel"],
        wheel_radius=WHEEL_RADIUS,
        base_radius=BASE_RADIUS,
    )
    assert abs(body["x.vel"] - 0.1) < 1e-3
    assert abs(body["y.vel"]) < 1e-3
    assert abs(body["theta.vel"]) < 0.1


def test_yaw_command_same_sign():
    robot = _robot()
    raw = robot._body_to_wheel_raw(
        0.0, 0.0, 30.0, wheel_radius=WHEEL_RADIUS, base_radius=BASE_RADIUS, max_raw=MAX_RAW
    )
    assert all(value > 0 for value in raw.values()) or all(value < 0 for value in raw.values())


def test_over_limit_is_scaled():
    robot = _robot()
    raw = robot._body_to_wheel_raw(
        10.0, 0.0, 0.0, wheel_radius=WHEEL_RADIUS, base_radius=BASE_RADIUS, max_raw=MAX_RAW
    )
    assert max(abs(value) for value in raw.values()) <= MAX_RAW
