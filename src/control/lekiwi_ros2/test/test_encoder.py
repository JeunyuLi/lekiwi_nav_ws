"""Tests for lekiwi_ros2.encoder."""

import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from lekiwi_ros2.encoder import ticks_to_rad, wrap_delta_ticks


def test_wrap_delta_forward_across_zero():
    assert wrap_delta_ticks(4090, 5) == 11


def test_wrap_delta_backward_across_zero():
    assert wrap_delta_ticks(5, 4090) == -11


def test_wrap_delta_unchanged():
    assert wrap_delta_ticks(100, 100) == 0


def test_ticks_to_rad_one_revolution():
    assert ticks_to_rad(4096) == math.tau
