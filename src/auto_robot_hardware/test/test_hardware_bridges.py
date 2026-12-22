"""Unit tests for pure conversion logic in auto_robot_hardware."""
import math
import pytest

from auto_robot_hardware.imu_bridge_node import ImuRawConverter
from auto_robot_hardware.joint_state_bridge_node import WheelAngleTracker
from auto_robot_hardware.tof_bridge_node import make_scan_ranges, raw_tof_to_meters
from auto_robot_hardware.wheel_cmd_node import twist_to_wheel_rad_s


def test_twist_straight_forward():
    wheels = twist_to_wheel_rad_s(0.34, 0.0, wheel_radius=0.034, wheel_separation=0.2697)
    assert wheels == pytest.approx([10.0, 10.0, 10.0, 10.0])


def test_twist_turn_left_ccw():
    wheels = twist_to_wheel_rad_s(0.20, 1.0, wheel_radius=0.034, wheel_separation=0.2697)
    fl, rl, fr, rr = wheels
    assert fl == pytest.approx(rl)
    assert fr == pytest.approx(rr)
    assert fr > fl  # left turn: right wheels spin faster than left wheels


def test_twist_clamp_and_signs():
    wheels = twist_to_wheel_rad_s(
        10.0, 0.0,
        wheel_radius=0.034,
        wheel_separation=0.2697,
        max_linear_vel=0.35,
        max_wheel_rad_s=15.0,
        wheel_signs=(1.0, 1.0, -1.0, -1.0),
    )
    expected = 0.35 / 0.034
    assert wheels == pytest.approx([expected, expected, -expected, -expected])


def test_twist_non_finite_safe_zero():
    wheels = twist_to_wheel_rad_s(float('nan'), float('inf'), wheel_radius=0.034, wheel_separation=0.2697)
    assert wheels == [0.0, 0.0, 0.0, 0.0]


def test_wheel_angle_tracker_velocity_and_reboot_continuity():
    tracker = WheelAngleTracker(reboot_jump_threshold_rad=0.5, max_wheel_vel_rad_s=30.0)
    pos0, vel0, reboot0 = tracker.update([1.0, 1.0, 1.0, 1.0], 0.0)
    assert pos0 == [1.0, 1.0, 1.0, 1.0]
    assert vel0 == [0.0, 0.0, 0.0, 0.0]
    assert reboot0 is False

    pos1, vel1, reboot1 = tracker.update([1.2, 1.2, 1.4, 1.4], 0.1)
    assert pos1 == pytest.approx([1.2, 1.2, 1.4, 1.4])
    assert vel1 == pytest.approx([2.0, 2.0, 4.0, 4.0])
    assert reboot1 is False

    # Simulate ESP32 reset back to 0.0 rad -> continuous angle must NOT jump backward
    pos2, vel2, reboot2 = tracker.update([0.0, 0.0, 0.0, 0.0], 0.2)
    assert reboot2 is True
    assert pos2 == pytest.approx([1.2, 1.2, 1.4, 1.4])
    assert vel2 == [0.0, 0.0, 0.0, 0.0]

    # Subsequent forward motion continues seamlessly from 1.2 / 1.4 rad
    pos3, vel3, reboot3 = tracker.update([0.1, 0.1, 0.1, 0.1], 0.3)
    assert reboot3 is False
    assert pos3 == pytest.approx([1.3, 1.3, 1.5, 1.5])
    assert vel3 == pytest.approx([1.0, 1.0, 1.0, 1.0])


def test_imu_converter_gyro_only_and_signs():
    conv = ImuRawConverter(accel_signs=(1.0, -1.0, 1.0), gyro_signs=(1.0, 1.0, -1.0), integrate_yaw=False)
    packed = conv.convert([0.1, 0.2, 9.81, 0.01, 0.02, 0.5], 1.0)
    assert packed is not None
    assert packed['linear_acceleration'] == pytest.approx((0.1, -0.2, 9.81))
    assert packed['angular_velocity'] == pytest.approx((0.01, 0.02, -0.5))
    assert packed['orientation'] == (0.0, 0.0, 0.0, 1.0)
    assert packed['orientation_covariance'][0] == -1.0
    assert packed['angular_velocity_covariance'][8] > 0.0
    assert conv.convert([0.1, 0.2, 0.3], 1.1) is None


def test_imu_converter_integrate_yaw():
    conv = ImuRawConverter(integrate_yaw=True)
    conv.convert([0.0, 0.0, 9.81, 0.0, 0.0, 1.0], 0.0)
    packed = conv.convert([0.0, 0.0, 9.81, 0.0, 0.0, 1.0], 0.5)
    assert packed is not None
    qx, qy, qz, qw = packed['orientation']
    yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
    assert yaw == pytest.approx(0.5)
    assert packed['orientation_covariance'][8] > 0.0


def test_tof_conversion_and_bounds():
    assert raw_tof_to_meters(500) == pytest.approx(0.5)
    assert math.isinf(raw_tof_to_meters(0))
    assert math.isinf(raw_tof_to_meters(-10))
    assert math.isinf(raw_tof_to_meters(20))      # < 30 mm min
    assert math.isinf(raw_tof_to_meters(8190))    # VL53L0X out of range
    assert make_scan_ranges(0.75, 1) == [0.75]
    assert make_scan_ranges(0.75, 3) == [0.75, 0.75, 0.75]
