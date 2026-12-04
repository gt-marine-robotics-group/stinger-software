import math

from stinger_controller.go_to_point_control import (
    Gains,
    compute_command,
    wrap_angle,
    yaw_from_quaternion,
)

G = Gains()


def test_wrap_angle():
    assert math.isclose(wrap_angle(3 * math.pi / 2), -math.pi / 2, abs_tol=1e-9)
    assert math.isclose(wrap_angle(-3 * math.pi / 2), math.pi / 2, abs_tol=1e-9)


def test_yaw_from_quaternion_90deg():
    s = math.sin(math.pi / 4)
    assert math.isclose(yaw_from_quaternion(0, 0, s, s), math.pi / 2, abs_tol=1e-9)


def test_goal_straight_ahead_drives_forward_evenly():
    c = compute_command(0, 0, 0, 0, 10, 0, G)
    assert c.port > 0 and math.isclose(c.port, c.stbd)


def test_goal_to_the_left_pushes_starboard_harder():
    c = compute_command(0, 0, 0, 0, 10, 3, G)
    assert c.stbd > c.port


def test_goal_behind_turns_in_place():
    c = compute_command(0, 0, 0, 0, -10, 0.1, G)
    assert c.surge == 0.0
    assert c.port < 0 < c.stbd  # goal slightly left of behind -> turn left


def test_outputs_stay_normalized():
    c = compute_command(0, 0, 0, 0, 1000, 500, G)
    assert -1.0 <= c.port <= 1.0 and -1.0 <= c.stbd <= 1.0


def test_no_forward_thrust_when_badly_mispointed():
    c = compute_command(0, 0, 0, 0, 0, 10, G)  # goal 90 deg to the left
    assert c.surge == 0.0 and c.stbd > c.port
