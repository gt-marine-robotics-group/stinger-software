"""ROS-independent go-to-point controller for a differential-thrust boat.

Everything here is plain Python so it can be unit-tested without ROS and reused
by mission/navigation nodes (in coop-slam or elsewhere). This is the vehicle
controller; path-following guidance (LOS, cross-track) lives with the planner.
Conventions (ROS REP-103): x forward, y left, yaw counter-clockwise (rad).
Outputs are normalized thrust in [-1, 1]; the ROS node scales them.
"""
import math
from dataclasses import dataclass


def clamp(value, low, high):
    return max(low, min(high, value))


def wrap_angle(angle):
    """Wrap an angle to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quaternion(x, y, z, w):
    """Yaw (rotation about z) from a quaternion."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


@dataclass
class Gains:
    k_surge: float = 0.15          # forward thrust per metre of distance
    max_surge: float = 0.6         # cap on forward thrust (fraction of max)
    k_yaw: float = 1.5             # turning thrust per radian of heading error
    k_yaw_rate: float = 0.4        # damping: turning thrust per rad/s of yaw rate
    max_yaw: float = 1.0           # cap on turning thrust (fraction of max)
    turn_in_place_deg: float = 45.0  # forward thrust fades to zero at this heading error


@dataclass
class Command:
    port: float           # normalized [-1, 1]
    stbd: float           # normalized [-1, 1]
    distance: float       # m to goal
    heading_error: float  # rad, positive = goal is to the left
    surge: float
    yaw: float


def compute_command(x, y, yaw, yaw_rate, goal_x, goal_y, gains, aim=None):
    """One control step: current pose -> normalized thruster commands.

    `aim` (optional) is where to point the bow, e.g. a LOS point on the lane;
    distance (for slowing down and arrival) is always measured to the goal.
    """
    dx = goal_x - x
    dy = goal_y - y
    distance = math.hypot(dx, dy)
    ax, ay = aim if aim is not None else (goal_x, goal_y)
    desired_heading = math.atan2(ay - y, ax - x)
    heading_error = wrap_angle(desired_heading - yaw)

    # Turning: P on heading error, D on measured yaw rate (damps wobble).
    yaw_cmd = gains.k_yaw * heading_error - gains.k_yaw_rate * yaw_rate
    yaw_cmd = clamp(yaw_cmd, -gains.max_yaw, gains.max_yaw)

    # Forward: slow down near the goal, and fade forward thrust smoothly to zero
    # as the heading error grows to turn_in_place_deg. Driving forward while
    # badly mis-pointed makes a slow-turning boat orbit the goal instead of
    # reaching it, so the boat must mostly point at the goal before it drives.
    align = 1.0 - abs(heading_error) / math.radians(gains.turn_in_place_deg)
    surge_cmd = gains.k_surge * distance * clamp(align, 0.0, 1.0)
    surge_cmd = clamp(surge_cmd, 0.0, gains.max_surge)

    # Mixing: to turn left (positive yaw) the starboard thruster pushes harder.
    port = clamp(surge_cmd - yaw_cmd, -1.0, 1.0)
    stbd = clamp(surge_cmd + yaw_cmd, -1.0, 1.0)
    return Command(port, stbd, distance, heading_error, surge_cmd, yaw_cmd)
