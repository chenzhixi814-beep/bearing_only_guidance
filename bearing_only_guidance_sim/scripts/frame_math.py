"""Frame conversions (Hamilton, xyzw)."""
import math

def ned_to_enu(x, y, z):
    return (y, x, -z)


def enu_to_ned(x, y, z):
    return (y, x, -z)


def multiply_quaternions(left, right):
    """Hamilton product of quaternions in geometry_msgs (x, y, z, w) order."""
    x1, y1, z1, w1 = left
    x2, y2, z2, w2 = right
    return (
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    )


def gazebo_orientation_to_ned_frd(orientation):
    """Convert Gazebo FLU-to-ENU orientation to PX4 FRD-to-NED."""
    half_turn = math.sqrt(0.5)
    enu_to_ned_rotation = (half_turn, half_turn, 0.0, 0.0)
    flu_to_frd_rotation = (1.0, 0.0, 0.0, 0.0)
    return multiply_quaternions(
        multiply_quaternions(enu_to_ned_rotation, orientation),
        flu_to_frd_rotation,
    )


