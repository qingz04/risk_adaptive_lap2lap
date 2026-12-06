"""Frame conversions shared by every l2l node.

Kept in one place on purpose. The research plan flags coordinate frames as a
standing risk, and three nodes each carrying their own quaternion-to-yaw
conversion is how that risk becomes a bug nobody can reproduce.
"""

import math

EARTH_RADIUS_M = 6378137.0


def geodetic_to_enu(lat_deg, lon_deg, origin_lat_deg, origin_lon_deg):
    """Equirectangular projection to local ENU metres.

    Matches the projection used to export ``lvms_track.csv`` from the
    simulator's ``LVMSInfo.asset``, so results land in the same frame as the
    reference path. Do not substitute a different projection without
    re-exporting the path.
    """
    lat0 = math.radians(origin_lat_deg)
    x_east = math.radians(lon_deg - origin_lon_deg) * EARTH_RADIUS_M * math.cos(lat0)
    y_north = math.radians(lat_deg - origin_lat_deg) * EARTH_RADIUS_M
    return x_east, y_north


def quaternion_to_yaw(x, y, z, w):
    """Body yaw [rad] in ENU, counter-clockwise from east."""
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm < 1e-9:
        return None
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def wrap_angle(a):
    """Wrap to (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def sideslip(vx, vy, speed_deadzone=1.0):
    """Sideslip angle beta [rad] from body-frame velocity.

    ``/COM/ins_twist`` is body frame (forward, left, up), so no yaw rotation is
    needed. Verify once on Skidpad before trusting this: in body frame ``vy``
    stays near zero on a constant-radius circle, in ENU both components
    oscillate sinusoidally.

    Below the deadzone the ratio is numerically meaningless, so beta is zero.
    """
    if math.hypot(vx, vy) < speed_deadzone:
        return 0.0
    return math.atan2(vy, vx)
