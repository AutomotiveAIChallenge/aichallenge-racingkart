"""Conversions between Agent API JSON values and ROS 2 message values (no ROS import)."""
import math

MAX_ACCEL, MAX_DECEL, ACTUATION_LIMIT, MAX_STEER = 1.37, -3.0, 1.37, 0.7  # VehicleRosInput / Agent API limits
_LETTERS = "ABCDEFGHJKLMNPQRSTUVWXYZ"
_BANDS = "CDEFGHJKLMNPQRSTUVWX"


def stamp(sim_time):
    nanoseconds = int(round(sim_time * 1e9))
    return nanoseconds // 10**9, nanoseconds % 10**9


def _clamp(value, low, high):
    return max(low, min(high, value))


def ackermann_to_control(steering_tire_angle, acceleration):
    """Returns (steer_angle_rad, accel_mps2), or None for non-finite input."""
    if not (math.isfinite(steering_tire_angle) and math.isfinite(acceleration)):
        return None
    return _clamp(steering_tire_angle, -MAX_STEER, MAX_STEER), _clamp(acceleration, MAX_DECEL, MAX_ACCEL)


def actuation_to_control(accel_cmd, brake_cmd, steer_cmd):
    if not all(math.isfinite(v) for v in (accel_cmd, brake_cmd, steer_cmd)):
        return None
    accel = _clamp(accel_cmd, 0.0, 1.0) - _clamp(brake_cmd, 0.0, 1.0)
    return _clamp(steer_cmd, -MAX_STEER, MAX_STEER), _clamp(accel, -ACTUATION_LIMIT, ACTUATION_LIMIT)


def gear_name(command):
    """autoware GearCommand.command -> Agent API gear, as VehicleROS2Utility.RosToUnityShift maps it."""
    if command == 20:  # REVERSE
        return "REVERSE"
    if command == 1:  # NEUTRAL
        return "NEUTRAL"
    if command in (2, 23):  # DRIVE, LOW
        return "DRIVE"
    return "PARKING"  # NONE, PARK and unknown values


def race_states(race_state, ready):
    """Maps Agent API race_state to (/awsim/state, /admin/awsim/state); None means no update."""
    if race_state == "finished":
        return "Finish", "FinishALL"
    if race_state == "running":
        return "Start", "Start"
    if race_state == "waitingstartflag":
        return "Ready", "WaitStart"
    return ("Ready" if ready else None), None


def mgrs_square_origin(grid):
    """Zone, south flag and UTM easting/northing of a 100 km square such as 54SUE."""
    zone, band, column, row = int(grid[:-3]), grid[-3], grid[-2], grid[-1]
    easting = (_LETTERS.index(column) % 8 + 1) * 100000
    row_index = (_LETTERS.index(row) - (5 if zone % 2 == 0 else 0)) % 20
    latitude = -80 + 8 * _BANDS.index(band)
    south = latitude < 0
    lowest = latitude * 110500 + (10000000 if south else 0) - 100000
    northing = row_index * 100000
    while northing < lowest:
        northing += 2000000
    return zone, south, easting, northing


def mgrs_to_latlon(grid, x, y):
    """WGS84 latitude/longitude in degrees of a local MGRS position (Krueger series)."""
    zone, south, easting, northing = mgrs_square_origin(grid)
    f = 1 / 298.257223563
    n = f / (2 - f)
    scale = 0.9996 * 6378137.0 / (1 + n) * (1 + n**2 / 4 + n**4 / 64)
    xi = (northing + y - (10000000 if south else 0)) / scale
    eta = (easting + x - 500000) / scale
    beta = (n / 2 - 2 * n**2 / 3 + 37 * n**3 / 96, n**2 / 48 + n**3 / 15, 17 * n**3 / 480)
    delta = (2 * n - 2 * n**2 / 3 - 2 * n**3, 7 * n**2 / 3 - 8 * n**3 / 5, 56 * n**3 / 15)
    xi_p = xi - sum(b * math.sin(2 * j * xi) * math.cosh(2 * j * eta) for j, b in enumerate(beta, 1))
    eta_p = eta - sum(b * math.cos(2 * j * xi) * math.sinh(2 * j * eta) for j, b in enumerate(beta, 1))
    chi = math.asin(math.sin(xi_p) / math.cosh(eta_p))
    latitude = chi + sum(d * math.sin(2 * j * chi) for j, d in enumerate(delta, 1))
    longitude = math.atan2(math.sinh(eta_p), math.cos(xi_p))
    return math.degrees(latitude), zone * 6 - 183 + math.degrees(longitude)
