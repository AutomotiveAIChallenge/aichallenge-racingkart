"""Coordinate helpers for Agent API data."""
import math


def quat_yaw(quaternion):
    x, y, z, w = (float(quaternion[k]) for k in ("x", "y", "z", "w"))
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def vehicle_yaw(imu_msg, hello_ack):
    sensor = next((item for item in hello_ack.get("sensors", []) if item.get("name") == "imu"), None)
    mount = sensor.get("mount") if sensor else None
    if not mount or not imu_msg or "data" not in imu_msg:
        return None
    q = imu_msg["data"]["orientation"]
    m = mount["orientation"]
    x1, y1, z1, w1 = (float(q[k]) for k in ("x", "y", "z", "w"))
    x2, y2, z2, w2 = -float(m["x"]), -float(m["y"]), -float(m["z"]), float(m["w"])
    relative = {"x": w1*x2+x1*w2+y1*z2-z1*y2, "y": w1*y2-x1*z2+y1*w2+z1*x2,
                "z": w1*z2+x1*y2-y1*x2+z1*w2, "w": w1*w2-x1*x2-y1*y2-z1*z2}
    return quat_yaw(relative)


def map_distance(a, b):
    return math.hypot(float(a[0]) - float(b[0]), float(a[1]) - float(b[1]))
