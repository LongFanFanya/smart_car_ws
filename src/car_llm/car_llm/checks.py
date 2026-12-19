"""没有 ROS 依赖的传感器数据检查。所有距离均用米。"""
import math


def observation(found, confidence, depth, offset):
    if not found:
        return {"status": "not_detected", "found": False}
    if not (0.2 <= confidence <= 1 and -1 <= offset <= 1):
        return {"status": "invalid_detection"}
    result = {"found": True, "confidence": round(confidence, 3), "offset_x": round(offset, 3)}
    if not math.isfinite(depth) or depth <= 0:
        return dict(result, status="invalid_depth")
    return dict(result, status="visible", depth_m=round(depth, 4))


def front(angle_min, increment, ranges, low, high):
    # 本工作区 LD14 的 laser_frame 与车体同向。左右各 35 度，分七段检查覆盖。
    if not (math.isfinite(angle_min) and math.isfinite(increment) and increment > 0):
        return {"status": "bad_scan"}
    sectors = set()
    nearest = float("inf")
    for i, distance in enumerate(ranges):
        angle = math.degrees(math.remainder(angle_min + increment * i, 2 * math.pi))
        if -35 <= angle < 35 and math.isfinite(distance) and 0 < low <= distance <= high:
            sectors.add(int((angle + 35) // 10))
            nearest = min(distance, nearest)
    return {"status": "ok" if len(sectors) == 7 else "incomplete_scan",
            "sectors": len(sectors), "nearest_m": nearest if sectors else None}


def motion_blocker(vision, scan, velocity, goal):
    if vision["status"] != "visible":
        return "vision_" + vision["status"]
    if scan["status"] != "ok":
        return "lidar_" + scan["status"]
    if scan["nearest_m"] <= 0.40:
        return "front_blocked"
    if velocity["status"] != "ok":
        return "velocity_" + velocity["status"]
    if vision["depth_m"] < goal - 0.05:
        return "too_close_no_reverse"
    return None


def valid_twist(v, w):
    return (0 <= v <= 0.150001 and math.isfinite(w)
            and abs(w) <= v * 0.800001 + 1e-8)
