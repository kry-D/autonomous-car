"""Sensor and stop decisions for the known Gazebo track, independent of ROS."""
from math import atan2, cos, hypot, inf, isfinite, pi, sin, tan


def scan_points(ranges, low, high, angle_min, step, angle_max=None):
    """Positive infinity means clear to range_max in this Gazebo world."""
    if not ranges or not all(map(isfinite, (low, high, angle_min, step))) or not (0 < low < high and step > 0):
        return None
    # Validate actual samples, not just the advertised FOV. Infinity is a valid
    # clear ray; a missing ray is not. The front +/-60 degrees needs <=1 degree
    # spacing for obstacle and bypass checks on this vehicle.
    last = angle_min + (len(ranges) - 1) * step
    if (len(ranges) < 121 or step > pi / 180 + 1e-6
            or angle_min > -pi / 3 or last < pi / 3
            or angle_min < -pi or last > pi):
        return None
    if angle_max is not None and (not isfinite(angle_max) or abs(last - angle_max) > step * .51):
        return None
    points = []
    for i, distance in enumerate(ranges):
        if distance == inf:
            continue
        if not isfinite(distance) or not low <= distance <= high:
            return None
        angle = angle_min + i * step
        points.append((distance * cos(angle), distance * sin(angle)))
    return points


def sign_matches_map(box, image_width, xy, yaw, sign):
    """Match a right-shoulder sign on the approach, using its expected bearing."""
    if box is None or xy is None:
        return False
    dx = sign[0] - xy[0] - 0.889 * cos(yaw)
    dy = sign[1] - xy[1] - 0.889 * sin(yaw)
    ahead = dx * cos(yaw) + dy * sin(yaw)
    lateral = -dx * sin(yaw) + dy * cos(yaw)
    if not 0.5 < ahead < 10 or hypot(dx, dy) > 10.0:
        return False
    focal = image_width / (2 * tan(1.22 / 2))
    expected_x = image_width / 2 - focal * lateral / ahead
    x, _, width, _ = box
    return width >= 32 and abs(x + width / 2 - expected_x) <= max(30, width * 0.8)


def standstill_since(since, stamp, linear_speed, yaw_speed):
    if not all(map(isfinite, (stamp, linear_speed, yaw_speed))):
        return None
    if abs(linear_speed) > 0.01 or abs(yaw_speed) > 0.02:
        return None
    return stamp if since is None else since


def sample_current(stamps, arrivals, required, sim_time, wall_time):
    return all(name in stamps and name in arrivals
               and -0.35 <= sim_time - stamps[name] <= 0.5
               and wall_time - arrivals[name] < 2.5 for name in required)


def matches_finish(points, xy, yaw, direction, front):
    """Match lidar surfaces to the generated branch object, including its width.

    GPS is at the vehicle origin; the lidar is 0.888573 m forward. A close
    corridor return must lie on the expected near face, with independent wide
    surface support. A box elsewhere still causes braking, never completion.
    """
    from mission_track import LIDAR_OFFSET, LANE_OFFSET, finish_box, branch_yaw
    bx, by, width, depth = finish_box(direction)
    if abs(atan2(sin(yaw - branch_yaw(direction)), cos(yaw - branch_yaw(direction)))) > .25:
        return False
    if abs(xy[0] - (bx if direction == "left" else bx - LANE_OFFSET)) > .65:
        return False
    side = 1 if direction == "left" else -1
    face_y = by - side * depth / 2
    def world(point):
        f, l = point
        return (xy[0] + (LIDAR_OFFSET + f) * cos(yaw) - l * sin(yaw),
                xy[1] + (LIDAR_OFFSET + f) * sin(yaw) + l * cos(yaw))
    def face(point):
        x, y = point
        return abs(y - face_y) <= .22 and abs(x - bx) <= width / 2 + .12
    close = [world(p) for p in front if p[0] <= min(f for f, _ in front) + .25]
    support = [world(p)[0] for p in points if face(world(p))]
    return (bool(close) and all(face(p) for p in close) and len(support) >= 12
            and max(support) - min(support) >= width * .65)
