from uav_nav.core import geometry
from uav_nav.core.route_planning import remaining_segments


def point_ahead(points, position, length):
    if len(points) < 2:
        return None
    for a, b in remaining_segments(points, position):
        step = geometry.distance(a, b)
        if step >= length and step > 0.0:
            ratio = length / step
            x = a[0] + ratio * (b[0] - a[0])
            y = a[1] + ratio * (b[1] - a[1])
            return x, y
        length -= step
    return None


def placement_allowed(point, drone, targets, drone_margin, target_margin):
    if geometry.distance(point, drone) < drone_margin:
        return False
    for target in targets:
        if geometry.distance(point, target) < target_margin:
            return False
    return True
