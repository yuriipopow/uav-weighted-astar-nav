import math


def distance(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def path_length(points):
    total = 0.0
    for i in range(len(points) - 1):
        total += distance(points[i], points[i + 1])
    return total


def waypoint_error(actual, target):
    return distance(actual, target)


def is_reached(actual, target, tolerance):
    return waypoint_error(actual, target) <= tolerance


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def turn_angle(a, b, c):
    heading_in = math.atan2(b[1] - a[1], b[0] - a[0])
    heading_out = math.atan2(c[1] - b[1], c[0] - b[0])
    return abs(wrap_angle(heading_out - heading_in))


def count_turns(points, threshold=1e-3):
    turns = 0
    for i in range(1, len(points) - 1):
        if turn_angle(points[i - 1], points[i], points[i + 1]) > threshold:
            turns += 1
    return turns


def count_moves(cells):
    straight = 0
    diagonal = 0
    for i in range(len(cells) - 1):
        row_changed = cells[i][0] != cells[i + 1][0]
        col_changed = cells[i][1] != cells[i + 1][1]
        if row_changed and col_changed:
            diagonal += 1
        else:
            straight += 1
    return straight, diagonal


def project_on_segment(point, a, b):
    dx = b[0] - a[0]
    dy = b[1] - a[1]
    squared = dx * dx + dy * dy
    if squared == 0.0:
        return a, 0.0
    t = ((point[0] - a[0]) * dx + (point[1] - a[1]) * dy) / squared
    t = min(1.0, max(0.0, t))
    return (a[0] + t * dx, a[1] + t * dy), t
