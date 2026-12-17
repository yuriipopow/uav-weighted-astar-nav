MIN_WAYPOINTS = 4


def parse_offsets(flat):
    if len(flat) % 2 != 0:
        raise ValueError('Маршрут має містити парну кількість координат')
    offsets = []
    for i in range(0, len(flat), 2):
        offsets.append((float(flat[i]), float(flat[i + 1])))
    if len(offsets) < MIN_WAYPOINTS:
        raise ValueError(f'Маршрут має містити щонайменше {MIN_WAYPOINTS} контрольні точки')
    return offsets


def absolute_route(start, offsets):
    return [(start[0] - dx, start[1] - dy) for dx, dy in offsets]
