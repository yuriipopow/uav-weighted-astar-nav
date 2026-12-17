from uav_nav.core.grid import cells_on_segment, segment_is_free

OFF = 'off'
SINGLE = 'single'
CONVERGE = 'converge'
MODES = (OFF, SINGLE, CONVERGE)


def merge_collinear(cells):
    if len(cells) < 3:
        return list(cells)
    result = [cells[0]]
    for i in range(1, len(cells) - 1):
        row1 = cells[i][0] - cells[i - 1][0]
        col1 = cells[i][1] - cells[i - 1][1]
        row2 = cells[i + 1][0] - cells[i][0]
        col2 = cells[i + 1][1] - cells[i][1]
        parallel = row1 * col2 == col1 * row2
        same_direction = row1 * row2 + col1 * col2 > 0
        if not (parallel and same_direction):
            result.append(cells[i])
    result.append(cells[-1])
    return result


def crosses_unknown(grid, start, goal):
    for cell in cells_on_segment(start, goal):
        if grid.unknown[cell]:
            return True
    return False


def smoothing_pass(grid, cells):
    result = [cells[0]]
    i = 1
    while i < len(cells) - 1:
        previous = result[-1]
        current = cells[i]
        following = cells[i + 1]
        allow_unknown = (crosses_unknown(grid, previous, current)
                         or crosses_unknown(grid, current, following))
        if segment_is_free(grid, previous, following, allow_unknown):
            result.append(following)
            i += 2
        else:
            result.append(current)
            i += 1
    if result[-1] != cells[-1]:
        result.append(cells[-1])
    return result


def smooth(grid, cells, mode, max_passes=100):
    if mode not in MODES:
        raise ValueError(f'Невідомий режим згладжування: {mode}')
    points = merge_collinear(cells)
    if mode == OFF or len(points) < 3:
        return points, 0
    passes = 0
    while passes < max_passes:
        shorter = merge_collinear(smoothing_pass(grid, points))
        passes += 1
        if shorter == points:
            break
        points = shorter
        if mode == SINGLE:
            break
    return points, passes
