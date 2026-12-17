import csv
import json
from pathlib import Path
from statistics import median
import sys

import numpy as np

sys.path.insert(0, 'src/uav_nav')
from uav_nav.core.grid import GridGeometry, OccupancyMap
from uav_nav.core.planners import create_planner, PRESETS
from uav_nav.core.route_planning import PlanningSettings, RoutePlanningService
from uav_nav.core.smoothing import MODES

OUTPUT = Path('results/report')
REPEATS = 20


def load(run):
    data = np.load(run / 'map.npz')
    height, width = data['data'].shape
    occupancy = OccupancyMap(data['data'], GridGeometry(
        float(data['resolution']), *map(float, data['origin']), width, height))
    events = [json.loads(line) for line in (run / 'events.jsonl').read_text().splitlines()]
    first_path = next(e['path'] for e in events if e['event'] == 'plan' and e['state'] == 'READY')
    return occupancy, [first_path[0]] + [e['target'] for e in events if e['event'] == 'waypoint']


def measure(occupancy, points, algorithm, mode):
    service = RoutePlanningService(
        create_planner(algorithm), PlanningSettings(smoothing_mode=mode))
    legs = list(zip(points, points[1:]))
    plans = [service.plan(occupancy, a, b) for a, b in legs]
    if not all(plan.found for plan in plans):
        raise RuntimeError(f'Алгоритм {algorithm}: маршрут не знайдено')
    times = [sum(service.plan(occupancy, a, b).time_ms for a, b in legs) for _ in range(REPEATS)]
    return {
        'algorithm': algorithm, 'smoothing': mode,
        'expanded': sum(p.expanded for p in plans), 'time_ms': round(median(times), 1),
        'raw_length_m': round(sum(p.raw_length for p in plans), 2),
        'length_m': round(sum(p.length for p in plans), 2),
        'straight': sum(p.straight_moves for p in plans),
        'diagonal': sum(p.diagonal_moves for p in plans),
        'turns': sum(p.turns for p in plans), 'passes': max(p.smoothing_passes for p in plans)}


def main():
    run = Path('results') / (sys.argv[1] if len(sys.argv) > 1 else 't2_baseline')
    occupancy, points = load(run)
    rows = [measure(occupancy, points, code, 'converge') for code in PRESETS]
    rows += [measure(occupancy, points, 'C', mode) for mode in MODES]
    OUTPUT.mkdir(parents=True, exist_ok=True)
    with open(OUTPUT / 'offline.csv', 'w', newline='') as file:
        writer = csv.DictWriter(file, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    for row in rows:
        print(row)


if __name__ == '__main__':
    main()
