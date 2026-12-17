import csv
import json
from pathlib import Path
from statistics import mean

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle
from matplotlib.ticker import ScalarFormatter
import numpy as np

RESULTS = Path('results')
OUTPUT = RESULTS / 'report'
MODES = {'off': 'вимкнене', 'single': 'одна ітерація', 'converge': 'до припинення змін'}
COLOURS = {'off': '#c44e52', 'single': '#dd8452', 'converge': '#2a7f4f'}
SCENARIOS = {
    't2_baseline': 'T2. Без перешкоди', 't3_static': 'T3. Статична перешкода',
    't4_dynamic': 'T4. Динамічна перешкода', 't6_unreachable': 'T6. Недосяжна точка'}
METRICS = (
    'planned_length_m', 'travelled_m', 'planning_time_ms', 'expanded_cells', 'plans', 'replans',
    'straight_moves', 'diagonal_moves', 'turns', 'mission_time_s', 'min_range_m',
    'waypoint_error_mean_m', 'waypoint_error_max_m')
OBSTACLE_SIZE = 0.4

plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 10, 'axes.grid': True,
                     'grid.alpha': 0.3, 'figure.dpi': 200, 'savefig.bbox': 'tight'})
ScalarFormatter.__call__ = lambda self, x, pos=None: f'{x:g}'.replace('.', ',').replace('-', '−')


class Run:

    def __init__(self, directory):
        self.name = directory.name
        self.summary = json.loads((directory / 'summary.json').read_text())
        self.events = [json.loads(line)
                       for line in (directory / 'events.jsonl').read_text().splitlines()]
        with open(directory / 'telemetry.csv', newline='') as file:
            self.telemetry = list(csv.DictReader(file))
        self.map = np.load(directory / 'map.npz')

    def column(self, name, rows=None):
        return np.array([float(r[name]) for r in (rows or self.telemetry)])

    def airborne(self):
        return [r for r in self.telemetry if float(r['z']) > 0.5]

    def select(self, kind, **conditions):
        return [e for e in self.events if e['event'] == kind
                and all(e.get(k) == v for k, v in conditions.items())]

    @property
    def takeoff(self):
        return self.select('state', state='TAKEOFF')[0]['time']


def load(name):
    directory = RESULTS / name
    return Run(directory) if (directory / 'summary.json').is_file() else None


def smoothing_runs(mode):
    return [Run(p.parent) for p in sorted(RESULTS.glob(f't5_smoothing_{mode}_*/summary.json'))]


def draw_map(axis, run):
    data, resolution = run.map['data'], float(run.map['resolution'])
    x0, y0 = run.map['origin']
    image = np.full(data.shape, 0.82)
    image[data == 0] = 1.0
    image[data >= 65] = 0.0
    extent = (x0, x0 + data.shape[1] * resolution, y0, y0 + data.shape[0] * resolution)
    axis.imshow(image, origin='lower', extent=extent, cmap='gray', vmin=0, vmax=1)
    axis.set(xlim=(-1.4, 10.2), ylim=(-1.4, 7.4), xlabel='x, м', ylabel='y, м', aspect='equal')
    axis.grid(False)


def draw_targets(axis, run):
    for point in run.select('waypoint'):
        x, y = point['target']
        axis.add_patch(Circle((x, y), 0.2, color='#f28e2b', alpha=0.75, zorder=4))
        axis.annotate(f"P{point['index'] + 1}", (x, y), xytext=(6, 6),
                      textcoords='offset points', fontweight='bold', zorder=6)


def draw_track(axis, run, **style):
    rows = run.airborne()
    axis.plot(run.column('x', rows), run.column('y', rows), **style)


def trajectory_figure(run, path):
    figure, axis = plt.subplots(figsize=(7.2, 5.4))
    draw_map(axis, run)
    plans = run.select('plan', state='READY')
    for index, plan in enumerate(plans):
        axis.plot(*zip(*plan['path']), '--', color='#2a7f4f', lw=1.3, alpha=0.8,
                  label='заплановані маршрути' if index == 0 else None)
    draw_track(axis, run, color='#1f5fbf', lw=1.8, label='траєкторія дрона')
    for item in run.select('obstacle'):
        corner = (item['x'] - OBSTACLE_SIZE / 2, item['y'] - OBSTACLE_SIZE / 2)
        axis.add_patch(Rectangle(corner, OBSTACLE_SIZE, OBSTACLE_SIZE, color='#d62728',
                                 alpha=0.6, zorder=3, label='додана перешкода'))
    times = run.column('time')
    for index, event in enumerate(run.select('state', state='BLOCKED')):
        row = run.telemetry[int(np.argmin(np.abs(times - event['time'])))]
        axis.plot(float(row['x']), float(row['y']), 'kX', ms=8, zorder=7,
                  label='виявлено блокування' if index == 0 else None)
    draw_targets(axis, run)
    start = run.airborne()[0]
    axis.plot(float(start['x']), float(start['y']), 'k^', ms=8, label='старт')
    axis.legend(loc='lower right', bbox_to_anchor=(0.96, 0.08), fontsize=8, framealpha=0.95)
    figure.savefig(path)
    plt.close(figure)


def timeline_figure(run, path):
    figure, (top, bottom) = plt.subplots(2, 1, figsize=(7.2, 4.8), sharex=True)
    time = run.column('time') - run.takeoff
    top.plot(time, run.column('speed'), color='#1f5fbf', label='фактична швидкість')
    top.plot(time, run.column('commanded_speed'), color='#dd8452', lw=1, label='командна швидкість')
    top.axhline(0.5, color='gray', ls=':', label='гранична швидкість 0,5 м/с')
    bottom.plot(time, run.column('min_range'), color='#2a7f4f', label='мінімум за LiDAR')
    bottom.axhline(0.5, color='gray', ls=':', label='безпечний відступ 0,5 м')
    for axis in (top, bottom):
        for index, event in enumerate(run.select('state', state='BLOCKED')):
            axis.axvline(event['time'] - run.takeoff, color='#d62728', ls='--', lw=1,
                         label='блокування маршруту' if index == 0 else None)
        for event in run.select('obstacle'):
            axis.axvline(event['time'] - run.takeoff, color='black', lw=1,
                         label='поява перешкоди')
    top.set(ylabel='швидкість, м/с', xlim=(0, time[-1]), ylim=(0, 0.75))
    bottom.set(ylabel='відстань, м', xlabel='час від початку зльоту, с', ylim=(0, 2))
    top.legend(fontsize=7, ncol=3, loc='upper center')
    bottom.legend(fontsize=7, ncol=2, loc='upper right')
    figure.savefig(path)
    plt.close(figure)


def smoothing_figure(groups, path):
    panels = (
        ('turns', 'Повороти маршруту, шт.', 1), ('planned_length_m', 'Запланований шлях, м', 2),
        ('travelled_m', 'Пройдена відстань, м', 2), ('mission_time_s', 'Час місії, с', 1),
        ('min_range_m', 'Мінімальна відстань, м', 2), ('planning_time_ms', 'Час планування, мс', 0))
    figure, axes = plt.subplots(2, 3, figsize=(9.6, 5.4))
    for axis, (name, title, digits) in zip(axes.flat, panels):
        for index, (mode, runs) in enumerate(groups.items()):
            values = [r.summary[name] for r in runs]
            bar = axis.bar(index, mean(values), color=COLOURS[mode], width=0.6, alpha=0.8)
            axis.scatter([index] * len(values), values, color='black', s=12, zorder=3)
            axis.bar_label(bar, [f'{mean(values):.{digits}f}'.replace('.', ',')], padding=6, fontsize=8)
        axis.set_title(title, fontsize=10)
        axis.set_xticks(range(len(groups)), ['вимкнене', 'одна\nітерація', 'до припи-\nнення змін'],
                        fontsize=8)
        axis.margins(y=0.2)
        axis.grid(axis='x', visible=False)
    figure.tight_layout()
    figure.savefig(path)
    plt.close(figure)


def smoothing_paths_figure(groups, path):
    figure, axis = plt.subplots(figsize=(7.2, 5.4))
    draw_map(axis, groups['converge'][0])
    for mode, runs in groups.items():
        draw_track(axis, runs[0], color=COLOURS[mode], lw=1.6, label=MODES[mode])
    draw_targets(axis, runs[0])
    axis.legend(title='Згладжування', loc='lower right', bbox_to_anchor=(0.96, 0.08), fontsize=8)
    figure.savefig(path)
    plt.close(figure)


def write_table(path, rows):
    with open(path, 'w', newline='') as file:
        writer = csv.DictWriter(file, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def row(title, runs):
    values = {'name': title, 'runs': len(runs),
              'success': sum(r.summary['success'] for r in runs)}
    for name in METRICS:
        items = [r.summary[name] for r in runs if r.summary[name] is not None]
        values[name] = round(mean(items), 3) if items else ''
    return values


def main():
    OUTPUT.mkdir(parents=True, exist_ok=True)
    scenarios = {name: run for name in SCENARIOS if (run := load(name))}
    if scenarios:
        write_table(OUTPUT / 'scenarios.csv',
                    [row(SCENARIOS[name], [run]) for name, run in scenarios.items()])
    for name, run in scenarios.items():
        trajectory_figure(run, OUTPUT / f'{name}.png')
    if 't4_dynamic' in scenarios:
        timeline_figure(scenarios['t4_dynamic'], OUTPUT / 't4_timeline.png')
    groups = {mode: runs for mode in MODES if (runs := smoothing_runs(mode))}
    if len(groups) == len(MODES):
        write_table(OUTPUT / 'smoothing.csv',
                    [row(MODES[mode], runs) for mode, runs in groups.items()])
        write_table(OUTPUT / 'smoothing_runs.csv',
                    [row(run.name, [run]) for runs in groups.values() for run in runs])
        smoothing_figure(groups, OUTPUT / 't5_smoothing.png')
        smoothing_paths_figure(groups, OUTPUT / 't5_paths.png')
    print(f'Звіт збережено в {OUTPUT}')


if __name__ == '__main__':
    main()
