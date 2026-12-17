from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, FancyBboxPatch, Polygon, Rectangle

plt.rcParams['font.family'] = ['Times New Roman', 'Liberation Serif', 'DejaVu Serif']
HERE = Path(__file__).parent
BLUE, GREEN, SAND, RED, VIOLET = '#e8f0fb', '#e6f4ea', '#faf3e3', '#fbe3e1', '#f1edf7'


class Sheet:

    def __init__(self, width, height):
        self.figure = plt.figure(figsize=(width / 25.4, height / 25.4))
        self.axis = self.figure.add_axes((0, 0, 1, 1))
        self.axis.set(xlim=(0, width), ylim=(0, height))
        self.axis.axis('off')

    def box(self, x1, x2, y1, y2, title, text='', fill='white', rounded=False):
        if rounded:
            shape = FancyBboxPatch((x1 + 2, y1 + 2), x2 - x1 - 4, y2 - y1 - 4, fc=fill, ec='black',
                                   boxstyle='round,pad=2', lw=0.9, zorder=3)
        else:
            shape = Rectangle((x1, y1), x2 - x1, y2 - y1, fc=fill, ec='black', lw=0.9, zorder=3)
        self.axis.add_patch(shape)
        middle, centre = (x1 + x2) / 2, (y1 + y2) / 2
        shift = 2.4 if text else 0
        self.text(middle, centre + shift, title, weight='bold' if text else 'normal', size=11)
        if text:
            self.text(middle, centre - 2.6, text, size=9.5)

    def group(self, x1, x2, y1, y2, title, fill):
        self.axis.add_patch(Rectangle((x1, y1), x2 - x1, y2 - y1, fc=fill, ec='#888888', lw=0.6,
                                      zorder=0))
        self.text(x1 + 2, y2 - 3.2, title, ha='left', style='italic', size=10,
                  bbox={'fc': fill, 'ec': 'none', 'pad': 1})

    def diamond(self, x, y, width, height, text):
        self.axis.add_patch(Polygon(
            [(x - width / 2, y), (x, y + height / 2), (x + width / 2, y), (x, y - height / 2)],
            fc='white', ec='black', lw=0.9, zorder=3))
        self.text(x, y, text)

    def arrow(self, points, both=False, dashed=False, head=True):
        style = '--' if dashed else '-'
        if len(points) > 2:
            self.axis.plot(*zip(*points[:-1]), color='black', lw=0.9, ls=style, zorder=2)
        mark = '<|-|>' if both else '-|>' if head else '-'
        self.axis.annotate('', points[-1], points[-2], zorder=2, arrowprops={
            'arrowstyle': mark + ('' if mark == '-' else ',head_width=0.18,head_length=0.35'),
            'lw': 0.9, 'color': 'black', 'ls': style, 'shrinkA': 0, 'shrinkB': 0})

    def text(self, x, y, text, size=10, ha='center', **style):
        self.axis.text(x, y, text, fontsize=size, ha=ha, va='center', zorder=5,
                       linespacing=1.1, **style)

    def label(self, x, y, text, ha='left', **style):
        self.axis.text(x, y, text, fontsize=9.5, ha=ha, va='center', zorder=6, linespacing=1.05,
                       bbox={'fc': 'white', 'ec': 'none', 'pad': 0.8}, **style)

    def save(self, name):
        self.figure.savefig(HERE / name, dpi=250)
        plt.close(self.figure)


def architecture():
    s = Sheet(170, 152)
    s.group(4, 168, 129, 151, 'Симуляційне середовище', SAND)
    s.box(8, 78, 131, 144, 'Gazebo Harmonic', 'світ maze, дрон Iris, двовимірний LiDAR')
    s.box(94, 164, 131, 144, 'ArduPilot SITL', 'ArduCopter, режими GUIDED і LAND')
    s.group(4, 168, 98, 120, 'Інтеграція з ROS 2', VIOLET)
    s.box(8, 78, 100, 113, 'ros_gz_bridge', 'датчики, TF, час, створення об\'єктів')
    s.box(94, 164, 100, 113, 'micro-ROS Agent', 'теми та сервіси /ap/*')
    s.group(4, 168, 34, 89, 'Картографування, навігація та керування', GREEN)
    s.box(8, 54, 69, 82, 'slam_toolbox', 'карта, TF map → odom')
    s.box(64, 106, 69, 82, 'safety_monitor', 'дані, критична відстань')
    s.box(120, 164, 69, 82, 'mission_manager', 'автомат станів місії')
    s.box(8, 54, 44, 57, 'planner', 'Weighted A*, згладжування')
    s.box(64, 106, 44, 57, 'path_follower', 'команди швидкості')
    s.group(4, 168, 2, 24, 'Експеримент і спостереження', BLUE)
    s.box(8, 54, 4, 17, 'scenario', 'перешкоди сценаріїв T3, T4')
    s.box(64, 106, 4, 17, 'mission_logger', 'журнали, показники')
    s.box(120, 164, 4, 17, 'visualizer, RViz2', 'карта, шлях, стан')
    s.arrow([(78, 137), (94, 137)], both=True)
    s.arrow([(43, 131), (43, 113)], both=True)
    s.arrow([(142, 131), (142, 113)], both=True)
    s.arrow([(31, 100), (31, 82)])
    s.arrow([(72, 100), (72, 82)])
    s.arrow([(142, 100), (142, 82)], both=True)
    s.arrow([(106, 75), (120, 75)])
    s.arrow([(31, 69), (31, 57)])
    s.arrow([(54, 50), (64, 50)])
    s.arrow([(106, 50), (113, 50), (113, 100)])
    s.arrow([(132, 69), (132, 39), (40, 39), (40, 44)])
    s.arrow([(152, 69), (152, 17)])
    s.arrow([(152, 29), (85, 29), (85, 17)])
    s.arrow([(18, 44), (18, 17)])
    s.arrow([(8, 10), (1.5, 10), (1.5, 106), (8, 106)], dashed=True)
    s.save('architecture.png')


def nodes():
    s = Sheet(170, 168)
    for x1, x2, y, name, fill in (
            (8, 42, 150, 'ros_gz_bridge', SAND), (130, 166, 150, 'micro_ros_agent', SAND),
            (8, 42, 114, 'slam_toolbox', GREEN), (64, 100, 114, 'safety_monitor', BLUE),
            (130, 166, 114, 'mission_manager', BLUE), (8, 42, 66, 'planner', BLUE),
            (64, 100, 66, 'path_follower', BLUE), (8, 42, 12, 'scenario', BLUE),
            (64, 100, 12, 'mission_logger', BLUE), (130, 166, 12, 'visualizer', BLUE)):
        s.box(x1, x2, y, y + 12, name, fill=fill, rounded=True)
    s.arrow([(18, 150), (18, 126)])
    s.label(19, 139, '/scan, /tf')
    s.arrow([(42, 156), (82, 156), (82, 126)])
    s.label(81, 139, '/scan, /odometry, /tf', ha='right')
    s.arrow([(18, 114), (18, 78)])
    s.label(19, 106, '/map, /tf')
    s.arrow([(100, 120), (130, 120)])
    s.label(101, 123.5, 'safety/report')
    s.arrow([(160, 150), (160, 126)])
    s.label(159, 133, '/ap/status', ha='right')
    s.arrow([(138, 126), (138, 150)], dashed=True)
    s.label(139, 143, 'сервіси /ap/*')
    s.arrow([(138, 114), (138, 94), (34, 94), (34, 78)])
    s.arrow([(82, 94), (82, 78)])
    s.label(44, 97.5, 'mission/route_request')
    s.arrow([(42, 72), (64, 72)])
    s.label(53, 75.5, 'planner/report', ha='center')
    s.arrow([(100, 75), (125, 75), (125, 154), (130, 154)])
    s.label(125, 104, '/ap/cmd_vel', ha='center')
    s.arrow([(100, 69), (149, 69), (149, 114)])
    s.label(127, 72.5, 'follower/report')
    s.arrow([(34, 66), (34, 54), (160, 54), (160, 114)])
    s.label(72, 57.5, 'planner/report')
    s.arrow([(18, 66), (18, 24)])
    s.label(19, 46, 'planner/report')
    s.arrow([(42, 18), (64, 18)])
    s.label(53, 23.5, 'scenario/\nobstacle', ha='center')
    s.arrow([(166, 120), (168.5, 120), (168.5, 36), (148, 36), (148, 24)])
    s.arrow([(148, 36), (82, 36), (82, 24)])
    s.label(90, 39.5, 'mission/status, mission/waypoint')
    s.arrow([(8, 18), (3, 18), (3, 156), (8, 156)], dashed=True)
    s.label(3.2, 90, 'сервіс /world/maze/create', ha='center', rotation=90)
    s.text(85, 4, 'Суцільна лінія – тема ROS 2, штрихова – виклик сервісу', size=10)
    s.save('nodes.png')


def mission():
    s = Sheet(170, 164)
    left, middle, right = (4, 42), (68, 106), (124, 168)
    for x, column in ((left, (('WAIT_READY', 120), ('SET_GUIDED', 91), ('ARMING', 62),
                              ('TAKEOFF', 33))),
                      (middle, (('PLANNING', 91), ('NAVIGATING', 62), ('WAYPOINT_HOLD', 33),
                                ('LANDING', 4)))):
        for name, y in column:
            s.box(*x, y, y + 12, name, fill=BLUE, rounded=True)
    s.box(*right, 62, 74, 'BLOCKED', fill=SAND, rounded=True)
    s.box(*right, 120, 132, 'EMERGENCY_\nLANDING', fill=RED, rounded=True)
    s.box(*right, 149, 161, 'FAILED', fill=RED, rounded=True)
    s.box(*right, 4, 16, 'COMPLETED', fill=GREEN, rounded=True)
    s.axis.add_patch(Circle((12, 143), 2, color='black'))
    s.arrow([(12, 141), (12, 132)])
    for y, text in ((120, 'дані, сервіси та\npre-arm у нормі'), (91, 'режим GUIDED'),
                    (62, 'двигуни ввімкнено')):
        s.arrow([(20, y), (20, y - 17)])
        s.label(21.5, y - 8.5, text)
    s.arrow([(42, 39), (54, 39), (54, 100), (68, 100)])
    s.label(54, 66, 'висоту набрано', ha='center', rotation=90)
    for y, text in ((91, 'маршрут\nготовий'), (62, 'похибка ≤ 0,2 м'), (33, 'остання\nточка')):
        s.arrow([(87, y), (87, y - 17)])
        s.label(88.5, y - 8.5, text)
    s.arrow([(68, 39), (62, 39), (62, 94), (68, 94)])
    s.label(62, 66, 'є наступна точка', ha='center', rotation=90)
    s.arrow([(106, 68), (124, 68)])
    s.label(115, 78.5, 'шлях\nзаблоковано', ha='center')
    s.arrow([(146, 74), (146, 97), (106, 97)])
    s.label(146, 86, 'дрон зупинився', ha='center')
    s.arrow([(87, 103), (87, 126), (124, 126)])
    s.label(87, 113, 'з будь-якого стану польоту: втрата даних,\n'
                     'критична відстань, маршруту немає 15 с, тайм-аут', ha='center')
    s.arrow([(146, 132), (146, 149)])
    s.label(147.5, 140.5, 'приземлено')
    s.arrow([(28, 132), (28, 155), (124, 155)])
    s.label(75, 155, 'тайм-аут підготовки (WAIT_READY, SET_GUIDED, ARMING)', ha='center')
    s.arrow([(106, 10), (124, 10)])
    s.label(115, 20, 'приземлено', ha='center')
    s.save('mission.png')


def algorithm():
    s = Sheet(160, 190)
    s.box(40, 120, 176, 188, 'Карта SLAM, останні скани LiDAR,\nположення дрона, ціль', rounded=True)
    s.box(40, 120, 158, 170, 'Об\'єднання карти зі сканами,\nрозширення карти до цілі')
    s.box(40, 120, 140, 152, 'Відстань до перешкод (EDT),\nзаборона клітин ближче 0,5 м')
    s.diamond(80, 125, 56, 18, 'Старт і ціль\nдозволені?')
    s.diamond(80, 99, 56, 18, 'Черга\nпорожня?')
    s.box(40, 120, 72, 84, 'Вилучення клітини з найменшою\nоцінкою f = g + 1,5·h')
    s.diamond(80, 57, 56, 18, 'Це ціль?')
    s.box(40, 120, 30, 42, 'Відновлення шляху, з\'єднання прямих ділянок,\nзгладжування (0, 1 або n ітерацій)')
    s.box(50, 110, 12, 24, 'Маршрут READY', rounded=True)
    s.box(124, 158, 91, 107, 'NOT_FOUND,\nповтор через 1 с', rounded=True)
    s.box(2, 36, 70, 86, 'Оновлення g\nдля 8 сусідів')
    for y1, y2 in ((176, 170), (158, 152), (140, 134), (116, 108), (90, 84), (72, 66), (48, 42),
                   (30, 24)):
        s.arrow([(80, y1), (80, y2)])
    s.arrow([(108, 125), (141, 125), (141, 107)])
    s.arrow([(108, 99), (124, 99)])
    s.arrow([(52, 57), (19, 57), (19, 70)])
    s.arrow([(19, 86), (19, 99), (52, 99)])
    s.label(84, 112.5, 'так')
    s.label(84, 87, 'ні')
    s.label(84, 45, 'так')
    s.label(122, 128, 'ні')
    s.label(112, 102, 'так')
    s.label(36, 60, 'ні')
    s.axis.set_ylim(10, 190)
    s.save('algorithm.png')


if __name__ == '__main__':
    for draw in (architecture, nodes, mission, algorithm):
        draw()
