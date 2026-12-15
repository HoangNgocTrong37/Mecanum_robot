import csv
import json
import math
import sqlite3
import statistics
from pathlib import Path
import numpy as np
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.ticker import FuncFormatter

root = Path(__file__).parent
old = root / 'old_TN3'
results = []
figure, axes = plt.subplots(figsize=(9, 6))
colors = {'N': '#888888', 'G': '#1976d2', 'O': '#ff9800', 'G+PI': '#2e7d32'}
shown = set()

def average_pose(points):
    return (statistics.mean(p[0] for p in points), statistics.mean(p[1] for p in points),
            math.atan2(statistics.mean(math.sin(p[2]) for p in points), statistics.mean(math.cos(p[2]) for p in points)))

def local_pose(point, origin):
    dx, dy = point[0] - origin[0], point[1] - origin[1]
    c, s = math.cos(origin[2]), math.sin(origin[2])
    return c * dx + s * dy, -s * dx + c * dy, math.remainder(point[2] - origin[2], 2 * math.pi)

def plot_path(points, origin, mode):
    xy = [local_pose(p, origin) for p in points]
    axes.plot([0] + [p[0] for p in xy], [0] + [p[1] for p in xy], color=colors[mode],
              alpha=.75, label=mode if mode not in shown else None)
    shown.add(mode)

def bag_odom(folder):
    output = []
    for path in folder.glob('*.db3'):
        database = sqlite3.connect(path)
        topic = database.execute("SELECT id FROM topics WHERE name='/odom_lidar'").fetchone()[0]
        for (data,) in database.execute('SELECT data FROM messages WHERE topic_id=? ORDER BY timestamp', (topic,)):
            msg = deserialize_message(data, Odometry)
            q = msg.pose.pose.orientation
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            output.append((msg.header.stamp.sec + msg.header.stamp.nanosec/1e9,
                           msg.pose.pose.position.x, msg.pose.pose.position.y, yaw))
        database.close()
    return output

for row in csv.DictReader((old / 'ket_qua_tung_luot.csv').open()):
    name = row['luot']; mode = name[0]
    results.append({'run': name, 'mode': mode, 'dx_m': float(row['dx_rf2o_m']),
                    'dy_cm': float(row['dy_rf2o_cm']), 'abs_theta_deg': abs(float(row['dtheta_rf2o_deg']))})
    poses = list(csv.DictReader((old / (name + '_pose.csv')).open()))
    before = [float(r['odom_stamp']) for r in poses if r['phase'] == 'before' and float(r['elapsed']) >= 1]
    after = [float(r['odom_stamp']) for r in poses if r['phase'] == 'after' and float(r['elapsed']) >= 9]
    odom = bag_odom(old / (name + '_bag'))
    origin = average_pose([p[1:] for p in odom if min(before) <= p[0] <= max(before)])
    plot_path([p[1:] for p in odom if max(before) <= p[0] <= max(after)], origin, mode)

for path in sorted(root.glob('*/summary.json')):
    summary = json.loads(path.read_text())
    if summary['status'] != 'ok' or len(summary['cases']) != 1:
        continue
    case = summary['cases'][0]
    rows = list(csv.DictReader((path.parent / 'odom.csv').open()))
    means = []
    for phase in ['pre_stop', 'post_stop']:
        samples = [r for r in rows if r['phase'] == phase]
        end = max(float(r['monotonic']) for r in samples)
        points = [(float(r['x']), float(r['y']), float(r['yaw'])) for r in samples if float(r['monotonic']) >= end - 2]
        if len(points) < 8:
            raise RuntimeError('Not enough native odometry samples')
        means.append(average_pose(points))
    delta = local_pose(means[1], means[0])
    results.append({'run': case['name'], 'mode': 'G+PI', 'dx_m': delta[0], 'dy_cm': delta[1]*100,
                    'abs_theta_deg': abs(math.degrees(delta[2]))})
    plot_path([(float(r['x']), float(r['y']), float(r['yaw'])) for r in rows if r['phase'] in ['step', 'post_stop']], means[0], 'G+PI')

with (root / 'per_trial.csv').open('w', newline='') as output:
    writer = csv.DictWriter(output, fieldnames=['run', 'mode', 'dx_m', 'dy_cm', 'abs_theta_deg'])
    writer.writeheader(); writer.writerows(results)
summary_rows = []
for mode in colors:
    samples = [r for r in results if r['mode'] == mode]
    if not samples:
        continue
    item = {'mode': mode, 'n': len(samples)}
    for field in ['dx_m', 'dy_cm', 'abs_theta_deg']:
        values = [r[field] for r in samples]
        item[field + '_mean'] = statistics.mean(values)
        item[field + '_sd'] = statistics.stdev(values) if len(values) > 1 else None
    summary_rows.append(item)
(root / 'table_4_7.json').write_text(json.dumps(summary_rows, indent=2))
axes.set(xlabel='Quãng tiến Δx (m)', ylabel='Lệch ngang Δy (m)', title='TN3 — Quỹ đạo RF2O chuẩn hóa theo tư thế xuất phát')
axes.axis('equal'); axes.grid(alpha=.25); axes.legend()
formatter = FuncFormatter(lambda value, _: f'{value:.2f}'.replace('.', ','))
axes.xaxis.set_major_formatter(formatter); axes.yaxis.set_major_formatter(formatter)
figure.tight_layout(); figure.savefig(root / 'figure_4_3.png', dpi=200); figure.savefig(root / 'figure_4_3.pdf')
print(json.dumps(summary_rows, indent=2))
