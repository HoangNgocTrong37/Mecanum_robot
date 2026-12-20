"""Validate customer route selections independently of ROS and Qt."""
import json
import math
from pathlib import Path
from tempfile import NamedTemporaryFile


def validate_waypoints(points):
    if not isinstance(points, list) or not 1 <= len(points) <= 50:
        raise ValueError('Chọn từ 1 đến 50 điểm đích.')
    result = []
    for point in points:
        if not isinstance(point, (list, tuple)) or len(point) != 3 or not all(
            type(v) in (int, float) and math.isfinite(v) for v in point
        ):
            raise ValueError('Mỗi điểm cần tọa độ x, y và hướng hợp lệ.')
        result.append([float(point[0]), float(point[1]), math.remainder(point[2], 2 * math.pi)])
    return result


def validate_route(data):
    if not isinstance(data, dict) or data.get('version') != 1 or not data.get('revision'):
        raise ValueError('Tuyến chưa được lập hoặc phiên bản không hợp lệ.')
    waypoints = validate_waypoints(data.get('waypoints'))
    path = data.get('path')
    if not isinstance(path, list) or not path:
        raise ValueError('Chưa có quỹ đạo xem trước.')
    for point in path:
        if not isinstance(point, list) or len(point) != 3 or not all(
            type(v) in (int, float) and math.isfinite(v) for v in point
        ):
            raise ValueError('Quỹ đạo xem trước không hợp lệ.')
    if math.hypot(path[-1][0] - waypoints[-1][0], path[-1][1] - waypoints[-1][1]) > 0.25:
        raise ValueError('Điểm cuối quỹ đạo không khớp đích đã chọn.')
    return waypoints, path


def save_route(filename, revision, waypoints, path):
    data = {'version': 1, 'revision': revision, 'waypoints': waypoints, 'path': path}
    validate_route(data)
    filename = Path(filename)
    temporary = None
    try:
        with NamedTemporaryFile(mode='w', dir=filename.parent, delete=False) as output:
            temporary = Path(output.name)
            json.dump(data, output)
        temporary.replace(filename)
    finally:
        if temporary is not None and temporary.exists():
            temporary.unlink()
