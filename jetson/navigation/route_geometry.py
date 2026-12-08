"""Planar geometry for route detours; no ROS dependencies."""
import bisect
import math
from dataclasses import dataclass


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    yaw: float = 0.0

    def distance(self, other):
        return math.hypot(self.x - other.x, self.y - other.y)


class Route:
    def __init__(self, poses):
        self.poses = [poses[0]]
        self.s = [0.0]
        for pose in poses[1:]:
            length = pose.distance(self.poses[-1])
            if length < 1e-5:
                self.poses[-1] = pose
                continue
            self.poses.append(pose)
            self.s.append(self.s[-1] + length)
        self.length = self.s[-1]

    def at(self, station):
        if station >= self.length:
            return self.poses[-1]
        i = max(0, bisect.bisect_right(self.s, station) - 1)
        a, b = self.poses[i:i + 2]
        fraction = (max(0.0, station) - self.s[i]) / (self.s[i + 1] - self.s[i])
        return Pose(a.x + fraction * (b.x - a.x), a.y + fraction * (b.y - a.y),
                    math.atan2(b.y - a.y, b.x - a.x))

    def samples(self, start, end, step):
        end = min(self.length, end)
        # Include vertices: a short corner must not be replaced by a chord.
        first_vertex = bisect.bisect_right(self.s, start)
        last_vertex = bisect.bisect_left(self.s, end)
        stations = [start, *self.s[first_vertex:last_vertex], end]
        yield start, self.at(start)
        for a, b in zip(stations, stations[1:]):
            count = math.ceil((b - a) / step)
            for k in range(1, count + 1):
                s = a + (b - a) * k / count
                yield s, self.at(s)

    def suffix(self, station):
        return [self.at(station), *self.poses[bisect.bisect_right(self.s, station):]]

    def advance(self, station, pose, distance):
        return min(self.samples(station, station + distance, 0.02),
                   key=lambda item: item[1].distance(pose))[0]


@dataclass(frozen=True)
class Grid:
    width: int
    height: int
    resolution: float
    origin: Pose
    data: object

    def clear(self, pose, radius):
        # Intersect a conservative disk with occupied cell squares, including
        # unknown cells and space beyond the published map.
        dx, dy = pose.x - self.origin.x, pose.y - self.origin.y
        c, s = math.cos(self.origin.yaw), math.sin(self.origin.yaw)
        x, y = c * dx + s * dy, -s * dx + c * dy
        r = self.resolution
        for j in range(math.floor((y - radius) / r), math.floor((y + radius) / r) + 1):
            ey = max(j * r - y, 0.0, y - (j + 1) * r)
            for i in range(math.floor((x - radius) / r), math.floor((x + radius) / r) + 1):
                ex = max(i * r - x, 0.0, x - (i + 1) * r)
                if ex * ex + ey * ey > radius * radius:
                    continue
                if not (0 <= i < self.width and 0 <= j < self.height):
                    return False
                if self.data[j * self.width + i] in (-1, 100):
                    return False
        return True


def segment_clear(grid, a, b, radius, step):
    route = Route([a, b])
    return all(grid.clear(p, radius + step / 2) for _, p in route.samples(0.0, route.length, step))


def blocked_interval(route, grid, start, end, radius, step):
    """Return the first obstructed station and the last sample in that block."""
    first = last = None
    for s, pose in route.samples(start, end, step):
        if not grid.clear(pose, radius + step / 2):
            if first is None:
                first = s
            last = s
        elif first is not None:
            return first, last
    return (first, last) if first is not None else None


def candidates(route, grid, last_blocked, spacing, horizon, radius, step, max_attempts):
    """Yield only clear entries whose next part of the original route is clear."""
    station = last_blocked + spacing
    yielded = 0
    while station < route.length - spacing / 2 and yielded < max_attempts:
        if not blocked_interval(route, grid, station, station + horizon, radius, step):
            yielded += 1
            yield station
        station += spacing


def within(pose, goal, xy_tol, yaw_tol):
    return pose.distance(goal) <= xy_tol and abs(wrap(pose.yaw - goal.yaw)) <= yaw_tol
