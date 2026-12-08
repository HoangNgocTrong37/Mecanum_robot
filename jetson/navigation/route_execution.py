"""Select which path to execute; ROS actions and the velocity gate live in the adapter."""
import math
import time

from route_geometry import Route, blocked_interval, segment_clear, within

# Initial low-speed trial values, not measured stopping guarantees.
RADIUS = math.hypot(0.14 + 0.02, 0.16 + 0.02) + 0.03
STEP, LOOK_AHEAD, ENTRY_STEP = 0.025, 0.40, 0.15
ENTRY_XY, ENTRY_YAW, MAX_CANDIDATES = 0.08, 0.25, 5
MAX_SEARCH, MAX_TRIAL, MAX_DETOURS = 8.0, 120.0, 3


class StopTrial(RuntimeError):
    pass


def run_trial(port, deadline):
    """Drive the stop/plan/rejoin loop using the fail-closed controller adapter."""
    progress = 0.0
    route = port.route
    detours = 0
    reconnect = False
    retry_after = 0.0
    data = port.wait_stopped()
    if data[0].distance(route.at(0)) > .20:
        raise StopTrial('Xe cách đầu tuyến quá 0,20 m. Lập lại tuyến gốc.')

    while port.running() and time.monotonic() < deadline:
        pose, grid = data[:2]
        if within(pose, route.at(route.length), ENTRY_XY, ENTRY_YAW) and (
                progress >= route.length - 0.12):
            port.state('ARRIVED')
            return
        blocked = blocked_interval(route, grid, progress, progress + LOOK_AHEAD, RADIUS, STEP)
        if blocked or reconnect:
            if detours >= MAX_DETOURS:
                raise StopTrial('Đã đạt giới hạn số lần tìm đường vòng.')
            block = (blocked_interval(route, grid, progress, route.length, RADIUS, STEP)
                     if blocked else None)
            detours += 1
            reconnect = True
            chosen = port.find_detour(pose, grid, progress, max(block[1] if block else progress,
                                                                retry_after))
            data = port.wait_stopped()
            if chosen is None:
                continue
            if not port.near_clear():
                raise StopTrial('Có đường vòng nhưng vùng dừng gần của tay cầm vẫn bị chắn.')
            entry, detour = chosen
            if (data[0].distance(detour.at(0)) > .12
                    or blocked_interval(detour, data[1], 0, detour.length, RADIUS, STEP)):
                continue
            outcome = port.track(detour, 'FOLLOW_DETOUR', deadline)
            data = port.wait_stopped()
            if outcome == 'DONE':
                port.state('REJOIN_CHECK', f's={entry:.2f}')
                if (within(data[0], route.at(entry), ENTRY_XY, ENTRY_YAW)
                        and segment_clear(data[1], data[0], route.at(entry), RADIUS, STEP)
                        and not blocked_interval(route, data[1], entry,
                                                 entry + LOOK_AHEAD, RADIUS, STEP)):
                    progress, reconnect, retry_after = entry, False, 0.0
                else:
                    retry_after = entry
                    port.state('REJOIN_REJECTED', 'Thử mốc phía sau trong giới hạn lượt.')
            elif outcome not in ('BLOCKED', 'STALE'):
                raise StopTrial(f'Dừng khi bám đường vòng: {outcome}')
            # While off the original route, require an explicit rejoin even
            # if the original blockage clears before the next attempt.
            continue

        def advance(offset):
            nonlocal progress
            progress = max(progress, start + offset)

        start = progress
        part = Route(route.suffix(start))
        if len(part.poses) < 2:
            raise StopTrial('Xe lệch khỏi tư thế đích hoặc không còn đoạn tuyến hợp lệ.')
        outcome = port.track(part, 'FOLLOW_ROUTE', deadline, advance)
        data = port.wait_stopped()
        if outcome == 'DONE':
            if within(data[0], route.at(route.length), ENTRY_XY, ENTRY_YAW):
                port.state('ARRIVED')
                return
            raise StopTrial('Nav2 kết thúc nhưng tư thế đích ngoài dung sai.')
        if outcome in ('CONTROLLER_FAILED', 'NEAR_STOP') and blocked_interval(
                route, data[1], progress, progress + LOOK_AHEAD, RADIUS, STEP):
            continue
        if outcome not in ('BLOCKED', 'STALE'):
            raise StopTrial(f'Dừng khi bám tuyến gốc: {outcome}')
    raise StopTrial('Lượt thử quá thời hạn.')
