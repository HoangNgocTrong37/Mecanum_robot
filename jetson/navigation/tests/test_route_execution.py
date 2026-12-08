import time
import unittest

from route_execution import StopTrial, run_trial
from route_geometry import Grid, Pose, Route


class SimulatedPort:
    """Inject a newly observed obstacle after starting the original route."""

    def __init__(self, failure=None):
        self.route = Route([Pose(.5, 1), Pose(3.5, 1, .50)])
        self.pose = self.route.at(0)
        self.cells = [0] * (80 * 60)
        self.grid = Grid(80, 60, .05, Pose(0, 0), self.cells)
        self.failure = failure
        self.events = []
        self.follow_starts = []
        self.plan_attempts = []
        self.entry = None

    def running(self):
        return True

    def state(self, name, detail=''):
        self.events.append(name)

    def wait_stopped(self):
        self.events.append('HOLD_STOP')
        return self.pose, self.grid, 0.0, 0.0

    def near_clear(self):
        return self.failure != 'NEAR_STOP'

    def find_detour(self, pose, grid, progress, blocked_end):
        self.events.append('PLAN_DETOUR')
        self.plan_attempts.append((progress, blocked_end))
        if self.failure == 'TRAPPED':
            raise StopTrial('no acceptable rejoin')
        self.entry = 1.9 if len(self.plan_attempts) == 1 else 2.3
        entry = self.route.at(self.entry)
        return self.entry, Route([pose, Pose(pose.x, 1.6), Pose(entry.x, 1.6), entry])

    def track(self, route, state, deadline, progress=None):
        self.events.append(state)
        self.follow_starts.append(route.at(0))
        if len(self.follow_starts) == 1 and self.failure != 'CLEAR':
            self.pose = route.at(.40)
            progress(.40)
            self.cells[20 * 80 + 31] = 100  # x=1.55, newly discovered
            return 'BLOCKED'
        self.pose = route.at(route.length)
        if state == 'FOLLOW_DETOUR' and self.failure == 'YAW' and len(self.plan_attempts) == 1:
            self.pose = Pose(self.pose.x, self.pose.y, self.pose.yaw + .4)
        if state == 'FOLLOW_DETOUR' and self.failure == 'REBLOCK' and len(self.plan_attempts) == 1:
            self.cells[20 * 80 + 31] = 0  # original clears, but do not jump back to its prefix
            self.pose = Pose(self.pose.x, 1.6)
            return 'BLOCKED'
        return 'DONE'


class RouteExecutionTests(unittest.TestCase):
    def run_once(self, port):
        run_trial(port, time.monotonic() + 1.0)

    def test_nominal_route_does_not_invoke_planner(self):
        port = SimulatedPort('CLEAR')
        self.run_once(port)
        self.assertEqual(port.events, ['HOLD_STOP', 'FOLLOW_ROUTE', 'HOLD_STOP', 'ARRIVED'])

    def test_stops_then_plans_then_rejoins_the_original_suffix(self):
        port = SimulatedPort()
        self.run_once(port)
        self.assertEqual(port.events, ['HOLD_STOP', 'FOLLOW_ROUTE', 'HOLD_STOP', 'PLAN_DETOUR',
                                       'HOLD_STOP', 'FOLLOW_DETOUR', 'HOLD_STOP', 'REJOIN_CHECK',
                                       'FOLLOW_ROUTE', 'HOLD_STOP', 'ARRIVED'])
        self.assertEqual(port.follow_starts[-1], port.route.at(port.entry))
        self.assertEqual(port.pose, port.route.poses[-1])

    def test_no_detour_remains_stopped(self):
        port = SimulatedPort('TRAPPED')
        with self.assertRaises(StopTrial):
            self.run_once(port)
        self.assertEqual(port.events, ['HOLD_STOP', 'FOLLOW_ROUTE', 'HOLD_STOP', 'PLAN_DETOUR'])

    def test_near_field_guard_vetoes_motion_even_with_a_valid_plan(self):
        port = SimulatedPort('NEAR_STOP')
        with self.assertRaises(StopTrial):
            self.run_once(port)
        self.assertNotIn('FOLLOW_DETOUR', port.events)

    def test_bad_heading_does_not_unlock_the_original_suffix(self):
        port = SimulatedPort('YAW')
        self.run_once(port)
        self.assertEqual(port.events.count('REJOIN_REJECTED'), 1)
        self.assertEqual(port.events.count('PLAN_DETOUR'), 2)
        self.assertGreaterEqual(port.plan_attempts[1][1], 1.9)
        self.assertEqual(port.events[-1], 'ARRIVED')

    def test_second_block_requires_rejoin_even_if_original_obstacle_clears(self):
        port = SimulatedPort('REBLOCK')
        self.run_once(port)
        self.assertEqual(port.events.count('PLAN_DETOUR'), 2)
        self.assertEqual(port.events.count('FOLLOW_ROUTE'), 2)
        self.assertEqual(port.follow_starts[-1], port.route.at(port.entry))


if __name__ == '__main__':
    unittest.main()
