import math
import unittest

from route_geometry import Grid, Pose, Route, blocked_interval, candidates, segment_clear, within


class RouteGeometryTests(unittest.TestCase):
    def setUp(self):
        self.width = 80
        self.height = 60
        self.cells = [0] * (self.width * self.height)
        self.grid = Grid(self.width, self.height, .05, Pose(0, 0), self.cells)
        self.route = Route([Pose(.5, 1), Pose(3.5, 1)])
        self.r = .27
        self.step = .025

    def put(self, x, y, cost):
        self.cells[round(y / .05) * self.width + round(x / .05)] = cost

    def test_hits_when_next_centerline_is_clear_but_footprint_is_not(self):
        self.put(1.4, 1.20, 100)
        self.assertIsNone(blocked_interval(self.route, self.grid, 0, .5, self.r, self.step))
        first, last = blocked_interval(self.route, self.grid, 0, 3, self.r, self.step)
        self.assertLess(first, .9)
        self.assertGreater(last, .9)

    def test_rejoin_is_after_obstacle_and_has_clear_continuation(self):
        self.put(1.4, 1.0, 100)
        self.put(1.95, 1.0, 100)
        _, last = blocked_interval(self.route, self.grid, 0, 3, self.r, self.step)
        entries = list(candidates(self.route, self.grid, last, .15, .40, self.r, self.step, 3))
        self.assertEqual(len(entries), 3)
        self.assertGreater(entries[0], 1.95 - .5)
        suffix = self.route.suffix(entries[0])
        self.assertAlmostEqual(suffix[0].x, entries[0] + .5)
        self.assertEqual(suffix[-1], self.route.poses[-1])

    def test_blocked_remaining_route_has_no_candidate(self):
        for i in range(29, 72):
            self.cells[20 * self.width + i] = 100
        _, last = blocked_interval(self.route, self.grid, 0, 3, self.r, self.step)
        self.assertEqual(list(candidates(self.route, self.grid, last, .15, .4, self.r, self.step, 5)), [])

    def test_unknown_and_outside_are_closed_and_inflation_is_not_an_obstacle_cell(self):
        self.put(1.4, 1.0, 99)
        self.assertTrue(self.grid.clear(Pose(1.4, 1), self.r))
        self.put(1.4, 1.0, -1)
        self.assertFalse(self.grid.clear(Pose(1.4, 1), self.r))
        self.assertFalse(self.grid.clear(Pose(.1, 1), self.r))

    def test_rejects_candidate_path_that_crosses_obstacle_between_vertices(self):
        self.put(1.4, 1.0, 100)
        self.assertFalse(segment_clear(self.grid, Pose(.5, 1), Pose(2.1, 1), self.r, self.step))
        self.assertTrue(segment_clear(self.grid, Pose(.5, 1.6), Pose(2.1, 1.6), self.r, self.step))

    def test_rotated_grid_origin(self):
        grid = Grid(2, 2, 1, Pose(3, 0, math.pi / 2), [100, 0, 0, 0])
        self.assertFalse(grid.clear(Pose(2.5, .5), .1))
        self.assertTrue(grid.clear(Pose(2.5, 1.5), .1))

    def test_rejoin_checks_position_and_wrapped_yaw(self):
        goal = Pose(1, 1, math.pi - .08)
        self.assertTrue(within(Pose(1.05, 1, -math.pi + .08), goal, .08, .25))
        self.assertFalse(within(Pose(1.10, 1, goal.yaw), goal, .08, .25))
        self.assertFalse(within(Pose(1, 1, goal.yaw - .26), goal, .08, .25))

    def test_progress_does_not_jump_to_a_nearby_later_leg(self):
        route = Route([Pose(0, 0), Pose(1, 0), Pose(1, .05), Pose(0, .05)])
        self.assertLessEqual(route.advance(0, Pose(.2, .05), .12), .12)

    def test_supplied_goal_yaw_is_not_replaced_by_route_tangent(self):
        route = Route([Pose(0, 0), Pose(1, 0), Pose(1, 0, 1.57)])
        self.assertEqual(route.at(.9).yaw, 0)
        self.assertEqual(route.suffix(.9)[-1].yaw, 1.57)


if __name__ == '__main__':
    unittest.main()
