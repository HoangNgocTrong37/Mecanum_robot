import importlib.util
import json
from pathlib import Path
import tempfile
import unittest
import ast
from concurrent.futures import Future
from types import SimpleNamespace as NS


module = Path(__file__).resolve().parents[1] / 'route_selection.py'
spec = importlib.util.spec_from_file_location('route_selection', module)
selection = importlib.util.module_from_spec(spec)
spec.loader.exec_module(selection)


class RouteSelectionTests(unittest.TestCase):
    def test_rejects_invalid_or_empty_route(self):
        for points in ([], [[0, 1]], [[True, 0, 0]], [[0, float('nan'), 0]], [[0, 0, 0]] * 51):
            with self.assertRaises(ValueError):
                selection.validate_waypoints(points)

    def test_atomic_save_preserves_waypoint_order_and_headings(self):
        with tempfile.TemporaryDirectory() as root:
            path = Path(root) / 'route.json'
            points = [[.5, 0, 0], [.5, .5, 1.57], [0, .5, 3.14]]
            selection.save_route(path, 'current', points, [[0, 0, 0], *points])
            saved = path.read_bytes()
            with self.assertRaises(ValueError):
                selection.save_route(path, 'bad', points, [[10, 10, 0]])
            self.assertEqual(path.read_bytes(), saved)
            actual, _ = selection.validate_route(json.loads(saved))
            self.assertEqual(actual, points)
            self.assertEqual(list(Path(root).iterdir()), [path])

    def test_late_planner_reply_cannot_replace_new_selection(self):
        source = ast.parse((module.parent / 'stream_map.py').read_text())
        function = next(node for node in source.body
                        if isinstance(node, ast.FunctionDef) and node.name == 'request_route')
        tree = ast.Module(body=[function], type_ignores=[])
        requests, replies, events = [], [], []

        class Planner:
            def server_is_ready(self):
                return True

            def send_goal_async(self, request):
                requests.append(request)
                accepted = Future()
                finished = Future()
                replies.append((accepted, finished))
                return accepted

        def message(x, y, yaw):
            return NS(pose=NS(position=NS(x=x, y=y),
                              orientation=NS(x=0, y=0, z=math.sin(yaw/2), w=math.cos(yaw/2))))

        import math
        with tempfile.TemporaryDirectory() as root:
            filename = Path(root) / 'route.json'
            scope = {'busy': lambda: False, 'validate_waypoints': selection.validate_waypoints,
                     'selected_path': filename, 'planner': Planner(),
                     'status': lambda *args, **kwargs: events.append((args, kwargs)),
                     'ComputePathToPose': NS(Goal=lambda: NS(use_start=False)),
                     'make_pose': lambda point: message(*point), 'GoalStatus': NS(STATUS_SUCCEEDED=4),
                     'math': math, 'save_route': selection.save_route,
                     'NamedTemporaryFile': tempfile.NamedTemporaryFile, 'FilePath':
                     lambda _: Path(root) / 'legacy.json', 'json': json,
                     'Path': lambda: NS(poses=[]), 'send_plan': lambda _: None}

            def clear():
                scope['revision'] = None
                filename.unlink(missing_ok=True)

            scope['clear_selection'] = clear
            exec(compile(tree, '<planner-selection-test>', 'exec'), scope)
            request = scope['request_route']
            request({'revision': 'old', 'route': [[1, 0, 0]]})
            replies[0][0].set_result(NS(accepted=True, get_result_async=lambda: replies[0][1]))
            request({'revision': 'new', 'route': [[0, 1, 0]]})
            replies[1][0].set_result(NS(accepted=True, get_result_async=lambda: replies[1][1]))
            replies[1][1].set_result(NS(status=4, result=NS(path=NS(poses=[message(0, 1, 0)]))))
            replies[0][1].set_result(NS(status=4, result=NS(path=NS(poses=[message(1, 0, 0)]))))
            self.assertEqual(json.loads(filename.read_text())['revision'], 'new')


if __name__ == '__main__':
    unittest.main()
