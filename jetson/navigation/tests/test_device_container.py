import copy
import importlib.util
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch


spec = importlib.util.spec_from_file_location('ensure_lidar_container',
    Path(__file__).resolve().parents[1] / 'ensure_lidar_container.py')
devices = importlib.util.module_from_spec(spec)
spec.loader.exec_module(devices)


class DeviceContainerTests(unittest.TestCase):
    def exercise(self, fail_create=False):
        old = {'Config': {'Image': 'base-image', 'Cmd': ['sleep', 'infinity']},
               'State': {'Running': False},
               'HostConfig': {'NetworkMode': 'host', 'Binds': ['/test:/results'],
                   'Devices': [{'PathOnHost': '/dev/zero', 'PathInContainer': '/dev/rplidar'}]},
               'Mounts': [{'Type': 'bind'}]}
        calls = []

        def request(method, path, body=None):
            calls.append((method, path, copy.deepcopy(body)))
            if method == 'GET':
                return copy.deepcopy(old)
            if path.startswith('/commit?'):
                return {'Id': 'full-runtime-snapshot'}
            if path.startswith('/containers/create'):
                if fail_create:
                    raise RuntimeError('Simulated Docker failure')
                return {'Id': 'replacement'}

        with tempfile.TemporaryDirectory() as root, \
             patch.object(devices.Path, 'home', return_value=Path(root)), \
             patch.dict(os.environ, {'LIDAR_DEVICE': '/dev/null'}), \
             patch.object(sys, 'argv', ['ensure_lidar_container.py']), \
             patch.object(devices, 'request', side_effect=request):
            if fail_create:
                with self.assertRaises(RuntimeError):
                    devices.main()
            else:
                devices.main()
        return calls

    def test_usb_recreation_preserves_container_packages_and_mounts(self):
        calls = self.exercise()
        create = next(body for _, path, body in calls if path.startswith('/containers/create'))
        self.assertEqual(create['Image'], 'full-runtime-snapshot')
        self.assertEqual(create['HostConfig']['Binds'], ['/test:/results'])
        self.assertEqual(create['HostConfig']['Devices'][0]['PathOnHost'], '/dev/null')
        self.assertLess(next(i for i, (_, p, _) in enumerate(calls) if p.startswith('/commit?')),
                        next(i for i, (_, p, _) in enumerate(calls) if p.startswith('/containers/create')))

    def test_failed_creation_restores_original_container_name(self):
        calls = self.exercise(fail_create=True)
        self.assertTrue(calls[-1][1].endswith('/rename?name=lidar-ros'))


if __name__ == '__main__':
    unittest.main()
