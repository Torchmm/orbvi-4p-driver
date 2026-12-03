"""Architectural checks for independently buildable source ownership."""
from pathlib import Path
import re
import unittest

ROOT = next(p for p in Path(__file__).resolve().parents if (p / 'board').is_dir())


class ProjectLayout(unittest.TestCase):
    def test_three_project_entries(self):
        for relative in ('protocol/CMakeLists.txt', 'host/CMakeLists.txt',
                         'board/build-board.sh', 'host/ros2_ws/src/orbvi_usb_ros/package.xml'):
            self.assertTrue((ROOT / relative).is_file(), relative)

    def test_shared_implementation_has_one_owner(self):
        for name in ('protocol.cpp', 'control_protocol.cpp', 'stream_parser.cpp',
                     'raw10.cpp', 'raw8_uvc.cpp'):
            self.assertTrue((ROOT / 'protocol/src' / name).is_file(), name)
            self.assertFalse((ROOT / 'src' / name).exists(), name)
            self.assertFalse((ROOT / 'host/src' / name).exists(), name)
        self.assertFalse((ROOT / 'ros2_ws').exists())

    def test_board_build_does_not_consume_host(self):
        for name in ('board/build-board.sh', 'board/time_sync/build_observers.sh'):
            source = (ROOT / name).read_text(encoding='utf-8')
            self.assertNotIn('/host/', source, name)
            self.assertNotIn('/ros2_ws/', source, name)
            self.assertIn('/protocol/', source, name)

    def test_ros_uses_shared_build_targets(self):
        for package in ('orbvi_usb_ros', 'orbvi_time_sync'):
            path = ROOT / 'host/ros2_ws/src' / package / 'CMakeLists.txt'
            self.assertTrue(path.is_file(), str(path))
            source = path.read_text(encoding='utf-8')
            self.assertIn('protocol', source)
            self.assertNotIn('/src/protocol.cpp', source)
            self.assertNotIn('/src/clock_sync.cpp', source)

    def test_board_build_source_arguments_exist(self):
        variables = {
            'board/build-board.sh': {'board_root': ROOT / 'board', 'orbvi_root': ROOT},
            'board/build-host-tests.sh': {'root': ROOT / 'board', 'orbvi_root': ROOT},
            'board/time_sync/build_observers.sh': {'project_dir': ROOT},
            'board/uvc/build-board.sh': {'root': ROOT, 'here': ROOT / 'board/uvc'},
        }
        for script, values in variables.items():
            text = (ROOT / script).read_text(encoding='utf-8')
            for variable, base in values.items():
                pattern = r'\$(?:\{' + variable + r'\}|' + variable + r')/([^"\s]+\.(?:cpp|c))'
                for suffix in re.findall(pattern, text):
                    self.assertTrue((base / suffix).is_file(), f'{script}: {base / suffix}')

    def test_sdk_is_owned_by_board(self):
        self.assertFalse((ROOT / 'vendor').exists())
        self.assertTrue((ROOT / 'board/vendor/x5/include/hbn_api.h').is_file())
        for script in ('board/build-board.sh', 'board/build-host-tests.sh',
                       'scripts/build_all.sh'):
            source = (ROOT / script).read_text(encoding='utf-8')
            self.assertIn('/board/vendor/x5', source, script)


if __name__ == '__main__':
    unittest.main()
