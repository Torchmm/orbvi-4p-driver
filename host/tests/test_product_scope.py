from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[2]

class ProductScopeTest(unittest.TestCase):
    def test_active_builds_do_not_offer_lidar(self):
        files = ['protocol/CMakeLists.txt', 'host/CMakeLists.txt',
                 'protocol/tests/package_consumer/CMakeLists.txt',
                 'protocol/tests/package_consumer/main.cpp',
                 'host/src/time_sync_analyze_main.cpp',
                 'host/ros2_ws/src/orbvi_time_sync/CMakeLists.txt',
                 'host/ros2_ws/src/orbvi_time_sync_msgs/CMakeLists.txt',
                 'host/tools/time_sync/build_time_sync.sh', 'host/tools/time_sync/run_time_sync.sh']
        for name in files:
            with self.subTest(path=name):
                self.assertNotRegex((ROOT / name).read_text(), r'(?i)livox|lidar')

    def test_product_nodes_and_profiles_do_not_offer_lidar(self):
        package = ROOT / 'host/ros2_ws/src/orbvi_time_sync'
        for directory in ['src', 'include', 'launch', 'config', 'scripts', 'test']:
            for path in (package / directory).rglob('*'):
                if path.is_file() and '__pycache__' not in str(path):
                    text = path.read_text()
                    # Numeric wire tags remain reserved for older recorded data.
                    text = '\n'.join(line for line in text.splitlines()
                                     if 'ClockDomain::livox_' not in line)
                    with self.subTest(path=str(path.relative_to(ROOT))):
                        self.assertNotRegex(text, r'(?i)livox|lidar')

    def test_unrelated_material_is_absent(self):
        self.assertFalse((ROOT / 'archive').exists())
        self.assertFalse((ROOT / 'baselines').exists())
        self.assertFalse((ROOT / 'patches').exists())
        for path in ['protocol/src/livox_time.cpp',
                     'protocol/include/orbvi_timesync/livox_time.hpp',
                     'integrations/livox_ros_driver2_timesync/README.md',
                     'host/tests/test_livox_time.cpp']:
            self.assertFalse((ROOT / path).exists())

if __name__ == '__main__':
    unittest.main()
