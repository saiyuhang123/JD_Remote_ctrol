import unittest
from pathlib import Path

import yaml


class UprightConfigTest(unittest.TestCase):
    def test_world_vectors_match_upright_base(self):
        path = Path(__file__).parents[1] / 'config' / 'polish_params.yaml'
        config = yaml.safe_load(path.read_text(encoding='utf-8'))
        control = config['ysURForceAppControl']['ros__parameters']
        camera = config['ysCamera3DSolver']['ros__parameters']
        self.assertEqual(control['world_up_in_base'], [0.0, 0.0, 1.0])
        self.assertEqual(camera['world_up_in_base'], [0.0, 0.0, 1.0])
        self.assertEqual(camera['plane_expected_normal_in_base'], [0.0, 0.0, -1.0])
        self.assertEqual(camera['plane_up_reference_in_base'], [0.0, 1.0, 0.0])
        self.assertEqual(control['tool_gravity'][:2], [0.0, 0.0])
        self.assertLess(control['tool_gravity'][2], 0.0)


if __name__ == '__main__':
    unittest.main()
