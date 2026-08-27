import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))

from reference_kinematics import forward  # noqa: E402


class ReferenceKinematicsTests(unittest.TestCase):
    def test_zero_configuration_geometry(self):
        transform = forward([0.0] * 6)
        self.assertAlmostEqual(transform[0][3], 1.10, places=12)
        self.assertAlmostEqual(transform[1][3], 0.0, places=12)
        self.assertAlmostEqual(transform[2][3], 0.42, places=12)

    def test_transform_rotation_is_orthonormal(self):
        transform = forward([0.3, -0.7, 0.9, 0.4, -0.5, 0.2])
        rotation = [row[:3] for row in transform[:3]]
        for row in range(3):
            for column in range(3):
                dot = sum(rotation[k][row] * rotation[k][column] for k in range(3))
                self.assertAlmostEqual(dot, 1.0 if row == column else 0.0, places=12)

    def test_nonfinite_joint_is_rejected(self):
        with self.assertRaises(ValueError):
            forward([0.0, 0.0, math.nan, 0.0, 0.0, 0.0])


class RepositoryContractTests(unittest.TestCase):
    def test_readme_has_safety_disclaimer(self):
        readme = (ROOT / 'README.md').read_text().lower()
        self.assertIn('not a certified industrial safety controller', readme)

    def test_no_generated_build_directories_are_packaged(self):
        for name in ('build', 'install', 'log'):
            self.assertFalse((ROOT / name).exists())


if __name__ == '__main__':
    unittest.main()
