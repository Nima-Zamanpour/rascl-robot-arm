import unittest

import numpy as np

from rascl_wp3_ss26_group2.trajectory import minimum_jerk_segment


class MinimumJerkTest(unittest.TestCase):
    def test_endpoint_conditions(self):
        points = minimum_jerk_segment([0.0, 1.0], [1.0, 3.0], 1.0, 0.1)
        np.testing.assert_allclose(points[0].positions, [0.0, 1.0])
        np.testing.assert_allclose(points[-1].positions, [1.0, 3.0])
        np.testing.assert_allclose(points[0].velocities, [0.0, 0.0])
        np.testing.assert_allclose(points[-1].velocities, [0.0, 0.0])
        np.testing.assert_allclose(points[0].accelerations, [0.0, 0.0])
        np.testing.assert_allclose(points[-1].accelerations, [0.0, 0.0])


if __name__ == '__main__':
    unittest.main()