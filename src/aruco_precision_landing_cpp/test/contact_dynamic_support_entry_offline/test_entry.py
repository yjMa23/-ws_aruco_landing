import unittest

import numpy as np

from entry import support_margins


class EntryTest(unittest.TestCase):
    def test_four_feet_have_individual_gates(self):
        gap = np.array([0., .001, .001, .002])
        velocity = np.zeros((4, 3))
        self.assertGreaterEqual(support_margins(gap, velocity).min(), 0.)
        gap[3] += .0001
        self.assertLess(support_margins(gap, velocity).min(), 0.)
        gap[3] = .001
        velocity[2] = [.013, .016, .0]
        self.assertLess(support_margins(gap, velocity).min(), 0.)
        velocity[2] = [.0, .0, -.011]
        self.assertLess(support_margins(gap, velocity).min(), 0.)


if __name__ == "__main__":
    unittest.main()
