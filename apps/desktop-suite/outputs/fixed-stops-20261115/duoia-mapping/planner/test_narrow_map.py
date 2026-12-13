"""Offline regression for the complete forward-only route on a narrow captured map."""
import unittest
from pathlib import Path
import numpy as np
from config import CFG
from mapped_cones import scan
from mapped_s_planner import plan, crossing_proof, cone_body_gap
from geometry import Map
from route_package import validate

ROOT = Path(__file__).resolve().parent

class NarrowMapTest(unittest.TestCase):
    def check_route(self, name):
        folder = ROOT / 'maps' / name
        grid, poses, targets, inspection = scan(folder)
        self.assertTrue(inspection['start_clear'] and inspection['end_clear'])
        self.assertEqual(len(targets), 2)
        route, report = plan(folder, CFG, *poses, targets)
        self.assertTrue(validate(route, Map(folder, CFG)))
        self.assertTrue(crossing_proof(route, targets, CFG)[0])
        self.assertTrue(np.all(route[:, 3] == 1))
        self.assertTrue(np.allclose(route[0, :3], poses[0], atol=1e-5))
        self.assertTrue(np.allclose(route[-1, :2], poses[1][:2], atol=1e-6))
        for i, target in enumerate(targets):
            needed = max(.10, CFG.cone_clearance) + (CFG.first_cone_extra_clearance if i == 0 else CFG.second_cone_extra_clearance)
            self.assertGreaterEqual(cone_body_gap(route, target['xy'], CFG) + 1e-6, needed)
        return report

    def test_eight_pm_first_map(self):
        self.check_route('vehicle-20261114-193819-29420')

    def test_eight_pm_start_pose_near_wall_still_plans(self):
        report = self.check_route('vehicle-20261114-200439-24768')
        self.assertGreater(report['length_m'], 0.)

    def test_legacy_complete_map_still_plans(self):
        self.check_route('vehicle-20261107-094158-7916')

if __name__ == '__main__':
    unittest.main()
