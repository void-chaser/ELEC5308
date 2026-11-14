"""Offline checks, no Webots required. Run: python -m unittest discover -s .../tests -p 'test_navigation_guidance.py'"""
import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'controllers' / 'group2_demo'))
from navigation_guidance import make_instruction, to_vehicle_frame


class TestNavigationGuidance(unittest.TestCase):
    def test_relative_frame_east(self):
        self.assertEqual(to_vehicle_frame(12, 3, 0, 0, 0), (12, 3))

    def test_relative_frame_north(self):
        a, b = to_vehicle_frame(12, 3, 0, 0, math.pi / 2)
        self.assertAlmostEqual(a, 3)
        self.assertAlmostEqual(b, -12)

    def test_instruction_has_no_commands(self):
        route = {'destination_id': 'TEST', 'waypoints': [
            {'id':'A','x':0,'y':0,'heading_rad':0},
            {'id':'B','x':10,'y':0,'heading_rad':0},
            {'id':'C','x':20,'y':0,'heading_rad':0}],
            'edges':[{'from':'A','to':'B','type':'follow'},
                     {'from':'B','to':'C','type':'left'}]}
        state = SimpleNamespace(position=(0,0), heading_rad=0, speed_mps=3)
        info, idx = make_instruction(route,state)
        self.assertEqual(idx,0)
        self.assertEqual(info.next_waypoint_id, 'B')
        self.assertAlmostEqual(info.next_forward_m,10.0)
        self.assertAlmostEqual(info.next_left_m,0.0)
        self.assertEqual(info.next_maneuver,'left')
        self.assertFalse(any(k in info.__dict__ for k in ('steering','throttle','brake','target_speed_mps')))

if __name__ == '__main__':
    unittest.main()
