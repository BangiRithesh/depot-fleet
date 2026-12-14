"""Headless regression tests. Run with python3 -m unittest -v."""
import unittest
from math import dist, hypot, pi
from types import SimpleNamespace

import numpy as np

from obstacles import blocked, observed
from scenario import cart_pose, slide_pose, traffic, transfer

from fleet import (BAYS, CLEARANCE, HOMES, PICK, SPEED, WALL, bay, cbs,
                   choices, separation, winner)


class FleetTests(unittest.TestCase):
    def test_nearest_idle_and_ties(self):
        bids = {i: dist(p, PICK) for i, p in enumerate(HOMES)}
        self.assertEqual(winner(bids), 0)
        bids[0] = None
        self.assertEqual(winner(bids), 1)
        self.assertEqual(winner({2: 7., 1: 7., 0: None}), 1)
        self.assertIsNone(winner({0: None, 1: None, 2: None}))

    def test_long_direct_deliveries(self):
        for i, goal in enumerate(BAYS):
            self.assertEqual(bay(i+3), goal)
            self.assertGreater(dist(PICK, goal), 19.)
            self.assertLess(goal[0]+2.61, WALL[0])
            self.assertLess(abs(goal[1])+1.33, WALL[1])
            cost, (vx, vy) = choices(PICK, goal, 'deliver')[0]
            self.assertEqual(cost, 0)
            self.assertAlmostEqual(hypot(vx, vy), SPEED)
            self.assertAlmostEqual(vy/vx, (goal[1]-PICK[1])/(goal[0]-PICK[0]))

    def test_collision_between_endpoints(self):
        self.assertAlmostEqual(separation((-2, 0), (2, 0), (2, 0), (-2, 0), 2), 0.)
        self.assertAlmostEqual(separation((0, 0), (0, 3), (1, 0), (1, 0), 3), 3.)

    def test_conflict_search_and_stationary_peer(self):
        for other in ('collect', 'idle'):
            states = [dict(p=(-2., 0.), mode='deliver', job=2),
                      dict(p=(.1, 0.), mode=other, job=1)]
            a, b = cbs(states)
            closest = separation(states[0]['p'], states[1]['p'], a, b, 2.8)
            self.assertGreaterEqual(closest, CLEARANCE)
            if other == 'idle':
                self.assertEqual(b, (0., 0.))
            self.assertNotEqual((a, b), ((0., 0.), (0., 0.)))

    def test_map_rejects_blocked_heading(self):
        def blocked(start, end):
            return abs(end[1]) < .6
        cost, (vx, vy) = choices((0., 0.), (8., 0.), 'deliver', blocked)[0]
        self.assertGreater(cost, 0.)
        self.assertGreater(abs(vy), .1)
        self.assertGreater(vx, 0.)
        self.assertEqual(choices((0., 0.), (8., 0.), 'deliver', lambda *_: True)[0][1], (0., 0.))


    def test_scan_blocks_then_clears_stale_cart(self):
        scan = SimpleNamespace(ranges=[8., 8., 2., 8., 8.], angle_min=-pi,
                               angle_increment=pi/2, range_min=.08, range_max=35.)
        p, goal = (0., 0.), (3., 0.)
        _, layer = observed(np.empty((0, 2)), p, 0., scan)
        self.assertTrue(blocked(layer, p, goal))
        self.assertFalse(blocked(layer, (1.2, 0.), p))  # moving away
        scan.ranges[2] = 8.
        _, cleared = observed(layer, p, 0., scan)
        self.assertFalse(blocked(cleared, p, goal))

    def test_traffic_replays_and_moves(self):
        self.assertEqual(traffic(7), traffic(7))
        self.assertNotEqual(traffic(7), traffic(8))
        for seed in range(50):
            for track in traffic(seed):
                self.assertNotEqual(cart_pose(track, 0), cart_pose(track, 3))
                for sec in range(36):
                    for point in (*HOMES, PICK, *BAYS):
                        self.assertGreater(dist(cart_pose(track, sec)[:2], point), 1.3)

    def test_transfer_continuity_and_rotation(self):
        for j in range(6):
            for load in (True, False):
                point = PICK if load else bay(j)
                dock = (point[0]-.025, point[1]+.025, pi)
                samples = [transfer(j, load, dock, k*.04) for k in range(200)]
                first, plate, _ = samples[0]
                last, parked, done = samples[-1]
                self.assertTrue(done)
                self.assertEqual(parked, slide_pose(point))
                self.assertEqual(plate, parked)
                self.assertGreater(dist(plate, samples[16][1]), .14)
                self.assertAlmostEqual(last[2]-first[2], 2*pi if load else 0.)
                self.assertAlmostEqual(dist((last if load else first)[:2], dock[:2]), 0.)
                if not load:
                    self.assertAlmostEqual(last[0], point[0]+(1.45 if j < 3 else .90))
                    self.assertEqual(last[1], point[1])
                for (a, _, _), (b, _, _) in zip(samples, samples[1:]):
                    self.assertLess(dist(a[:2], b[:2]), .031)
                    self.assertLess(abs(a[2]-b[2]), .1)
                    if abs(a[2]-b[2]) > .001:
                        self.assertLess(dist(a[:2], dock[:2]), 1e-6)


if __name__ == '__main__':
    unittest.main()
