"""Run with python -B field/test_match.py (no OpenCV or ROS needed)."""
import math
import unittest

from match import Field, FPS, HUB, REACH, geo


def impact(f, other=False, offset=0.):
    index = (f.sm.pending + int(other)) % 5
    a = f.angles(f.time)[index]
    name = str(f.sm.balls_fired + 1)
    f.sm.on_shot(ball=name, now=f.time)
    r = geo.TARGET_RADIUS + offset
    f.ball = f.time, r * math.cos(a), HUB + r * math.sin(a), name
    f.resolve()


class FieldTests(unittest.TestCase):
    def test_tracking_only_and_timeout(self):
        for practice in (1, 2, 3, 4):
            f = Field(practice=practice, fire=False)
            for _ in range(8 * FPS):
                f.advance(.1, .1, True)
            self.assertEqual((f.sm.balls_fired, f.sm.score), (0, 0))
            events = [e for e in f.events if e['event'] == 'switch']
            self.assertEqual([e['time'] for e in events], [] if practice == 1 else [3., 6.])
            self.assertTrue(all(e['old'] != e['pending'] for e in events))

    def test_wrong_and_outside(self):
        f = Field()
        pending = f.sm.pending
        impact(f, other=True)
        self.assertEqual(f.events[-1]['reason'], 'not_pending')
        impact(f, offset=REACH + .001)
        self.assertEqual(f.events[-1]['reason'], 'outside')
        self.assertEqual((f.sm.score, f.sm.stage_hits, f.sm.pending), (0, 0, pending))
        impact(f, offset=REACH - .001)
        self.assertEqual(f.sm.stage_hits, 1)

    def test_last_plate_stays_available(self):
        f = Field(practice=2)
        for _ in range(4):
            impact(f)
        pending = f.sm.pending
        for _ in range(4 * FPS):
            f.advance(0., 0., False)
        self.assertIsNotNone(pending)
        self.assertEqual(f.sm.pending, pending)
        impact(f)
        for _ in range(FPS):
            f.advance(0., 0., False)
        self.assertTrue(f.done)
        self.assertEqual(list(f.sm.mode_hits), [0, 5, 0, 0])

    def test_opposite_views(self):
        for side, sign in [('blue', -1), ('red', 1)]:
            f = Field(side=side, practice=3)
            change = geo.wrap_pi(f.angles(1)[0] - f.angles(0)[0])
            self.assertAlmostEqual(change, sign * math.pi / 3)

    def test_four_stages_stop_after_big(self):
        f = Field()
        for phase in range(4):
            self.assertEqual(f.sm.stage, phase)
            targets = set()
            for _ in range(5):
                targets.add(f.sm.pending)
                impact(f)
            self.assertEqual(targets, set(range(5)))
            for _ in range(FPS):
                if not f.done:
                    f.advance(0., 0., False)
        self.assertTrue(f.done)
        self.assertEqual(f.sm.score, 900)
        self.assertEqual(f.sm.balls_fired, 20)


if __name__ == '__main__':
    unittest.main()
