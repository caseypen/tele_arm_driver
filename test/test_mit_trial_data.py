"""Regression coverage for the MIT calibration metrics; no hardware or ROS graph."""
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from mit_step import step_command
from mit_trial_data import Sample, load_csv, measure, parse_proposal, save_csv, unpack
from mit_trial_data import step_edges, step_response


class CalibrationTest(unittest.TestCase):
    def setUp(self):
        self.cmd = []
        self.fb = []
        for i in range(151):
            stamp = 1_000_000_000 + i*2_000_000
            q = min(1., i/10.)
            self.cmd.append(Sample('cmd', stamp, stamp, 'header', q, 0., .075, 4, 10., .2))
            self.fb.append(Sample('fb', stamp, stamp, 'header', q-.002, 0., .3, 4,
                                  enabled=1, connected=1))
        self.start, self.end = self.fb[0].stamp_ns, self.fb[-1].stamp_ns

    def test_endpoint_and_partial_data(self):
        metrics = measure(self.cmd, self.fb, self.start, self.end)
        self.assertAlmostEqual(metrics['hold_error'], -.002)
        self.assertEqual(metrics['overshoot'], 0.)
        self.assertEqual(metrics['gain_sets'], 1)
        for cmd, fb in [(self.cmd, self.fb[:-30]), (self.cmd[:10], self.fb),
                        (self.cmd, self.fb[:100]+self.fb[125:]),
                        (self.cmd, self.fb[:-1]+[self.fb[-1]._replace(enabled=0)]),
                        (self.cmd[:-1]+[self.cmd[-1]._replace(q=2)], self.fb)]:
            self.assertNotIn('hold_error', measure(cmd, fb, self.start, self.end))

    def test_no_future_pair_and_cached_can_feedback(self):
        m = measure(self.cmd[1:], self.fb[:1], self.start, self.end)
        self.assertEqual(m['pairs'], 0)
        _, fb = unpack([*self.fb, self.fb[-1]._replace(connected=0)])
        self.assertEqual(len(fb), len(self.fb))
        self.assertFalse(fb[-1].connected)

    def test_transfer_and_file_identity(self):
        motor = 'tail_arm_j1'
        spec = dict(protocol_limits=dict(kp_max=500, kd_max=5, t_max=28))
        data = dict(telearm_mit_trial=1, motor=motor, kp=150., kd=2.5, ff=0.)
        self.assertEqual(parse_proposal(json.dumps(data), motor, spec), [150, 2.5, 0])
        for change in [dict(motor='head_arm_j1'), dict(kd=float('nan')), dict(kp=501)]:
            with self.assertRaises(ValueError):
                parse_proposal(json.dumps(dict(data, **change)), motor, spec)
        with TemporaryDirectory() as t:
            path = Path(t)/'a.csv'
            rows = [*self.cmd, *self.fb]
            save_csv(path, motor, rows)
            self.assertEqual(load_csv(path, motor), rows)
            with self.assertRaises(ValueError):
                load_csv(path, 'head_arm_j1')
            with self.assertRaises(FileExistsError):
                save_csv(path, motor, rows)


class StepReferenceTest(unittest.TestCase):
    spec = dict(min_pos=-1., max_pos=1., protocol_limits=dict(kp_max=500., kd_max=5., t_max=8.))
    gains = (150., 2.5, 0.)

    def test_detect_both_approach_directions_and_measure_each_edge(self):
        ticks = range(301)
        refs = [0. if i < 30 or 100 <= i < 170 or i >= 240 else (.02 if i < 100 else -.02)
                for i in ticks]
        commands = [Sample('cmd', i*5_000_000, i*5_000_000, 'header', q, 0., 0., 4, 150., 2.5)
                    for i,q in enumerate(refs)]
        fb = [c._replace(kind='fb', q=sum(refs[max(0,i-9):i+1])/min(10,i+1),
                         enabled=1, connected=1, torque=-1.2) for i,c in enumerate(commands)]
        edges = step_edges(commands)
        self.assertEqual([(e.before.q,e.after.q) for e in edges],
                         [(0.,.02),(.02,0.),(0.,-.02),(-.02,0.)])
        for edge in edges:
            m = step_response(edge, fb, .001)
            self.assertAlmostEqual(m['overshoot'], 0.)
            self.assertAlmostEqual(m['end_error'], 0.)
            self.assertEqual(m['peak_torque'], 1.2)
            self.assertLessEqual(abs(m['rise_ms']-40.), 5.)
            self.assertEqual(m['settle_ms'], 45.)
            self.assertTrue(step_response(edge, fb, .03)['already_inside'])
        self.assertFalse(step_response(edges[0], fb[:40]+fb[48:], .001))
        self.assertFalse(step_response(edges[0], [s._replace(clock='receipt') for s in fb], .001))
        self.assertFalse(step_edges([c._replace(v=.001) for c in commands]))
        self.assertFalse(step_edges([c._replace(q=i*.0005) for i,c in enumerate(commands)]))
        self.assertFalse(step_edges(commands[:30] + [c._replace(kp=155.) for c in commands[30:90]]))

    def target(self, action, center, previous, delta=0., measured=.5, velocity=0., gains=None):
        return step_command(action, center, previous, measured, velocity, delta, gains or self.gains, self.spec)

    def test_reference_and_gain_updates(self):
        center, start = self.target('apply', None, None)
        self.assertEqual((center, start), (.5, .5))
        for delta in (.01, -.01):
            _, target = self.target('step', center, start, delta)
            self.assertAlmostEqual(target, center+delta)
            self.assertEqual(self.target('apply', center, target, measured=target, gains=(165.,2.6,.1)),
                             (center, target))
            self.assertEqual(self.target('return', center, target, measured=target), (center, start))
        self.assertEqual(self.target('apply', None, .504), (.504, .504))

    def test_feedback_can_be_outside_the_target_range(self):
        self.assertEqual(self.target('apply', None, None, measured=1.2), (1., 1.))
        self.assertEqual(self.target('return', .5, 1., measured=1.2), (.5, .5))
        self.assertEqual(self.target('step', .5, .5, .04, .5, 0., (500., 2.5, 0.)),
                         (.5, .54))

    def test_invalid_steps(self):
        for args in [('step',None,None,.01), ('step',.5,.51,.01), ('step',.5,.5,0.),
                     ('step',.5,.5,.041), ('step',.99,.99,.02,.99),
                     ('apply',None,None,0.,.5,.5), ('step',.5,.5,.01,float('nan')),
                     ('step',.5,.5,.04,.5,0.,(501.,2.5,0.))]:
            with self.subTest(args=args), self.assertRaises(ValueError):
                self.target(*args)


if __name__ == '__main__':
    unittest.main()
