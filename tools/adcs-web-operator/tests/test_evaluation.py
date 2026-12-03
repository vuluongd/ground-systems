"""Controller evaluation: metric formulas and closed-loop step tests on the SIM plant."""
import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import evaluation as E
import server


def second_order(target, zeta, wn, dt=0.05, T=20.0):
    wd = wn * math.sqrt(1 - zeta ** 2)
    out = []
    for k in range(int(T / dt) + 1):
        t = k * dt
        y = target * (1 - math.exp(-zeta * wn * t) * (math.cos(wd * t) + zeta / math.sqrt(1 - zeta ** 2) * math.sin(wd * t)))
        out.append((t, y))
    return out


class MetricTests(unittest.TestCase):
    def test_second_order_matches_theory(self):
        for zeta in (0.3, 0.6, 0.8):
            m = E.compute_metrics(second_order(45, zeta, 1.0), 45, 0.9, 3)
            theory = 100 * math.exp(-zeta * math.pi / math.sqrt(1 - zeta ** 2))
            self.assertAlmostEqual(m['overshoot_pct'], theory, delta=0.3)
            self.assertTrue(m['settled'])
            self.assertAlmostEqual(m['steady_error_deg'], 0.0, delta=0.05)

    def test_negative_step_and_offset(self):
        s = [(t, -0.9 * y) for t, y in second_order(60, 0.7, 2.0)]   # ends at -54 -> e_ss = -6 deg
        m = E.compute_metrics(s, -60, 3, 3)
        self.assertAlmostEqual(m['steady_error_deg'], -6.0, delta=0.1)
        self.assertFalse(m['settled'])
        self.assertEqual(m['overshoot_pct'], 0.0)

    def test_rmse_constant_error(self):
        s = [(k * 0.1, 40.0) for k in range(100)]
        m = E.compute_metrics(s, 45, 1, 2)
        self.assertAlmostEqual(m['rmse_deg'], 5.0, places=6)

    def test_validation(self):
        with self.assertRaises(ValueError): E.validate_request({'target_deg': 500})
        with self.assertRaises(ValueError): E.validate_request({'target_deg': 0.2})
        with self.assertRaises(ValueError): E.validate_request({'duration_s': 5, 'ss_window_s': 10})

    def test_invalid_imu_samples_skipped(self):
        ev = E.Evaluator()
        ev.start(dict(target_deg=10, duration_s=1, band_deg=1, ss_window_s=0.5), source='t', now=0)
        ev.feed_imu({'angle_rad': 0.0, 'valid': 1, 'status': 0}, now=0.1)
        ev.feed_imu({'angle_rad': 9.0, 'valid': 0, 'status': 1}, now=0.2)
        r = ev.feed_imu({'angle_rad': -0.1, 'valid': 1, 'status': 0}, now=1.2)
        self.assertEqual(r['invalid_samples'], 1)
        self.assertAlmostEqual(r['samples'][-1][1], math.degrees(0.1), places=6)  # right_sign -1


class SimClosedLoopTests(unittest.TestCase):
    def run_step(self, s, target, T=40):
        s.eval_start({'target_deg': target, 'duration_s': T, 'band_deg': 3, 'ss_window_s': 5})
        for _ in range(int(T / 0.2) + 3):
            s._tick(0.2)
        return s.evaluator.summary()['results'][0]['metrics']

    def setUp(self):
        self.s = server.GroundState()
        for _ in range(5):
            self.s._tick(0.2)

    def test_step_converges_both_directions(self):
        for tgt in (60, -60):
            m = self.run_step(self.s, tgt)
            self.assertTrue(m['settled'], m)
            self.assertLess(abs(m['steady_error_deg']), 3.0)

    def test_lower_kp_less_overshoot(self):
        self.s.command({'app': 'adcs_app', 'name': 'SET_PARAMS', 'params': {'Kp': 40, 'OmegaLimit': 200, 'DeadbandRad': 0.035}})
        low = self.run_step(self.s, 60)['overshoot_pct']
        self.s.command({'app': 'adcs_app', 'name': 'SET_PARAMS', 'params': {'Kp': 100, 'OmegaLimit': 200, 'DeadbandRad': 0.035}})
        high = self.run_step(self.s, 60)['overshoot_pct']
        self.assertLess(low, high)

    def test_mode_commands(self):
        with self.assertRaises(ValueError):
            self.s.command({'app': 'adcs_app', 'name': 'SET_MODE', 'params': {'Mode': 3}})
        self.s.command({'app': 'adcs_app', 'name': 'SET_MODE', 'params': {'Mode': 1}})
        for _ in range(20):
            self.s._tick(0.2)
        self.assertEqual(self.s.telemetry['adcs_app']['CtrlState'], 1)
        self.s.command({'app': 'adcs_app', 'name': 'SET_MODE', 'params': {'Mode': 0}})
        self.assertEqual(self.s.wheel_cmd, 0.0)


if __name__ == '__main__':
    unittest.main()
