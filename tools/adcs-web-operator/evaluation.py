"""Controller quality evaluation for the ADCS 1-DOF ground station.

A run is a step test: at t = 0 the attitude reference jumps by `target_deg`
(relative to the attitude at the start of the run, + = turn right, the same
convention as adcs_app mode 2 / light_app bearing). The response is

    y(t) = imu_right_sign * (angle_rad(t) - angle_rad(0))   [deg]

taken from IMU_DATA. From y(t) and r = target_deg the run reports:

    overshoot      max(0, (peak - |r|) / |r|) * 100            [%]
    rise time      10 % -> 90 % of |r|                         [s]
    settling time  last time |r - y| leaves the band, + 1 sample [s]
    steady error   mean(r - y) over the last `ss_window_s`      [deg]
    RMSE           sqrt(mean((r - y)^2)) over the whole run     [deg]

Pure Python, no third-party packages. Only IMU samples with valid=1 and
status=0 are used; invalid samples are counted and skipped.
"""
from __future__ import annotations

import math
import threading
import time
from collections import deque
from datetime import datetime, timezone

LIMITS = {
    'target_deg': (-180.0, 180.0),
    'duration_s': (3.0, 300.0),
    'band_deg': (0.1, 45.0),
    'ss_window_s': (0.5, 60.0),
}
DEFAULTS = {'target_deg': 45.0, 'duration_s': 30.0, 'band_deg': 3.0, 'ss_window_s': 5.0}
MAX_RUNS = 20
MAX_SAMPLES = 6000  # 300 s at 20 Hz


def _num(data, key):
    lo, hi = LIMITS[key]
    try:
        value = float(data.get(key, DEFAULTS[key]))
    except (TypeError, ValueError) as exc:
        raise ValueError(f'{key} phải là số') from exc
    if not math.isfinite(value) or not lo <= value <= hi:
        raise ValueError(f'{key} phải nằm trong [{lo:g}, {hi:g}]')
    return value


def validate_request(data):
    if not isinstance(data, dict):
        raise ValueError('Body phải là object')
    out = {k: _num(data, k) for k in LIMITS}
    if abs(out['target_deg']) < 1.0:
        raise ValueError('|target_deg| phải ≥ 1° để tính được độ quá điều chỉnh')
    if out['ss_window_s'] >= out['duration_s']:
        raise ValueError('Cửa sổ xác lập phải ngắn hơn thời gian chạy')
    return out


def compute_metrics(samples, target_deg, band_deg, ss_window_s):
    """samples: list of (t_s, y_deg) sorted by time, t measured from the step."""
    if len(samples) < 5:
        return {'ok': False, 'reason': 'Không đủ mẫu IMU hợp lệ (cần ≥ 5)'}
    r = float(target_deg)
    s = 1.0 if r >= 0 else -1.0
    mag = abs(r)
    ts = [t for t, _ in samples]
    ys = [y for _, y in samples]
    es = [r - y for y in ys]

    # Overshoot / peak (along the step direction)
    proj = [s * y for y in ys]
    i_peak = max(range(len(proj)), key=proj.__getitem__)
    peak = proj[i_peak]
    overshoot = max(0.0, (peak - mag) / mag * 100.0)

    # Rise time 10 % -> 90 %
    def first_cross(level):
        for t, p in zip(ts, proj):
            if p >= level:
                return t
        return None
    t10, t90 = first_cross(0.1 * mag), first_cross(0.9 * mag)
    rise = (t90 - t10) if (t10 is not None and t90 is not None) else None

    # Settling time: the response stays inside +-band from t_settle to the end
    last_out = None
    for i, e in enumerate(es):
        if abs(e) > band_deg:
            last_out = i
    if last_out is None:
        settling = ts[0]
    elif last_out == len(es) - 1:
        settling = None  # still outside the band at the end of the run
    else:
        settling = ts[last_out + 1]

    # Steady-state error over the last window
    t_end = ts[-1]
    tail = [e for t, e in zip(ts, es) if t >= t_end - ss_window_s]
    ess = sum(tail) / len(tail) if tail else None
    settled_tail = bool(tail) and all(abs(e) <= band_deg for e in tail)

    rmse = math.sqrt(sum(e * e for e in es) / len(es))
    iae = sum(abs(es[i]) * (ts[i] - ts[i - 1]) for i in range(1, len(es)))

    return {
        'ok': True,
        'samples': len(samples),
        'overshoot_pct': overshoot,
        'peak_deg': s * peak,
        'peak_time_s': ts[i_peak],
        'rise_time_s': rise,
        'settling_time_s': settling,
        'settled': settling is not None,
        'steady_error_deg': ess,
        'steady_window_settled': settled_tail,
        'rmse_deg': rmse,
        'iae_deg_s': iae,
        'final_deg': ys[-1],
    }


def _utc():
    return datetime.now(timezone.utc).isoformat(timespec='milliseconds')


class Evaluator:
    """Collects one step run at a time from IMU telemetry and keeps results."""

    def __init__(self):
        self.lock = threading.RLock()
        self.run = None
        self.results = deque(maxlen=MAX_RUNS)
        self.next_id = 1

    # ---- run control -------------------------------------------------------------
    def start(self, cfg, *, source, imu_right_sign=-1.0, controller=None, now=None):
        with self.lock:
            if self.run is not None:
                raise ValueError('Đang có một lần đánh giá chạy; dừng nó trước')
            self.run = {
                'id': self.next_id, 'started': _utc(), 'source': source,
                't0': time.monotonic() if now is None else now,
                'angle0': None, 'sign': -1.0 if imu_right_sign < 0 else 1.0,
                'cfg': dict(cfg), 'controller': dict(controller or {}),
                'samples': [], 'invalid': 0, 'max_gap_s': 0.0, 'last_t': None,
            }
            self.next_id += 1
            return self.public_run()

    def feed_imu(self, payload, now=None):
        """Feed one IMU_DATA payload (dict with angle_rad, valid, status)."""
        with self.lock:
            run = self.run
            if run is None:
                return None
            now = time.monotonic() if now is None else now
            t = now - run['t0']
            ang = payload.get('angle_rad')
            if (payload.get('valid') != 1 or payload.get('status') != 0 or not isinstance(ang, (int, float))
                    or not math.isfinite(ang)):
                run['invalid'] += 1
            else:
                if run['angle0'] is None:
                    run['angle0'] = float(ang)
                y = run['sign'] * (float(ang) - run['angle0']) * 180.0 / math.pi
                if run['last_t'] is not None:
                    run['max_gap_s'] = max(run['max_gap_s'], t - run['last_t'])
                run['last_t'] = t
                if len(run['samples']) < MAX_SAMPLES:
                    run['samples'].append((round(t, 3), y))
            if t >= run['cfg']['duration_s']:
                return self._finish('Hoàn tất')
            return None

    def stop(self, reason='Dừng bởi người vận hành'):
        with self.lock:
            if self.run is None:
                return None
            return self._finish(reason)

    def _finish(self, reason):
        run, self.run = self.run, None
        c = run['cfg']
        metrics = compute_metrics(run['samples'], c['target_deg'], c['band_deg'], c['ss_window_s'])
        result = {
            'id': run['id'], 'started': run['started'], 'finished': _utc(), 'source': run['source'],
            'reason': reason, 'cfg': c, 'controller': run['controller'], 'metrics': metrics,
            'invalid_samples': run['invalid'], 'max_gap_s': round(run['max_gap_s'], 3),
            'samples': run['samples'],
        }
        self.results.appendleft(result)
        return result

    # ---- views -------------------------------------------------------------------
    def public_run(self):
        with self.lock:
            run = self.run
            if run is None:
                return None
            elapsed = (run['samples'][-1][0] if run['samples'] else 0.0)
            return {'id': run['id'], 'started': run['started'], 'source': run['source'], 'cfg': run['cfg'],
                    'controller': run['controller'], 'elapsed_s': elapsed, 'invalid_samples': run['invalid'],
                    'samples': run['samples'][-600:]}

    def summary(self):
        with self.lock:
            return {
                'active': self.public_run(),
                'results': [{k: v for k, v in r.items() if k != 'samples'} | {'n': len(r['samples'])}
                            for r in self.results],
                'last_samples': self.results[0]['samples'] if self.results else [],
            }

    def get(self, run_id):
        with self.lock:
            for r in self.results:
                if r['id'] == run_id:
                    return r
        return None
