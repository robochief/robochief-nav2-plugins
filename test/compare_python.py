#!/usr/bin/env python3
"""C++ trajectory (trajectory_dump) vs the Python path_trajectory.plan on the same waypoints.
usage: compare_python.py <trajectory_dump binary> [path to robochief_ros2_control/scripts]"""
import math, subprocess, sys
import numpy as np
sys.path.insert(0, sys.argv[2] if len(sys.argv) > 2 else '/home/aaron/Works/robochief_ws/src/robochief-ros2-control/scripts')
import path_trajectory as pt
nan = float('nan')
CASES = {
    'L-turn':   [(0, 0, 0), (3, 0, nan), (3, 3, nan)],
    'uneven':   [(0, 0, 0), (0.5, 0, nan), (5, 0.5, nan), (5.3, 1, nan)],
    'square':   [(0, 0, 0), (3, 0, nan), (3, 3, nan), (0, 3, nan), (0, 0, 0)],
    'headings': [(0, 0, 0), (1.5, 0.5, nan), (2, 2, math.pi / 2), (0, 1.5, nan), (-0.5, -1, -3.0)],
    'straight 18 m fast': [(0, 0, 0), (18, 0, 0)],
    'rotate':   [(0, 0, 0), (0, 0, 2.5)],
    'nav goal 5,0 yaw 180': [(9.30, 0.03, math.pi), (5, 0, math.pi)],
}
LIM = {'straight 18 m fast': dict(v_max=10, a_max=3.3, a_dec=4.0)}
worst = 0.0
for name, wps in CASES.items():
    lim = dict(v_max=2.0, a_max=3.0, w_max=2.0, alpha_max=5.0, wheel_max=120.0, a_dec=0.0)
    lim.update(LIM.get(name, {}))
    py = pt.plan(wps, **lim)
    inp = '%g %g %g %g %g 0.15 %g 0\n' % (lim['v_max'], lim['a_max'], lim['w_max'], lim['alpha_max'], lim['wheel_max'], lim['a_dec'])
    inp += ''.join('%r %r %s\n' % (x, y, 'nan' if math.isnan(z) else repr(z)) for x, y, z in wps)
    out = subprocess.run([sys.argv[1]], input=inp, capture_output=True, text=True).stdout.split('\n')
    dur, pv, pa, pw, pwh = map(float, out[0].split())
    rows = np.array([list(map(float, l.split())) for l in out[1:] if l.strip()])
    dp = max(np.hypot(*(py.sample(r[0])[0][:2] - r[1:3])) for r in rows)
    dy = max(abs(math.remainder(py.sample(r[0])[0][2] - r[3], 2 * math.pi)) for r in rows)
    dv = max(np.hypot(*(py.sample(r[0])[1][:2] - r[4:6])) for r in rows)
    pk = py.peaks()
    worst = max(worst, dp)
    print(f'{name:22s} T py {py.duration:6.3f} cpp {dur:6.3f} | max |dpos| {dp*1e3:5.1f} mm |dyaw| {math.degrees(dy):4.2f} deg |dv| {dv:.3f} m/s'
          f' | peak v {pk["v"]:.2f}/{pv:.2f} a {pk["a"]:.2f}/{pa:.2f}')
    assert abs(py.duration - dur) < 0.02 and dp < 0.01 and dy < 0.01, name
print('C++ matches Python: worst position difference %.1f mm' % (worst * 1e3))
