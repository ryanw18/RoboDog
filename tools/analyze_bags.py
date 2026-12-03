#!/usr/bin/env python3
"""Offline analysis of RoboDog bags: identify J and b, run the DOB, plot vs truth.

Runs anywhere with Python (no ROS, no Gazebo):
    pip install rosbags numpy matplotlib
    python3 tools/analyze_bags.py ~/RoboDog/bags                 # fit J,b then DOB at g=25
    python3 tools/analyze_bags.py ~/RoboDog/bags --g 10 25 60     # compare bandwidths
    python3 tools/analyze_bags.py ~/RoboDog/bags --quantize       # XM430-like sensor resolution
    python3 tools/analyze_bags.py ~/RoboDog/bags --J 0.0087 --b 0 # skip the fit

Bags named drive_* (no pull) are used for the J/b fit; pull_* bags are run
through the DOB and plotted against /handle_force_true. Plots go to BAGS/plots/.
"""

import argparse
import math
import pathlib
import sys

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / 'ros2_ws/src/robodog_control'))
from robodog_control.dob import DobParams, HandleForceDOB  # noqa: E402

KT = 3.0 / 2.3
R_WHEEL, SEP = 0.033, 0.287
I_LSB = 2.69e-3                        # [A]     XM430 present-current resolution
W_LSB = 0.229 * 2 * math.pi / 60       # [rad/s] XM430 present-velocity resolution (0.229 rpm)


# ---------------------------------------------------------------- loading
def load_bag(path):
    from rosbags.highlevel import AnyReader
    out = {'ms_t': [], 'ms': [], 'ft_t': [], 'ft': [], 'fe_t': [], 'fe': [],
           'adm_t': [], 'adm': [], 'ft_bag_t': [], 'has_stamp': False}
    with AnyReader([pathlib.Path(path)]) as rd:
        for conn, t_bag, raw in rd.messages():
            topic = conn.topic
            if topic not in ('/motor_state', '/handle_force_true', '/handle_force_est',
                             '/admittance_state'):
                continue
            m = rd.deserialize(raw, conn.msgtype)
            tb = t_bag * 1e-9
            if topic == '/motor_state':
                d = np.asarray(m.data, dtype=float)
                out['has_stamp'] = d.size > 10
                out['ms_t'].append(d[10] if d.size > 10 else tb)
                out['ms'].append(d[:10])
            elif topic == '/admittance_state':
                d = np.asarray(m.data, dtype=float)
                out['adm_t'].append(d[6] if d.size > 6 else tb)
                out['adm'].append(d[:6])
            else:
                key = 'ft' if topic == '/handle_force_true' else 'fe'
                st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
                out[key + '_t'].append(st)
                if key == 'ft':
                    out['ft_bag_t'].append(tb)
                out[key].append((m.wrench.force.x, m.wrench.torque.z))
    b = {k: (np.asarray(v) if isinstance(v, list) else v) for k, v in out.items()}
    # New bags: /motor_state carries sim time -> use sim stamps everywhere.
    # Old bags (before the stamp was added): put everything on bag receive time.
    if not out['has_stamp'] and len(b['ft']):
        b['ft_t'] = b['ft_bag_t']
    t0 = b['ms_t'][0] if len(b['ms_t']) else 0.0
    for k in ('ms_t', 'ft_t', 'fe_t', 'adm_t'):
        if len(b[k]):
            b[k] = b[k] - t0
    return b


def wheels(b, quantize=False, rng=None):
    ms = b['ms']
    iL, wL, iR, wR = ms[:, 1], ms[:, 2], ms[:, 6], ms[:, 7]
    if quantize:
        q = lambda x, lsb: np.round(x / lsb) * lsb
        iL, iR, wL, wR = q(iL, I_LSB), q(iR, I_LSB), q(wL, W_LSB), q(wR, W_LSB)
    return iL, wL, iR, wR


# ---------------------------------------------------------------- J, b fit
def lowpass(u, t, g):
    """Same discrete Q(s)=g/(s+g) as the DOB (trapezoidal input)."""
    y = np.empty_like(u)
    y[0] = u[0]
    for k in range(1, len(u)):
        a = math.exp(-g * max(t[k] - t[k - 1], 1e-6))
        y[k] = a * y[k - 1] + (1 - a) * 0.5 * (u[k] + u[k - 1])
    return y


def fit_J_b(bags, g=20.0):
    """No load: Kt*i = J*dw/dt + b*w. Filter both sides with Q so no raw derivative:
    Q[Kt i] = J * (g s/(s+g)) w + b * Q[w], with g s/(s+g) w = g (w - Q[w])."""
    A, y = [], []
    for b in bags:
        t = b['ms_t']
        for i, w in (wheels(b)[0:2], wheels(b)[2:4]):
            Qw = lowpass(w, t, g)
            A.append(np.column_stack([g * (w - Qw), Qw]))
            y.append(lowpass(KT * i, t, g))
    A, y = np.vstack(A), np.concatenate(y)
    (J, bb), *_ = np.linalg.lstsq(A, y, rcond=None)
    resid = y - A @ np.array([J, bb])
    r2 = 1 - resid.var() / y.var()
    return J, bb, r2


# ---------------------------------------------------------------- DOB
def run_dob(b, p, quantize=False):
    t = b['ms_t']
    iL, wL, iR, wR = wheels(b, quantize)
    dob = HandleForceDOB(p)
    fx = np.zeros_like(t)
    for k in range(1, len(t)):
        fx[k] = dob.update(iL[k], wL[k], iR[k], wR[k], t[k] - t[k - 1])[0]
    raw = KT * (iL + iR) / R_WHEEL            # current-implied force, valid only when still
    return t, fx, -raw


def metrics(t, est, b):
    if not len(b['ft']):
        return {}
    truth = np.interp(t, b['ft_t'], b['ft'][:, 0])
    m = t > t[0] + 0.5
    err = est[m] - truth[m]
    return {'rms_err_N': float(np.sqrt(np.mean(err ** 2))), 'max_err_N': float(np.max(np.abs(err)))}


# ---------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bags', type=pathlib.Path)
    ap.add_argument('--g', type=float, nargs='+', default=[25.0])
    ap.add_argument('--J', type=float)
    ap.add_argument('--b', type=float)
    ap.add_argument('--quantize', action='store_true', help='XM430-like current/speed resolution')
    args = ap.parse_args()

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    dirs = sorted(p for p in args.bags.iterdir() if (p / 'metadata.yaml').exists())
    drives = [d for d in dirs if d.name.startswith('drive_')]
    pulls = [d for d in dirs if not d.name.startswith('drive_')]
    plots = args.bags / 'plots'
    plots.mkdir(exist_ok=True)

    J_nom = 2.07e-5 + 15.876 * R_WHEEL ** 2 / 2
    if args.J is not None:
        J, bb = args.J, (args.b or 0.0)
        print(f'J = {J:.4e} (given), b = {bb:.4e} (given)')
    else:
        J, bb, r2 = fit_J_b([load_bag(d) for d in drives])
        print(f'fit from {len(drives)} drive bags: J = {J:.4e} kg m^2  ({J / J_nom:.2f}x nominal '
              f'{J_nom:.4e}),  b = {bb:.4e} N m s/rad,  R^2 = {r2:.3f}')

    for d in pulls:
        b = load_bag(d)
        fig, ax = plt.subplots(figsize=(9, 4))
        if len(b['ft']):
            ax.plot(b['ft_t'], b['ft'][:, 0], 'k', lw=2, label='truth /handle_force_true')
        t, _, raw = run_dob(b, DobParams(J=J, b=bb, g=args.g[0]), args.quantize)
        ax.plot(t, raw, color='0.6', lw=1, label='raw  -Kt(iL+iR)/r')
        for g in args.g:
            t, fx, _ = run_dob(b, DobParams(J=J, b=bb, g=g), args.quantize)
            m = metrics(t, fx, b)
            ax.plot(t, fx, lw=1.2, label=f'DOB g={g:g}  rms err {m.get("rms_err_N", float("nan")):.2f} N')
            print(f'{d.name:14s} g={g:5.1f}  ' + '  '.join(f'{k}={v:.3f}' for k, v in m.items()))
        ax.set_xlabel('time [s]')
        ax.set_ylabel('force along heading [N]  (+ = forward)')
        ax.set_title(f'{d.name}   J={J:.3g}  b={bb:.2g}' + ('   quantized' if args.quantize else ''))
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8, loc='best')
        fig.tight_layout()
        fig.savefig(plots / f'{d.name}{"_q" if args.quantize else ""}.png', dpi=130)
        plt.close(fig)
    print(f'plots -> {plots}')


if __name__ == '__main__':
    main()
