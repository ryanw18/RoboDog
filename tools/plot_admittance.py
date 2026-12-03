#!/usr/bin/env python3
"""Plot an admittance run: forces (truth, DOB estimate, what the controller used) and
speeds (Nav2 / commanded / measured), and check the steady speed during the pull
against v = v_nav + F_used / B.

    python3 tools/plot_admittance.py ~/RoboDog/bags/adm_step5 [more bags ...] [--B 40]
"""
import argparse
import pathlib
import sys

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from analyze_bags import R_WHEEL, load_bag  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bags', type=pathlib.Path, nargs='+')
    ap.add_argument('--B', type=float, default=40.0, help='must match admittance B')
    args = ap.parse_args()

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    for path in args.bags:
        b = load_bag(path)
        if not len(b['adm']):
            print(f'{path.name}: no /admittance_state, skipped')
            continue
        ta, adm = b['adm_t'], b['adm']          # [v_nav, v_cmd, w_nav, w_cmd, f_hat, f_used]
        v_meas = R_WHEEL * (b['ms'][:, 2] + b['ms'][:, 7]) / 2

        fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
        if len(b['ft']):
            ax1.plot(b['ft_t'], b['ft'][:, 0], 'k', lw=2, label='truth')
        if len(b['fe']):
            ax1.plot(b['fe_t'], b['fe'][:, 0], lw=1, label='DOB estimate')
        ax1.plot(ta, adm[:, 5], '--', lw=1.2, label='used by controller (after deadband)')
        ax1.set_ylabel('handle force [N]\n(+ = forward)')
        ax1.grid(alpha=0.3)
        ax1.legend(fontsize=8)
        ax2.plot(ta, adm[:, 0], 'k:', lw=1.5, label='v_nav (Nav2 / test)')
        ax2.plot(ta, adm[:, 1], lw=1.5, label='v_cmd (admittance out)')
        ax2.plot(b['ms_t'], v_meas, lw=1, alpha=0.8, label='v measured (wheels)')
        ax2.set_ylabel('speed [m/s]')
        ax2.set_xlabel('time [s]')
        ax2.grid(alpha=0.3)
        ax2.legend(fontsize=8)

        # steady state check: last 60 % of the window where the true pull is on
        msg = ''
        if len(b['ft']):
            on = np.interp(ta, b['ft_t'], b['ft'][:, 0]) < -0.5
            idx = np.flatnonzero(on)
            if idx.size > 10:
                ss = idx[int(0.4 * idx.size):]
                v_pred = np.clip(np.mean(adm[ss, 0] + adm[ss, 5] / args.B), 0, None)
                msg = (f'during pull: v_cmd = {np.mean(adm[ss, 1]):.3f} m/s, '
                       f'predicted v_nav + F_used/B = {v_pred:.3f} m/s, '
                       f'F_est = {np.mean(adm[ss, 4]):.2f} N')
        print(f'{path.name}: {msg}')
        fig.suptitle(f'{path.name}   {msg}', fontsize=9)
        fig.tight_layout()
        out = path.parent / 'plots' / f'{path.name}.png'
        out.parent.mkdir(exist_ok=True)
        fig.savefig(out, dpi=130)
        plt.close(fig)
        print(f'  -> {out}')


if __name__ == '__main__':
    main()
