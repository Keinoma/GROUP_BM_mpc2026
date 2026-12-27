from contextlib import redirect_stdout
from dataclasses import replace
from datetime import datetime
from io import StringIO
from pathlib import Path

import numpy as np

from tsf.model import Truck
from tsf.sets import lp_max
from tsf.filters import TubeFilter, default_tuning, Tuning, TubeSetup

    
def accepts(phi, filt: TubeFilter):
        filt.reset()
        return filt.solve(np.array([0.0, 0.0, 0.0, phi]), 0.0).ok


def check_specs(p: Truck, tuning: Tuning, filt: TubeFilter):
    print("==============================================")
    print("- TUNING: ")
    print(
        f"N = {tuning.N}, Q = diag{tuple(np.diag(tuning.Q).tolist())}, "
        f"R = {tuning.R.item():g}, angle_lim = {np.rad2deg(tuning.angle_lim):.1f} deg"
    )
    print("- RESULTS: ")

    # 1) Steering authority left for the nominal system
    tube = filt.tube
    ratio = tube.u_tilde / p.u_max
    print(f"utilde/umax = {ratio:.3f}         (spec >= 0.7)")

    # 2) Tightened hitch bound: max phi in X_tilde, state x = (y, theta, phi)
    phi_tight = lp_max(np.array([0.0, 0.0, 1.0]), tube.X_tilde.A, tube.X_tilde.b)
    print(f"phi tight = {np.rad2deg(phi_tight):.2f} deg")

    # 3) Accepted angle: largest phi such that solve(xfull = (0, 0, 0, phi), u_D = 0).ok
    lo, hi = 0.0, np.deg2rad(89.0)
    while hi - lo > np.deg2rad(0.1):  # bisection, 0.1 deg precision
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if accepts(mid, filt) else (lo, mid)
    print(f"accepted phi = {np.rad2deg(lo):.2f} deg   (spec >= 20)")

    return ratio, phi_tight, lo

def correct_R_to_keep_ratio(Q, ratio_wanted):
    R = np.eye(1)
    approx_Q_value = np.sum(np.diag(Q))/Q.shape[0]

    return R * approx_Q_value * ratio_wanted
     



def print_table(rows):
    """rows: (param, value, ratio, phi_tight, phi_acc), ratio = None if invalid tuning."""
    print("\n" + "=" * 64)
    print(f"{'param':<9}{'value':>8} | {'utilde/umax':>11} {'phi tight':>10} {'phi acc':>9} | specs")
    print("-" * 64)
    for param, value, ratio, phi_t, phi_a, *_ in rows:
        if ratio is None:
            print(f"{param:<9}{value:>8g} | {'invalid tuning':>32} | FAIL")
            continue
        ok = ratio >= 0.7 and np.rad2deg(phi_a) >= 20.0
        print(
            f"{param:<9}{value:>8g} | {ratio:>11.3f} {np.rad2deg(phi_t):>9.2f}° {np.rad2deg(phi_a):>8.2f}° | "
            f"{'PASS' if ok else 'FAIL'}"
        )
    print("=" * 64)


def print_grid(rows):
    """One row per weight, one column per tested value; each cell: utilde/umax, phi tight, phi acc.
    Last column: K_e for each tested value of that weight.
    rows: (param, value, ratio, phi_tight, phi_acc, K_e), ratio = None if invalid tuning. * = both specs met."""
    params = list(dict.fromkeys(r[0] for r in rows))
    values = list(dict.fromkeys(r[1] for r in rows))
    cell = {(r[0], r[1]): r[2:5] for r in rows}
    gain = {(r[0], r[1]): r[5] for r in rows}
    w = 10
    sep = "-" * (22 + (w + 3) * len(values) + 40)
    print("\n" + sep)
    print(f"{'param':<8}{'metric':<14}" + "".join(f" | {v:>{w}g}" for v in values) + " | K_e = [k_y, k_theta, k_phi]")
    print(sep)
    for param in params:
        n = max(3, len(values))
        lines = [f"{param:<8}{'utilde/umax':<14}", f"{'':<8}{'phi tight':<14}", f"{'':<8}{'phi acc':<14}"]
        lines += [f"{'':<22}"] * (n - 3)
        for v in values:
            ratio, phi_t, phi_a = cell.get((param, v), (None, None, None))
            if ratio is None:
                txt = ["invalid", "-", "-"]
            else:
                ok = ratio >= 0.7 and np.rad2deg(phi_a) >= 20.0
                txt = [f"{ratio:.3f}", f"{np.rad2deg(phi_t):.2f} deg", f"{np.rad2deg(phi_a):.2f} deg" + ("*" if ok else " ")]
            txt += [""] * (n - 3)
            for k in range(n):
                lines[k] += f" | {txt[k]:>{w}}"
        for k in range(n):
            if k < len(values):
                K = gain.get((param, values[k]))
                ktxt = "invalid" if K is None else "[" + " ".join(f"{x:+.3g}" for x in np.ravel(K)) + "]"
                lines[k] += f" | {values[k]:>6g}: {ktxt}"
        print("\n".join(lines))
        print(sep)
    print("* = specs met (utilde/umax >= 0.7 and phi acc >= 20 deg)")


def main():
    p = Truck()  

    tuning = default_tuning("tube", p)
    tuning = replace(tuning, angle_lim=np.deg2rad(20.1))
    R = tuning.R*25
    Q_rel_R = R.item()
    """for i in range(10):
        tuning = replace(tuning, R=R)
        filt = TubeFilter(p, 12.0, -1, 0.25, tuning=tuning) # Tube filter in reverse, 12 m corridor, 0.25 m step
        ratio, _, _ = check_specs(p, tuning, filt)

        if ratio>=0.7:
            Q_rel_R = R.item()
            print(f"R_specs = {Q_rel_R}, for Q = identity")
            break
        else:
            R*=2"""
    Q_rel_R = 400.0
    tuning = replace(tuning, R=R*400.0) 
    ## Just pr pas refaire la boucle

    # Q tuning: one weight at a time (others = 1), R fixed at 400
    """tuning = replace(tuning, R=400.0 * np.eye(1))
    names = ["q_y", "q_theta", "q_phi"]
    rows = []
    for i in range(3):
        for q in [0.1, 1.0, 10.0, 100.0, 200.0, 500.0, 1000.0]:
            diag = np.ones(3)
            diag[i] = q
            tuning = replace(tuning, Q=np.diag(diag))
            print(f"\n>>> {names[i]} = {q:g}")
            try:
                filt = TubeFilter(p, 12.0, -1, 0.25, tuning=tuning)
                rows.append((names[i], q, *check_specs(p, tuning, filt), filt.tube.K_e))
            except ValueError as e:  # X_tilde empty or u_tilde <= 0
                print(f"invalid tuning: {e}")
                rows.append((names[i], q, None, None, None, None))
    buf = StringIO()
    with redirect_stdout(buf):
        print_grid(rows)
    table = buf.getvalue()
    print(table)
    out = Path(__file__).parent / f"q_tuning_{datetime.now():%Y%m%d_%H%M%S}.txt"
    out.write_text(table, encoding="utf-8")
    print(f"table saved to {out}")"""
    
    
    tuning = Tuning(40, np.diag([1.0, 1.0, 1.0]), np.eye(1)*400, angle_lim=np.deg2rad(20.0))
    filt = TubeFilter(p, 12.0, -1, 0.25, tuning=tuning)
    _, _, _ = check_specs(p, tuning, filt)

    print("************************************3")

    """tuning = Tuning(40, np.diag([1.0, 100.0, 150.0]), np.eye(1), angle_lim=np.deg2rad(21.0))
    filt = TubeFilter(p, 12.0, -1, 0.25, tuning=tuning)
    _, _, _ = check_specs(p, tuning, filt)"""

if __name__ == "__main__":
    main()
