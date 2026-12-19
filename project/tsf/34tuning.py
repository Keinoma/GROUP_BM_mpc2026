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
    print(f"utilde/umax = {tube.u_tilde / p.u_max:.3f}         (spec >= 0.7)")

    # 2) Tightened hitch bound: max phi in X_tilde, state x = (y, theta, phi)
    phi_tight = lp_max(np.array([0.0, 0.0, 1.0]), tube.X_tilde.A, tube.X_tilde.b)
    print(f"phit tight = {np.rad2deg(phi_tight):.2f} deg")

    # 3) Accepted angle: largest phi such that solve(xfull = (0, 0, 0, phi), u_D = 0).ok
    lo, hi = 0.0, np.deg2rad(89.0)
    while hi - lo > np.deg2rad(0.1):  # bisection, 0.1 deg precision
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if accepts(mid, filt) else (lo, mid)
    print(f"accepted phi = {np.rad2deg(lo):.2f} deg   (spec >= 20)")



def main():
    p = Truck()                       # 1 trailer
    tuning = default_tuning("tube", p)
    filt = TubeFilter(p, 12.0, -1, 0.25, tuning=tuning) # Tube filter in reverse, 12 m corridor, 0.25 m step
    
    check_specs(p, tuning, filt)

if __name__ == "__main__":
    main()
