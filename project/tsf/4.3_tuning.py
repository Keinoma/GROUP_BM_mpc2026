import numpy as np

from tsf.model import Truck
from tsf.filters import NonlinearFilter, default_tuning


def accepted_hitch_angle(filter_, max_angle_deg=54.9, tol_deg=0.1):
    """Find the largest feasible initial hitch angle using bisection."""

    def feasible(phi_deg):
        # Full state: [px, py, theta, phi]
        x0 = np.zeros(4)
        x0[3] = np.deg2rad(phi_deg)

        # Reset before every solve
        filter_.reset()
        plan = filter_.solve(x0, 0.0)
        return plan.ok

    low = 0.0
    high = max_angle_deg

    if not feasible(low):
        return 0.0

    if feasible(high):
        return high

    while high - low > tol_deg:
        mid = (low + high) / 2

        if feasible(mid):
            low = mid
        else:
            high = mid

    return low


def main():
    p = Truck()

    # Try only a few combinations: each new N requires compilation.
    experiments = [
        (20, 10),
        (30, 10),
        (40, 10),
        (40, 15),
        (40, 20),
        (50, 15),
        (50, 20),
        (75, 15),
        (75, 20),
        (100, 15),
        (100, 20),
    ]

    for N, angle_lim_deg in experiments:
        tuning = default_tuning("nonlinear", p)
        tuning = tuning.__class__(
            N=N,
            Q=tuning.Q,
            R=tuning.R,
            angle_lim=np.deg2rad(angle_lim_deg),
        )

        print(f"\nTesting N={N}, angle_lim={angle_lim_deg}°")

        filter_ = NonlinearFilter(p, 12.0, -1, tuning=tuning)

        accepted = accepted_hitch_angle(filter_)

        print(f"Accepted hitch angle: {accepted:.2f}°")


if __name__ == "__main__":
    main()
