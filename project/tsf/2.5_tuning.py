"""Experiments for Todo 2.5: accepted initial hitch angle of the linear filter.

Run this from the project environment after constructing the Truck instance `p`:

    from todo25_experiment import compare_linear_tunings
    results = compare_linear_tunings(p)

The reverse filter is tested (d=-1), with the truck centered and aligned and
with a straight-driving request u_D=0. Angles returned/stored by the helper
are in degrees for convenient plotting.
"""

from dataclasses import replace

import matplotlib.pyplot as plt
import numpy as np
from tsf.model import Truck

from tsf.filters import LinearFilter, default_tuning


def accepted_hitch_angle(filter_, tol_deg=0.1, max_angle_deg=89.0):
    """Largest accepted positive initial hitch angle, found by bisection.

    Returns degrees. The initial state is (x, y, theta, phi)=(0, 0, 0, phi).
    """
    low = 0.0
    high = np.deg2rad(max_angle_deg)

    filter_.reset()
    if not filter_.solve(np.array([0.0, 0.0, 0.0, low]), 0.0).ok:
        raise RuntimeError("The filter does not accept the zero hitch-angle state.")

    filter_.reset()
    if filter_.solve(np.array([0.0, 0.0, 0.0, high]), 0.0).ok:
        raise RuntimeError(
            f"The upper bound ({max_angle_deg} deg) is still accepted. "
            "Increase max_angle_deg or inspect the feasible-angle range."
        )

    tol = np.deg2rad(tol_deg)
    while high - low > tol:
        mid = 0.5 * (low + high)
        filter_.reset()  # important for consistency across all solves
        plan = filter_.solve(np.array([0.0, 0.0, 0.0, mid]), 0.0)
        if plan.ok:
            low = mid
        else:
            high = mid

    return float(np.rad2deg(low))


def compare_linear_tunings(
    p,
    width=12.0,
    d=-1,
    ds=0.25,
    horizons=(5, 10, 20, 30, 40, 50),
    tol_deg=0.1,
):
    """Run both required Q weightings over the requested horizons and plot them.

    Returns a dictionary mapping each weighting label to accepted angles (degrees).
    """
    base = default_tuning("linear", p)
    weightings = {
        r"$Q=I$": np.eye(3),
        r"$Q=\mathrm{diag}(1,100,100)$": np.diag([1.0, 100.0, 100.0]),
    }
    results = {label: [] for label in weightings}

    for label, Q in weightings.items():
        for N in horizons:
            tuning = replace(base, N=N, Q=Q, R=1000 * np.eye(1))
            filter_ = LinearFilter(p, width, d, ds, tuning=tuning)
            angle = accepted_hitch_angle(filter_, tol_deg=tol_deg)
            results[label].append(angle)
            print(f"{label}, N={N:2d}: accepted hitch angle = {angle:.2f} deg")

    for label, angles in results.items():
        plt.plot(horizons, angles, marker="o", label=label)

    plt.axhline(30.0, linestyle="--", label="30 degree requirement")
    plt.xlabel("Prediction horizon N")
    plt.ylabel("Accepted hitch angle (degrees)")
    plt.title("Linear filter: accepted hitch angle vs horizon")
    plt.grid(True)
    plt.legend()
    plt.tight_layout()
    plt.show()

    return results


def main():
    """Run the Todo 2.5 tuning experiments."""

    # Create the truck parameters
    p = Truck()  # Replace with your actual Truck initialization if needed

    # Run the experiments
    results = compare_linear_tunings(p)

    print("\nFinal results:")
    for weighting, angles in results.items():
        print(f"{weighting}: {angles}")


if __name__ == "__main__":
    main()
