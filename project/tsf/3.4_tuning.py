"""import numpy as np

from tsf.filters import tube_setup, default_tuning
from tsf.sets import lp_max
from tsf.model import Truck

p = Truck()
tuning = default_tuning("tube", p)

try:
    tube = tube_setup(p, 12.0, -1, 0.25, tuning=tuning)

    # Remaining steering authority
    print("u_tilde:", tube.u_tilde)
    print("u_max:", p.u_max)
    print("Remaining steering (%):", 100 * tube.u_tilde / p.u_max)

    # Maximum allowed hitch angle in X_tilde
    # Adapt the direction to the actual state ordering.
    phi_direction = np.array([0.0, 1.0, 0.0])

    phi_max_positive = lp_max(phi_direction, tube.X_tilde.A, tube.X_tilde.b)

    phi_max_negative = lp_max(-phi_direction, tube.X_tilde.A, tube.X_tilde.b)

    phi_max = max(phi_max_positive, phi_max_negative)

    print("Maximum allowed hitch angle (rad):", phi_max)
    print("Maximum allowed hitch angle (deg):", np.degrees(phi_max))

except ValueError as e:
    print("Invalid tuning:", e)
"""

"""Experiments for Todo 3.4: tuning the tube filter.

Tests the reverse filter (d=-1), measuring:
- Maximum accepted initial hitch angle.
- Remaining steering authority.

Angles are reported in degrees.
"""

from dataclasses import replace

import matplotlib.pyplot as plt
import numpy as np

from tsf.model import Truck
from tsf.filters import TubeFilter, default_tuning

MIN_HITCH_ANGLE_DEG = 20.0
MIN_STEERING_RATIO = 0.7


def accepted_hitch_angle(filter_, tol_deg=0.1, max_angle_deg=89.0):
    """Find the largest accepted positive initial hitch angle."""

    low = 0.0
    high = np.deg2rad(max_angle_deg)

    # Tube state: [py, phi, theta]
    def initial_state(phi):
        x0 = np.zeros(4)
        x0[3] = phi
        return x0

    filter_.reset()
    if not filter_.solve(initial_state(low), 0.0).ok:
        raise RuntimeError("The filter does not accept zero hitch angle.")

    filter_.reset()
    if filter_.solve(initial_state(high), 0.0).ok:
        raise RuntimeError(f"The upper bound ({max_angle_deg} deg) is still accepted.")

    tol = np.deg2rad(tol_deg)

    while high - low > tol:
        mid = 0.5 * (low + high)

        filter_.reset()
        plan = filter_.solve(initial_state(mid), 0.0)

        if plan.ok:
            low = mid
        else:
            high = mid

    return float(np.rad2deg(low))


def compare_tube_tunings(
    p,
    width=12.0,
    d=-1,
    ds=0.25,
    horizons=(5, 10, 20, 30, 40, 50, 75, 100, 125, 150, 175, 200),
    tol_deg=0.1,
):
    """Compare Q weightings over different prediction horizons."""

    base = default_tuning("tube", p)

    weightings = {
        r"$Q=I$": np.eye(3),
        r"$Q=\mathrm{diag}(1,150,100)$$": np.diag([1.0, 150.0, 100.0]),
        r"$Q=\mathrm{diag}(1,100,150)$$": np.diag([1.0, 100.0, 150.0]),
        r"$Q=\mathrm{diag}(1,100,100)$": np.diag([1.0, 100.0, 100.0]),
    }

    results = {label: [] for label in weightings}
    steering_results = {label: [] for label in weightings}

    for label, Q in weightings.items():
        for N in horizons:
            tuning = replace(base, N=N, Q=Q, R=np.eye(1))

            try:
                filter_ = TubeFilter(p, width, d, ds, tuning=tuning)

                angle = accepted_hitch_angle(filter_, tol_deg=tol_deg)

                # Remaining steering authority in reverse
                u_tilde = filter_.tube.u_tilde
                steering_ratio = u_tilde / p.u_max
                steering = 100.0 * steering_ratio

                steering_ok = steering_ratio >= MIN_STEERING_RATIO
                angle_ok = angle >= MIN_HITCH_ANGLE_DEG

                valid = steering_ok and angle_ok

                print(
                    f"{label}, N={N:2d}: "
                    f"angle={angle:.2f} deg, "
                    f"u_tilde={u_tilde:.5f}, "
                    f"u_max={p.u_max:.5f}, "
                    f"steering={steering:.2f}%, "
                    f"requirements={'PASS' if valid else 'FAIL'}"
                )

                results[label].append(angle)
                steering_results[label].append(steering)

                print(f"{label}, N={N:2d}: angle={angle:.2f} deg, steering={steering:.2f}%")

            except (ValueError, RuntimeError) as e:
                results[label].append(np.nan)
                steering_results[label].append(np.nan)

                print(f"{label}, N={N:2d}: Invalid tuning: {e}")

    # Plot accepted hitch angle
    for label, angles in results.items():
        plt.plot(horizons, angles, marker="o", label=label)

    plt.axhline(20.0, linestyle="--", label="20 degree requirement")
    plt.xlabel("Prediction horizon N")
    plt.ylabel("Accepted hitch angle (degrees)")
    plt.title("Tube filter: accepted hitch angle vs horizon")
    plt.grid(True)
    plt.legend()
    plt.tight_layout()
    plt.show()

    # Plot remaining steering authority
    for label, values in steering_results.items():
        plt.plot(horizons, values, marker="o", label=label)

    plt.axhline(70.0, linestyle="--", label="70% requirement")
    plt.xlabel("Prediction horizon N")
    plt.ylabel("Remaining steering authority (%)")
    plt.title("Tube filter: remaining steering vs horizon")
    plt.grid(True)
    plt.legend()
    plt.tight_layout()
    plt.show()

    return results, steering_results


def main():
    p = Truck()

    angles, steering = compare_tube_tunings(p)

    print("\nFinal accepted hitch angles:")
    for label, values in angles.items():
        print(f"{label}: {values}")

    print("\nFinal steering authority:")
    for label, values in steering.items():
        print(f"{label}: {values}")


if __name__ == "__main__":
    main()
