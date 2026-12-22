from dataclasses import replace
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from tsf.model import Truck
from tsf.filters import LinearFilter, default_tuning


# ---------------------------------------------------------------------
# Configuration
# ---------------------------------------------------------------------

OUTPUT_DIR = Path("plots/deliverable_2")
OUTPUT_DIR.mkdir(parents=True, exist_ok=True)

WIDTH = 12.0
DIRECTION = -1  # Reverse driving
DS = 0.25
HORIZON = 30

WEIGHTINGS = {
    "identity": {
        "label": r"$Q=I,\ R=1$",
        "Q": np.eye(3),
        "R": 1000 * np.eye(1),
    },
    "weighted": {
        "label": r"$Q=\mathrm{diag}(1,100,100),\ R=1000$",
        "Q": np.diag([1.0, 100.0, 100.0]),
        "R": 1000 * np.eye(1),
    },
}

PROJECTIONS = {
    "theta_phi": {
        "dims": (1, 2),
        "xlabel": r"$\theta$ [rad]",
        "ylabel": r"$\phi_i$ [rad]",
        "title": r"Projection onto $(\theta,\phi_i)$",
    },
    "py_phi": {
        "dims": (0, 2),
        "xlabel": r"$p_y$ [m]",
        "ylabel": r"$\phi_i$ [rad]",
        "title": r"Projection onto $(p_y,\phi_i)$",
    },
}


# ---------------------------------------------------------------------
# Build filters and plot feasible sets
# ---------------------------------------------------------------------


def build_filter(p, Q, R, N=HORIZON):
    """Construct a reverse-driving linear filter."""
    base = default_tuning("linear", p)
    tuning = replace(base, N=N, Q=Q, R=R)

    return LinearFilter(
        p,
        width=WIDTH,
        d=DIRECTION,
        ds=DS,
        tuning=tuning,
    )


def plot_projection(polyhedron, dims, ax):
    """Project a polyhedron and draw its 2D representation."""
    projection = polyhedron.projection(dims=dims)
    projection.plot(ax)


def plot_feasible_sets(p):
    """
    Plot X and Xf for both Q weightings.

    Four figures are generated:
      - Q = I, projection (theta, phi_i)
      - Q = I, projection (p_y, phi_i)
      - Q = diag(1,100,100), projection (theta, phi_i)
      - Q = diag(1,100,100), projection (p_y, phi_i)
    """

    for name, weighting in WEIGHTINGS.items():
        print(f"\nGenerating plots for {weighting['label']}")

        filter_ = build_filter(
            p,
            Q=weighting["Q"],
            R=weighting["R"],
        )

        X = filter_.lin.X
        Xf = filter_.lin.Xf

        for projection_name, projection_info in PROJECTIONS.items():
            fig, ax = plt.subplots(figsize=(7, 6))

            # Plot the complete state constraint set.
            plot_projection(
                X,
                projection_info["dims"],
                ax,
            )

            # Plot the terminal invariant set.
            plot_projection(
                Xf,
                projection_info["dims"],
                ax,
            )

            ax.set_xlabel(projection_info["xlabel"])
            ax.set_ylabel(projection_info["ylabel"])

            ax.set_title(f"{projection_info['title']}\n{weighting['label']}")

            ax.grid(True)
            ax.set_aspect("equal", adjustable="datalim")

            filename = f"sets_{name}_{projection_name}.pdf"

            fig.savefig(
                OUTPUT_DIR / filename,
                bbox_inches="tight",
            )

            plt.close(fig)

            print(f"Saved: {OUTPUT_DIR / filename}")


# ---------------------------------------------------------------------
# Final tuning parameters
# ---------------------------------------------------------------------


def print_final_tuning(p):
    """Print the tuning used in the final benchmark."""

    tuning = default_tuning("linear", p)

    print("\n" + "=" * 65)
    print("FINAL LINEAR FILTER TUNING")
    print("=" * 65)

    print(f"N = {tuning.N}")
    print("Q =")
    print(tuning.Q)
    print("R =")
    print(tuning.R)


# ---------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------


def main():
    p = Truck()

    plot_feasible_sets(p)
    print_final_tuning(p)

    print("\nAll deliverable plots generated in:")
    print(OUTPUT_DIR.resolve())


if __name__ == "__main__":
    main()
