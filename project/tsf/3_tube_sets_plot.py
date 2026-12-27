"""Compare the sets of the reverse tube filter (part 3) with those of the linear filter (part 2),
for the first tube tuning of Todo 3.2 and for the final one in default_tuning.
Grey / light green: X and Xf of part 2. Dashed: X of part 3 (corner errors, angle_lim), before E.
Blue / green: X_tilde = X - E and Xf_tilde. State x = (p_y, theta, phi); angles in rad.
Run from the project folder."""

from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from tsf.filters import Tuning, default_tuning, linear_setup, robust_constraints, tube_setup
from tsf.model import Truck

p, width, d, ds = Truck(), 12.0, -1, 0.25
lin = linear_setup(p, width, d, ds)  # part 2, final linear tuning


def describe(t: Tuning) -> str:
    q = ", ".join(f"{v:g}" for v in np.diag(t.Q))
    return rf"$Q_e = \mathrm{{diag}}({q})$, $R_e = {t.R[0, 0]:g}$, $N = {t.N}$, angle_lim $= {np.rad2deg(t.angle_lim):g}°$"


tunings = [
    ("First tuning", Tuning(40, np.eye(3), np.eye(1), angle_lim=np.deg2rad(15.0))),
    ("Final tuning", default_tuning("tube", p)),
]
planes = [((1, 2), r"$\theta$ (rad)", r"$\phi$ (rad)"), ((0, 2), r"$p_y$ (m)", r"$\phi$ (rad)")]
fig, axes = plt.subplots(2, 2, figsize=(12, 10))

for row, (name, t) in zip(axes, tunings):
    _, _, X3, _ = robust_constraints(p, width, d, ds, 0.1, t.angle_lim)
    tube = tube_setup(p, width, d, ds, tuning=t)
    for ax, (dims, xl, yl) in zip(row, planes):
        lin.X.projection(dims=dims).plot(ax, color="lightgray", edge_color="k", opacity=0.6, label=r"$\mathcal{X}$ (part 2)")
        lin.Xf.projection(dims=dims).plot(ax, color="tab:green", edge_color="tab:green", opacity=0.15, label=r"$\mathcal{X}_f$ (part 2)")
        X3.projection(dims=dims).plot(ax, color="none", edge_color="k", linestyle="--", label=r"$\mathcal{X}$ (part 3, before $\mathcal{E}$)")
        tube.X_tilde.projection(dims=dims).plot(
            ax, color="tab:blue", edge_color="tab:blue", opacity=0.45, label=r"$\tilde{\mathcal{X}} = \mathcal{X} \ominus \mathcal{E}$"
        )
        tube.Xf_tilde.projection(dims=dims).plot(ax, color="tab:green", edge_color="darkgreen", opacity=0.6, label=r"$\tilde{\mathcal{X}}_f$")
        ax.set(xlabel=xl, ylabel=yl)
        ax.grid(alpha=0.25)
    row[0].set_title(f"{name}: " + describe(t) + rf", $\tilde u = {tube.u_tilde / p.u_max:.2f}\,u_{{\max}}$", loc="left", fontsize=10)

fig.suptitle("Tube filter sets in reverse, compared with the linear filter")
fig.tight_layout(rect=(0, 0.06, 1, 1))
fig.legend(*axes[0, 0].get_legend_handles_labels(), loc="lower center", ncol=3)

out = Path(__file__).resolve().parents[1] / "figures"
fig.savefig(out / "tube_sets.pdf", bbox_inches="tight")
fig.savefig(out / "tube_sets.png", dpi=150, bbox_inches="tight")
plt.show()
