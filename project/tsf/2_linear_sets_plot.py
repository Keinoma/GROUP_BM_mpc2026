"""Plot X and the terminal set Xf of the reverse linear filter for the two weightings of Todo 2.5
and the final tuning. State x = (p_y, theta, phi); angles in rad. Run from the project folder."""

from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from tsf.filters import Tuning, default_tuning, linear_setup
from tsf.model import Truck

p, width, d, ds = Truck(), 12.0, -1, 0.25
final = default_tuning("linear", p)
weightings = [
    (Tuning(20, np.eye(3), np.eye(1)), "tab:orange", r"$\mathcal{X}_f$, $Q = I$, $R = 1$"),
    (Tuning(20, np.diag([1.0, 100.0, 100.0]), np.eye(1)), "tab:blue", r"$\mathcal{X}_f$, $Q = \mathrm{diag}(1, 100, 100)$, $R = 1$"),
    (final, "tab:green", rf"$\mathcal{{X}}_f$, final: $Q = \mathrm{{diag}}({', '.join(f'{q:g}' for q in np.diag(final.Q))})$, $R = {final.R[0, 0]:g}$"),
]
setups = [(linear_setup(p, width, d, ds, tuning=t), c, lbl) for t, c, lbl in weightings]

planes = [((1, 2), r"$\theta$ (rad)", r"$\phi$ (rad)"), ((0, 2), r"$p_y$ (m)", r"$\phi$ (rad)")]
fig, axes = plt.subplots(1, 2, figsize=(12, 5))

for ax, (dims, xl, yl) in zip(axes, planes):
    setups[0][0].X.projection(dims=dims).plot(ax, color="lightgray", edge_color="k", opacity=0.6, label=r"$\mathcal{X}$")
    for lin, c, lbl in setups:
        lin.Xf.projection(dims=dims).plot(ax, color=c, edge_color=c, opacity=0.35, label=lbl)
    ax.set(xlabel=xl, ylabel=yl)
    ax.grid(alpha=0.25)
fig.suptitle("Linear filter sets in reverse")
fig.tight_layout(rect=(0, 0.1, 1, 1))
fig.legend(*axes[0].get_legend_handles_labels(), loc="lower center", ncol=2)

out = Path(__file__).resolve().parents[1] / "figures"
fig.savefig(out / "linear_sets.pdf", bbox_inches="tight")
fig.savefig(out / "linear_sets.png", dpi=150, bbox_inches="tight")
plt.show()
