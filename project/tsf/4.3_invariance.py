from tsf.model import Truck
from tsf.filters import default_tuning, nonlinear_setup, invariance_violation
import numpy as np

p = Truck()

width = 12.0
ds = 0.25

# Replace these with your selected values
N = 40
angle_lim = np.deg2rad(20.0)

tuning = default_tuning("nonlinear", p)
tuning = tuning.__class__(
    N=N,
    Q=tuning.Q,
    R=tuning.R,
    angle_lim=angle_lim,
)

for d in [-1, 1]:
    setup = nonlinear_setup(p, width, d, ds, tuning=tuning)

    violation = invariance_violation(setup.Xf, setup.K, p, d, ds, width)

    print(f"Direction d={d}: invariance violation = {violation}")
