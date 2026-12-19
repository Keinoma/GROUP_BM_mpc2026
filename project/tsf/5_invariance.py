from tsf.model import Truck, Trailer
from tsf.filters import nonlinear_setup, invariance_violation

p = Truck(trailers=(Trailer(), Trailer()))

for d in [-1, 1]:
    setup = nonlinear_setup(p, 12.0, d, 0.25)
    violation = invariance_violation(
        setup.Xf, setup.K, p, d, 0.25, 12.0
    )
    print(f"Direction d={d}: {violation}")