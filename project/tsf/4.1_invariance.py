from tsf.model import Truck
from tsf.filters import linear_setup, nonlinear_setup, invariance_violation

p = Truck()

# Reverse driving parameters
width = 12.0
d = -1
ds = 0.25

# Build both terminal sets
lin = linear_setup(p, width, d, ds)
nonlin = nonlinear_setup(p, width, d, ds)

# Calculate invariance violations
violation_linear = invariance_violation(lin.Xf, lin.K, p, d, ds, width)

violation_nonlinear = invariance_violation(nonlin.Xf, nonlin.K, p, d, ds, width)

print("\n=== INVARIANCE VIOLATION (REVERSE) ===")
print(f"Part 2 - Linear terminal set:    {violation_linear}")
print(f"Part 4 - Nonlinear terminal set:  {violation_nonlinear}")
