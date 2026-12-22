import numpy as np
from tsf.model import jackknife_angle, Truck
import matplotlib.pyplot as plt

p = Truck()

print(f"Jackknife angle: {np.rad2deg(jackknife_angle(p)):.6f} deg")
L1 = p.trailers[0].L


phi = np.linspace(0, np.pi / 2, 500)


def phi_dot(phi, d, u, L1, M):
    return d * (u / (1 - M * u * np.cos(phi)) - np.sin(phi) / (L1 + M * np.cos(phi)))


plt.plot(np.rad2deg(phi), np.rad2deg(phi_dot(phi, 1, p.u_max, L1, p.M)), label="Forward")

plt.plot(np.rad2deg(phi), np.rad2deg(phi_dot(phi, -1, p.u_max, L1, p.M)), label="Reverse")

plt.axhline(0, color="black", linewidth=0.8)
plt.xlabel(r"Hitch angle $\phi$ (deg)")
plt.ylabel(r"Hitch angle rate $\phi'$ (deg/m)")
plt.title("Hitch angle dynamics at full steering lock")
plt.legend()
plt.grid()
plt.show()
