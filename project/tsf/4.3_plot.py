import matplotlib.pyplot as plt
from pathlib import Path

plt.figure(figsize=(7, 4.5))

plt.plot(
    [20, 30, 40],
    [27.61, 30.35, 32.44],
    "o-", label=r"$\mathrm{angle\_lim}=10^\circ$"
)

plt.plot(
    [40, 50, 75, 100],
    [33.62, 35.33, 36.99, 37.74],
    "s-", label=r"$\mathrm{angle\_lim}=15^\circ$"
)

plt.plot(
    [40, 50, 75, 100],
    [34.53, 35.28, 36.40, 37.42],
    "^-", label=r"$\mathrm{angle\_lim}=20^\circ$"
)

plt.axhline(33, color="red", linestyle="--",
            label="Required hitch angle")

plt.axhline(45.056, color="gray", linestyle=":",
            label="Jackknife angle")

plt.scatter(40, 34.53, s=140, facecolors="none",
            edgecolors="black", label="Selected tuning")

plt.xlabel("Prediction horizon $N$")
plt.ylabel("Accepted hitch angle (deg)")
plt.grid(alpha=0.25)
plt.legend()
plt.tight_layout()

Path("plots").mkdir(exist_ok=True)
plt.savefig("plots/nonlinear_tuning.pdf")
plt.show()