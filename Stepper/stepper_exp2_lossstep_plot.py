"""Stepper Exp 2: Pull-out (ramp) loss-step results, round 1.

Source: log printed by the group's MATLAB run on the lab board.
n_rpm = 60 f / (200 k)  (1.8 deg motor, microstep divider k)
1/16 and 1/32 did not lose step before the ramp ended (~45 kHz): plotted as lower bounds.
"""
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

modes = ["Full", "Half", "1/4", "1/8", "1/16", "1/32"]
k = np.array([1, 2, 4, 8, 16, 32])
f = np.array([3703.4, 8000.0, 19291.2, 29412.0, 44967.0, 44904.0])
lost = np.array([True, True, True, True, False, False])
rpm = 60 * f / (200 * k)
for m, kk, ff, rr, ll in zip(modes, k, f, rpm, lost):
    print(f"{m:5s} k={kk:2d} f={ff:9.1f} Hz  n={rr:7.1f} rpm  {'loss step' if ll else 'no loss (ramp end)'}")

plt.rcParams.update({"font.size": 11, "axes.grid": True, "grid.alpha": 0.3})
fig, ax = plt.subplots(1, 2, figsize=(12, 4.4))
x = np.arange(len(modes))
ax[0].bar(x[lost], f[lost] / 1000, color="tab:red", label="Loss step detected")
ax[0].bar(x[~lost], f[~lost] / 1000, color="none", edgecolor="tab:gray", hatch="//", label="No loss step up to ramp end")
ax[0].set(xticks=x, xticklabels=modes, xlabel="Drive mode", ylabel="STEP frequency (kHz)",
          title="(a) STEP frequency at loss step")
ax[0].legend(loc="upper left")
ax[1].bar(x[lost], rpm[lost], color="tab:blue", label="Speed at loss step")
ax[1].bar(x[~lost], rpm[~lost], color="none", edgecolor="tab:gray", hatch="//", label="Lower bound (no loss step yet)")
for i in x[~lost]:
    ax[1].annotate("", xy=(i, rpm[i] + 250), xytext=(i, rpm[i]), arrowprops=dict(arrowstyle="->", color="tab:gray"))
for i in x:
    ax[1].text(i, rpm[i] + 30, f"{rpm[i]:.0f}", ha="center", fontsize=10)
ax[1].set(xticks=x, xticklabels=modes, xlabel="Drive mode", ylabel="Speed (rpm)", ylim=(0, 2000),
          title="(b) Equivalent speed at loss step")
ax[1].legend(loc="upper left")
fig.tight_layout()
fig.savefig(r"D:\FRA271\LAB2\figures_own\stepper_lossstep_round1.png", dpi=200)
print("saved")
