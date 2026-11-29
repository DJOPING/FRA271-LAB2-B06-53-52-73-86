"""Stepper Exp 1: measured speed (mean +/- SD of 3 runs) vs STEP frequency, compared with theory.

Data: Encoder mean speed per run, typed in the report tables (Full, Half, Microstep 1/4).
Theory: n_rpm = 60 * f * 1.8 / (360 * k) = 60 f / (200 k)
"""
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

data = {
    ("Full Step", 1): {300: [90.01, 90.41, 89.98], 400: [119.72, 119.91, 120.25], 500: [149.84, 149.87, 149.98],
                       600: [180.02, 180.02, 179.98], 700: [210.00, 210.02, 210.00]},
    ("Half Step", 2): {200: [30.09, 30.51, 30.71], 400: [59.99, 60.16, 59.99], 600: [89.98, 89.99, 90.00],
                       800: [120.12, 120.30, 120.04], 1000: [149.99, 149.98, 150.08]},
    ("Microstep 1/4", 4): {400: [30.02, 29.98, 29.98], 800: [59.98, 60.04, 60.07], 1200: [89.99, 89.96, 90.00],
                           1600: [119.97, 119.97, 119.99], 2000: [149.89, 149.96, 149.96]},
}
colors = {1: "tab:blue", 2: "tab:orange", 4: "tab:green"}
plt.rcParams.update({"font.size": 11, "axes.grid": True, "grid.alpha": 0.3})
fig, ax = plt.subplots(1, 2, figsize=(12, 4.6))
rows = []
for (name, k), d in data.items():
    f = np.array(sorted(d)); m = np.array([np.mean(d[x]) for x in f]); s = np.array([np.std(d[x], ddof=1) for x in f])
    th = 60 * f / (200 * k)
    slope = np.polyfit(f, m, 1)[0]
    ff = np.linspace(0, 2100, 50)
    ax[0].plot(ff, 60 * ff / (200 * k), "--", color=colors[k], lw=1)
    ax[0].errorbar(f, m, yerr=s, fmt="o", color=colors[k], capsize=4, label=f"{name} (k = {k})")
    err = (m - th) / th * 100
    ax[1].errorbar(f, err, yerr=s / th * 100, fmt="o-", color=colors[k], capsize=4, label=name)
    for x, mm, ss, t, e in zip(f, m, s, th, err):
        rows.append((name, x, t, mm, ss, e))
    print(f"{name}: slope = {slope:.5f} rpm/Hz (theory {60/(200*k):.5f})")
ax[0].set(title="(a) Speed vs STEP frequency (dashed = theory)", xlabel="STEP frequency (Hz)", ylabel="Speed (rpm)",
          xlim=(0, 2100), ylim=(0, 230))
ax[0].legend()
ax[1].axhline(0, color="k", lw=0.8)
ax[1].set(title="(b) Error from theory (mean ± SD, n = 3)", xlabel="STEP frequency (Hz)", ylabel="Error (%)")
ax[1].legend()
fig.tight_layout()
fig.savefig(r"D:\FRA271\LAB2\figures_own\stepper_speed_vs_freq.png", dpi=200)
for r in rows:
    print(f"{r[0]:14s} {r[1]:5d} {r[2]:7.2f} {r[3]:8.2f} {r[4]:6.2f} {r[5]:+6.2f}")
