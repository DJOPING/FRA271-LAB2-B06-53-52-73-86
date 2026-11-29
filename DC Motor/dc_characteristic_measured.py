"""Rebuild the DC motor characteristic curves from measured end points only.

Stall points  : Exp 1 locked-rotor run (Sign-Magnitude, 2000 Hz, 12 V supply)
No-load points: Exp 2 no-load run, same mode and PWM frequency (mean of 3 repeats)
Output        : DC_Characteristic_Measured.png + printed summary values
"""
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

V_SUPPLY = 12.0
# Exp 1, locked rotor: duty %, torque (N m), current (A)
lock = {20: (0.024811, 1.4842), 40: (0.074432, 3.2540), 60: (0.128565, 5.3249),
        80: (0.184953, 7.0058), 100: (0.225553, 8.6630)}
# Exp 2, no load, Sign-Magnitude 2000 Hz: duty %, speed (rpm), |current| (A)
noload = {60: (975.84, 1.5122), 80: (1446.9, 1.5575), 100: (1911.8, 1.6871)}

# Kt from torque vs current (all locked-rotor points)
I = np.array([v[1] for v in lock.values()]); T = np.array([v[0] for v in lock.values()])
kt, b = np.polyfit(I, T, 1)
r2 = 1 - np.sum((T - (kt * I + b)) ** 2) / np.sum((T - T.mean()) ** 2)
i0 = -b / kt

# 12 V curves from measured no-load and stall points (linear DC motor model)
tau_st, i_st = lock[100]
rpm_nl, i_nl = noload[100]
w_nl = rpm_nl * 2 * np.pi / 60
tau = np.linspace(0, tau_st, 400)
w = w_nl * (1 - tau / tau_st)
i = i_nl + (i_st - i_nl) * tau / tau_st
p_in = V_SUPPLY * i
p_out = tau * w
eff = np.where(p_in > 0, p_out / p_in * 100, 0)
k = int(np.argmax(eff)); kp = int(np.argmax(p_out))

print(f"Kt = {kt:.4f} N m/A, R2 = {r2:.4f}, zero-torque current = {i0:.3f} A")
print(f"No-load 12 V: {rpm_nl:.1f} rpm ({w_nl:.2f} rad/s), {i_nl:.3f} A")
print(f"Stall 12 V : {tau_st:.4f} N m, {i_st:.3f} A")
print(f"Max Pout   : {p_out[kp]:.2f} W at {tau[kp]:.4f} N m, {w[kp]*60/2/np.pi:.0f} rpm")
print(f"Max eff    : {eff[k]:.1f} % at {tau[k]:.4f} N m, {w[k]*60/2/np.pi:.0f} rpm, {i[k]:.3f} A")
print(f"Ke (from no-load) = {(V_SUPPLY - i_nl*1.3231)/w_nl:.4f} V s/rad")

plt.rcParams.update({"font.size": 11, "axes.grid": True, "grid.alpha": 0.3})
fig, ax = plt.subplots(2, 2, figsize=(12, 8.2))
cols = {60: "tab:orange", 80: "tab:red", 100: "tab:blue"}
for d in (60, 80, 100):
    ts, _ = lock[d]; rn, _ = noload[d]
    ax[0, 0].plot([0, ts], [rn, 0], "-", color=cols[d], lw=2, label=f"{d}% PWM ({V_SUPPLY*d/100:.1f} V)")
    ax[0, 0].plot([0, ts], [rn, 0], "o", color=cols[d], ms=6)
ax[0, 0].set(title="(a) Speed vs Torque (measured end points)", xlabel="Torque (N·m)", ylabel="Speed (rpm)",
             xlim=(0, 0.25), ylim=(0, 2200))
ax[0, 0].legend()
xx = np.linspace(0, 9.5, 50)
ax[0, 1].plot(I, T, "rs", ms=8, label="Measured (locked rotor)")
ax[0, 1].plot(xx, np.clip(kt * xx + b, 0, None), "k--", label=f"Fit: Kt = {kt:.4f} N·m/A (R² = {r2:.4f})")
ax[0, 1].set(title="(b) Torque vs Current", xlabel="Current (A)", ylabel="Torque (N·m)", xlim=(0, 10), ylim=(0, 0.25))
ax[0, 1].legend()
ax[1, 0].plot(tau, p_in, "m--", lw=2, label="Input power Pin")
ax[1, 0].plot(tau, p_out, "g-", lw=2, label="Output power Pout")
ax[1, 0].plot(tau[kp], p_out[kp], "k*", ms=12, label=f"Max Pout = {p_out[kp]:.1f} W")
ax[1, 0].set(title="(c) Power vs Torque at 12 V", xlabel="Torque (N·m)", ylabel="Power (W)", xlim=(0, 0.25))
ax[1, 0].legend()
ax[1, 1].plot(tau, eff, "-", color="tab:cyan", lw=2, label="Efficiency")
ax[1, 1].plot(tau[k], eff[k], "r*", ms=14,
              label=f"Max η = {eff[k]:.1f}% @ {tau[k]:.3f} N·m ({w[k]*60/2/np.pi:.0f} rpm)")
ax[1, 1].set(title="(d) Efficiency vs Torque at 12 V", xlabel="Torque (N·m)", ylabel="Efficiency (%)",
             xlim=(0, 0.25), ylim=(0, max(eff) * 1.25))
ax[1, 1].legend()
fig.suptitle("DC Motor Characteristic at 12 V from measured no-load (Exp 2) and stall (Exp 1) points",
             fontweight="bold")
fig.tight_layout()
fig.savefig(r"D:\FRA271\LAB2\DC_drive\DC_Characteristic_Measured.png", dpi=200)
print("saved")
