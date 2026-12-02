#!/usr/bin/env python3
"""Plot the host-simulation CSVs into PNGs for the README.

Usage:
    python3 tools/plot.py [sim_out_dir] [img_dir]
    (defaults: build-host/sim_out  docs/img)
"""
import csv
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

C1, C2, C3, C4 = "#257de0", "#f47230", "#00b894", "#f2a600"
SETPOINT = "#5f5f5f"
TEXT = "#2b2b2b"
GRID = "#e6e6e6"

plt.rcParams.update({
    "figure.dpi": 110,
    "savefig.dpi": 140,
    "font.size": 9.5,
    "axes.edgecolor": "#bdbdbd",
    "axes.labelcolor": TEXT,
    "axes.titlesize": 10.5,
    "axes.titleweight": "bold",
    "axes.titlecolor": TEXT,
    "axes.grid": True,
    "grid.color": GRID,
    "grid.linewidth": 0.8,
    "axes.spines.top": False,
    "axes.spines.right": False,
    "xtick.color": "#6b6b6b",
    "ytick.color": "#6b6b6b",
    "lines.linewidth": 1.6,
    "legend.frameon": False,
    "legend.fontsize": 8.5,
})


def load(path):
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    return {k: [float(r[k]) for r in rows] for k in rows[0]}


def save(fig, img_dir, name):
    fig.tight_layout()
    out = os.path.join(img_dir, name)
    fig.savefig(out, facecolor="white")
    plt.close(fig)
    print("wrote", out)


def plot_closed_loop(d, img_dir):
    t = d["t"]
    fig, axes = plt.subplots(3, 1, figsize=(8.5, 7.2), sharex=True)
    for ax, axis, colour in zip(axes, ("roll", "pitch", "yaw"), (C1, C2, C3)):
        ax.plot(t, d[f"{axis}_sp"], color=SETPOINT, lw=1.2, ls="--", label="setpoint")
        ax.plot(t, d[axis], color=colour, label="true (plant)")
        ax.set_ylabel(f"{axis} [deg]")
        ax.legend(loc="upper left", ncol=2)
    axes[0].set_title("Closed-loop attitude steps (1 kHz FlightCore on a simulated gimbal rig)")
    axes[0].annotate("0.25 N·m gust", xy=(9.0, 3.5), xytext=(7.6, 15),
                     color=TEXT, fontsize=8.5, arrowprops=dict(arrowstyle="->", color="#8a8a8a"))
    axes[0].annotate("35° step at 85% throttle", xy=(10.6, 30), xytext=(6.2, 30),
                     color=TEXT, fontsize=8.5, arrowprops=dict(arrowstyle="->", color="#8a8a8a"))
    axes[-1].set_xlabel("time [s]")
    save(fig, img_dir, "step_response.png")

    i0 = next(i for i, x in enumerate(t) if x >= 1.9)
    i1 = next(i for i, x in enumerate(t) if x >= 3.0)
    tz = t[i0:i1]
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(8.5, 5.2), sharex=True)
    a1.plot(tz, d["roll_sp"][i0:i1], color=SETPOINT, ls="--", lw=1.2, label="setpoint")
    a1.plot(tz, d["roll"][i0:i1], color=C1, label="true")
    a1.plot(tz, d["roll_est"][i0:i1], color=C2, lw=1.2, label="Mahony estimate")
    a1.set_ylabel("roll [deg]")
    a1.set_title("Roll 20° step: outer angle loop")
    a1.legend(loc="lower right")
    a2.plot(tz, d["p_sp"][i0:i1], color=SETPOINT, ls="--", lw=1.2, label="rate setpoint (outer loop)")
    a2.plot(tz, d["p"][i0:i1], color=C1, label="true roll rate")
    a2.set_ylabel("roll rate [deg/s]")
    a2.set_xlabel("time [s]")
    a2.set_title("Inner rate loop tracking")
    a2.legend(loc="upper right")
    save(fig, img_dir, "roll_step_zoom.png")

    fig, ax = plt.subplots(figsize=(8.5, 3.6))
    for k, c in zip(("m1", "m2", "m3", "m4"), (C1, C2, C3, C4)):
        ax.plot(t, d[k], color=c, lw=1.1, label=k.upper())
    ax.set_ylim(-0.02, 1.05)
    ax.set_ylabel("motor command [0..1]")
    ax.set_xlabel("time [s]")
    ax.set_title("Motor outputs (mixer keeps roll authority at 85% throttle by trading thrust)")
    ax.legend(loc="upper left", ncol=4)
    save(fig, img_dir, "motors.png")


def plot_estimator(d, img_dir):
    t = d["t"]
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(8.5, 5.6), sharex=True)
    a1.plot(t, d["roll"], color=SETPOINT, ls="--", lw=1.2, label="true roll")
    a1.plot(t, d["mahony_roll"], color=C1, label="Mahony kp=1, ki=0.5")
    a1.plot(t, d["mahony5_roll"], color=C2, lw=1.2, label="Mahony kp=5")
    a1.plot(t, d["comp_roll"], color=C3, lw=1.2, label="complementary τ=0.5 s")
    a1.set_ylabel("roll [deg]")
    a1.set_title("Estimator convergence from identity (truth: 30° roll, -20° pitch, swaying)")
    a1.legend(loc="lower right", ncol=2)
    a2.semilogy(t, [max(v, 1e-2) for v in d["err_mahony"]], color=C1, label="Mahony kp=1, ki=0.5")
    a2.semilogy(t, [max(v, 1e-2) for v in d["err_mahony5"]], color=C2, lw=1.2, label="Mahony kp=5")
    a2.semilogy(t, [max(v, 1e-2) for v in d["err_comp"]], color=C3, lw=1.2, label="complementary")
    a2.set_ylabel("tilt error [deg] (log)")
    a2.set_xlabel("time [s]")
    a2.set_title("Tilt error with 1.5 / -1.0 deg/s gyro bias: only Mahony's integral term removes it")
    a2.legend(loc="upper right")
    save(fig, img_dir, "mahony_convergence.png")


def plot_antiwindup(d, img_dir):
    t = d["t"]
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(8.5, 5.2), sharex=True)
    a1.plot(t, d["setpoint"], color=SETPOINT, ls="--", lw=1.2, label="setpoint")
    a1.plot(t, d["angle_aw"], color=C1, label="with anti-windup")
    a1.plot(t, d["angle_naive"], color=C2, label="without (naive integrator)")
    a1.set_ylabel("angle [deg]")
    a1.set_title("60° step with a saturating actuator and a constant disturbance")
    a1.legend(loc="lower right")
    a2.plot(t, d["i_aw"], color=C1, label="with anti-windup")
    a2.plot(t, d["i_naive"], color=C2, label="without")
    a2.set_ylabel("rate-PID integrator")
    a2.set_xlabel("time [s]")
    a2.legend(loc="upper right")
    save(fig, img_dir, "antiwindup.png")


def main():
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    sim_dir = sys.argv[1] if len(sys.argv) > 1 else os.path.join(root, "build-host", "sim_out")
    img_dir = sys.argv[2] if len(sys.argv) > 2 else os.path.join(root, "docs", "img")
    os.makedirs(img_dir, exist_ok=True)
    plot_closed_loop(load(os.path.join(sim_dir, "closed_loop.csv")), img_dir)
    plot_estimator(load(os.path.join(sim_dir, "estimator.csv")), img_dir)
    plot_antiwindup(load(os.path.join(sim_dir, "antiwindup.csv")), img_dir)


if __name__ == "__main__":
    main()
