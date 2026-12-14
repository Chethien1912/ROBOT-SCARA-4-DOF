#!/usr/bin/env python3
"""
Ve anh mo ta chuyen dong tu file CSV cua traj_cli.

  python3 plot_traj.py out/traj.csv [--out out] [--show] [--snapshots 10]

Tao 3 anh PNG trong thu muc --out:
  1_motion.png     : quy dao dau cong tac (nhin tren XY, ben XZ, ben YZ) + hinh
                     canh tay tai nhieu thoi diem
  2_joints.png     : goc khop q1..q4 va van toc khop theo thoi gian
  3_cartesian.png  : x, y, z, phi va van toc dau cong tac theo thoi gian
"""
import argparse
import math
import os
import sys

import matplotlib

import numpy as np

STAGE_NAMES = {0: "Nâng Z", 1: "Di ngang", 2: "Hạ Z"}
STAGE_COLORS = {0: "#cfe8ff", 1: "#d6f2d0", 2: "#ffe0cc"}


def load(path):
    meta = {}
    points = {}
    with open(path, encoding="utf-8") as f:
        lines = f.read().splitlines()
    data_lines = []
    header = None
    for ln in lines:
        if ln.startswith("#"):
            k, _, v = ln[1:].strip().partition("=")
            if k.startswith("point"):
                points[int(k[5:])] = [float(x) for x in v.split()]
            else:
                meta[k] = v
        elif header is None:
            header = ln.split(",")
        elif ln.strip():
            data_lines.append([float(x) for x in ln.split(",")])
    arr = np.array(data_lines)
    cols = {name: arr[:, i] for i, name in enumerate(header)}
    return meta, points, cols


def floats(s):
    return [float(x) for x in s.split()]


def shade_stages(ax, t, seg, stage, mode):
    if mode != "seq":
        return
    start = 0
    for i in range(1, len(t) + 1):
        if i == len(t) or (seg[i], stage[i]) != (seg[start], stage[start]):
            ax.axvspan(t[start], t[min(i, len(t) - 1)],
                       color=STAGE_COLORS[int(stage[start])], alpha=0.55, lw=0)
            start = i


def stage_legend(ax):
    from matplotlib.patches import Patch
    ax.legend(handles=[Patch(color=STAGE_COLORS[k], label=STAGE_NAMES[k]) for k in (0, 1, 2)],
              loc="upper right", fontsize=8)


def plot_motion(meta, points, c, out, nsnap):
    l0, l1, l2, l3, k = floats(meta["geom"])
    rmin, rmax = float(meta["rmin"]), float(meta["rmax"])
    mode = meta["mode"]
    t = c["t"]
    fig = plt.figure(figsize=(14, 8), layout="constrained")
    gs = fig.add_gridspec(2, 2, width_ratios=[1.35, 1])
    ax = fig.add_subplot(gs[:, 0])
    axz = fig.add_subplot(gs[0, 1])
    ayz = fig.add_subplot(gs[1, 1])

    # vung lam viec
    th = np.linspace(0, 2 * math.pi, 361)
    for r, ls in ((rmax, "--"), (rmin, ":")):
        ax.plot(r * np.cos(th), r * np.sin(th), ls, color="gray", lw=0.8)
    ax.text(0, rmax + 8, f"r_max = {rmax:g} mm", ha="center", fontsize=8, color="gray")

    # tay tai nhieu thoi diem
    idx = np.unique(np.linspace(0, len(t) - 1, nsnap).astype(int))
    cmap = plt.get_cmap("viridis")
    for j, i in enumerate(idx):
        col = cmap(j / max(1, len(idx) - 1))
        q1 = math.radians(c["q1"][i])
        ex, ey = l1 * math.cos(q1), l1 * math.sin(q1)
        ax.plot([0, ex, c["x"][i]], [0, ey, c["y"][i]], "-o", color=col, lw=2,
                ms=4, alpha=0.75)
        ax.annotate(f"t={t[i]:.1f}s", (c["x"][i], c["y"][i]), fontsize=7,
                    xytext=(4, 4), textcoords="offset points", color=col)
    ax.plot(0, 0, "ks", ms=8)

    # quy dao
    ax.plot(c["x"], c["y"], "-", color="crimson", lw=1.6, label="Quỹ đạo đầu công tác")
    axz.plot(c["x"], c["z"], "-", color="crimson", lw=1.6)
    ayz.plot(c["y"], c["z"], "-", color="crimson", lw=1.6)

    # diem moc
    if mode == "seq":
        pts = [points[i] for i in sorted(points)]
        names = ["Home"] + [f"P{i}" for i in range(1, len(pts))]
    else:
        pts = [floats(meta["P0"]), floats(meta["Pf"])]
        names = ["P0", "Pf"]
    for p, nm in zip(pts, names):
        for a, (u, v) in ((ax, (0, 1)), (axz, (0, 2)), (ayz, (1, 2))):
            a.plot(p[u], p[v], "b*", ms=12, zorder=5)
        ax.annotate(nm, (p[0], p[1]), fontsize=10, color="blue", fontweight="bold",
                    xytext=(6, -12), textcoords="offset points")
    ax.margins(0.12)
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("x (mm)")
    ax.set_ylabel("y (mm)")
    ax.set_title("Nhìn từ trên xuống (XY) - cánh tay theo thời gian")
    ax.grid(alpha=0.3)
    ax.legend(loc="lower left", fontsize=8)
    axz.set_xlabel("x (mm)")
    axz.set_ylabel("z (mm)")
    axz.set_title("Nhìn bên (XZ)")
    axz.grid(alpha=0.3)
    ayz.set_xlabel("y (mm)")
    ayz.set_ylabel("z (mm)")
    ayz.set_title("Nhìn bên (YZ)")
    ayz.grid(alpha=0.3)
    sm = plt.cm.ScalarMappable(cmap=cmap, norm=plt.Normalize(t[0], t[-1]))
    fig.colorbar(sm, ax=ax, fraction=0.04, pad=0.02, label="thời gian (s)")
    fig.suptitle("Mô tả chuyển động robot SCARA", fontsize=14)
    path = os.path.join(out, "1_motion.png")
    fig.savefig(path, dpi=130)
    plt.close(fig)
    return path


def plot_joints(meta, c, out):
    t, mode = c["t"], meta["mode"]
    lim = floats(meta["limits"])
    names = ["q1 (độ)", "q2 (độ)", "q3 (mm)", "q4 (độ)"]
    vnames = ["dq1 (độ/s)", "dq2 (độ/s)", "dq3 (mm/s)", "dq4 (độ/s)"]
    fig, axes = plt.subplots(4, 2, figsize=(14, 9), sharex=True)
    for i in range(4):
        a, b = axes[i]
        shade_stages(a, t, c["seg"], c["stage"], mode)
        shade_stages(b, t, c["seg"], c["stage"], mode)
        a.plot(t, c[f"q{i + 1}"], color="tab:blue", lw=1.6)
        a.axhline(lim[2 * i], color="red", ls="--", lw=0.8)
        a.axhline(lim[2 * i + 1], color="red", ls="--", lw=0.8)
        b.plot(t, c[f"dq{i + 1}"], color="tab:orange", lw=1.6)
        b.axhline(0, color="gray", lw=0.6)
        a.set_ylabel(names[i])
        b.set_ylabel(vnames[i])
        a.grid(alpha=0.3)
        b.grid(alpha=0.3)
    axes[3][0].set_xlabel("t (s)")
    axes[3][1].set_xlabel("t (s)")
    axes[0][0].set_title("Vị trí khớp (đường đỏ đứt = giới hạn)")
    axes[0][1].set_title("Vận tốc khớp")
    if mode == "seq":
        stage_legend(axes[0][1])
    fig.suptitle("Quỹ đạo trong không gian khớp", fontsize=14)
    fig.tight_layout()
    path = os.path.join(out, "2_joints.png")
    fig.savefig(path, dpi=130)
    plt.close(fig)
    return path


def plot_cart(meta, c, out):
    t, mode = c["t"], meta["mode"]
    pn = ["x (mm)", "y (mm)", "z (mm)", "phi (độ)"]
    vn = ["vx (mm/s)", "vy (mm/s)", "vz (mm/s)", "vphi (độ/s)"]
    keys = ["x", "y", "z", "phi"]
    vkeys = ["vx", "vy", "vz", "vphi"]
    fig, axes = plt.subplots(4, 2, figsize=(14, 9), sharex=True)
    for i in range(4):
        a, b = axes[i]
        shade_stages(a, t, c["seg"], c["stage"], mode)
        shade_stages(b, t, c["seg"], c["stage"], mode)
        a.plot(t, c[keys[i]], color="crimson", lw=1.6)
        b.plot(t, c[vkeys[i]], color="tab:green", lw=1.6)
        b.axhline(0, color="gray", lw=0.6)
        a.set_ylabel(pn[i])
        b.set_ylabel(vn[i])
        a.grid(alpha=0.3)
        b.grid(alpha=0.3)
    axes[3][0].set_xlabel("t (s)")
    axes[3][1].set_xlabel("t (s)")
    axes[0][0].set_title("Vị trí đầu công tác")
    axes[0][1].set_title("Vận tốc đầu công tác")
    if mode == "seq":
        stage_legend(axes[0][1])
    fig.suptitle("Quỹ đạo trong không gian Descartes", fontsize=14)
    fig.tight_layout()
    path = os.path.join(out, "3_cartesian.png")
    fig.savefig(path, dpi=130)
    plt.close(fig)
    return path


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv")
    ap.add_argument("--out", default=".")
    ap.add_argument("--show", action="store_true", help="mo cua so xem anh")
    ap.add_argument("--snapshots", type=int, default=10, help="so hinh canh tay")
    args = ap.parse_args()

    global plt
    if not args.show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt  # noqa

    meta, points, c = load(args.csv)
    os.makedirs(args.out, exist_ok=True)
    paths = [plot_motion(meta, points, c, args.out, max(2, args.snapshots)),
             plot_joints(meta, c, args.out),
             plot_cart(meta, c, args.out)]
    for p in paths:
        print("Da ve:", p)
    if args.show:
        plt.show()
    return 0


if __name__ == "__main__":
    sys.exit(main())
