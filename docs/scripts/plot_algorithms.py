#!/usr/bin/env python3
"""Draw the figures of the book from the same code that prints their numbers.

Run from the repo root (needs numpy and matplotlib):
    python3 docs/scripts/plot_algorithms.py [output folder]
"""
import math
import sys
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.colors import LinearSegmentedColormap  # noqa: E402
from matplotlib.patches import Circle, Ellipse  # noqa: E402

sys.path.insert(0, str(Path(__file__).parent))
import advanced_algorithms as aa  # noqa: E402
import basic_algorithms as ba  # noqa: E402
import intermediate_algorithms as ia  # noqa: E402

INK, SOFT, GRID, AXIS, WALL = "#191919", "#666666", "#e7e7e7", "#c2c2c2", "#4a4a4a"
BLUE, ORANGE, AQUA, YELLOW = "#257de0", "#f47230", "#00b894", "#f2a600"
plt.rcParams.update({"svg.fonttype": "path", "font.family": ["Roboto", "DejaVu Sans"], "font.size": 9, "text.color": INK,
                     "axes.edgecolor": AXIS, "axes.labelcolor": SOFT, "xtick.color": SOFT, "ytick.color": SOFT, "axes.linewidth": 0.8,
                     "axes.spines.top": False, "axes.spines.right": False, "axes.titlesize": 9.5, "axes.titlelocation": "left",
                     "lines.linewidth": 1.8, "lines.solid_capstyle": "round", "legend.frameon": False, "legend.fontsize": 8.5,
                     "savefig.facecolor": "white", "svg.hashsalt": "masterbook"})
OUT = Path(sys.argv[1] if len(sys.argv) > 1 else "site_src/docs/images")


def save(fig, name):
    OUT.mkdir(parents=True, exist_ok=True)
    fig.savefig(OUT / f"{name}.svg", bbox_inches="tight", metadata={"Date": None})
    plt.close(fig)


def chart(ax, title, x, y):
    ax.set_title(title)
    ax.set_xlabel(x)
    ax.set_ylabel(y)
    ax.grid(axis="y", color=GRID, lw=0.7)
    ax.set_axisbelow(True)


def plan(ax, title, blocked=None, size=None):
    """A map seen from above, without axes."""
    ax.set_title(title)
    ax.set_aspect("equal")
    ax.axis("off")
    if blocked is not None:
        ax.imshow(np.where(blocked, 1.0, np.nan), cmap=LinearSegmentedColormap.from_list("w", [WALL, WALL]), origin="lower",
                  interpolation="nearest")


def ends(ax, start, goal):
    ax.plot(*start, "o", color=INK, ms=7, mec="white", mew=1.5, zorder=5)
    ax.plot(*goal, "*", color=INK, ms=13, mec="white", mew=1, zorder=5)


def fig_filter():
    t, true, x, _ = ba.noisy_speed(3)
    fig, ax = plt.subplots(figsize=(7.2, 2.9))
    chart(ax, "Tốc độ bánh đo được: nhiễu 0.3 rad/s và 2 % gai nhọn", "thời gian (s)", "tốc độ (rad/s)")
    ax.plot(t, x, ".", color="#a9a9a9", ms=3.5, label="mẫu thô")
    ax.plot(t, ba.ema(x, 0.2), color=ORANGE, label="chỉ EMA, α = 0.2")
    ax.plot(t, ba.ema(ba.median(x, 5), 1 / 3), color=BLUE, label="trung vị 5 mẫu rồi EMA")
    ax.set_ylim(-3, 10)
    ax.set_xlim(0, 5)
    ax.legend(loc="lower right", ncols=3)
    save(fig, "filter")


def fig_bug():
    b, start, goal = ba.bug_world(), (20, 4), (22, 55)
    fig, ax = plt.subplots(figsize=(6.2, 4.1))
    plan(ax, "Bug2 bám tường tay phải (99 bước) so với đường ngắn nhất (79 bước)", b)
    line = np.array(ba.m_line(start, goal))
    ax.plot(line[:, 1], line[:, 0], color=AXIS, lw=1.2, ls=(0, (4, 3)), label="đường m")
    best = np.array(ba.descend(ba.wavefront(b, goal), start))
    ax.plot(best[:, 1], best[:, 0], color=ORANGE, label="wavefront, biết cả bản đồ")
    path = np.array(ba.bug2(b, start, goal, False)[0])
    ax.plot(path[:, 1], path[:, 0], color=BLUE, label="Bug2, chỉ biết chỗ đang chạm")
    ends(ax, start[::-1], goal[::-1])
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, 0.0), ncols=3)
    save(fig, "bug2")


def posts(ax, centres, radius):
    for c in centres:
        ax.add_patch(Circle(c, radius, fc=WALL, ec="none"))


def fig_local():
    seed = next(s for s in range(100) if ba.drive_apf(*ba.post_field(np.random.default_rng(s)))[0] == "stuck")
    start, goal, centres, radius = ba.post_field(np.random.default_rng(seed))
    fig, axes = plt.subplots(1, 2, figsize=(7.4, 2.9))
    for ax, name, (end, path), color in ((axes[0], "Trường thế: đứng lại ở điểm cân bằng", ba.drive_apf(start, goal, centres, radius), ORANGE),
                                         (axes[1], "VFH+: chọn khe rồi đi qua", ba.drive_vfh(start, goal, centres, radius), BLUE)):
        plan(ax, name)
        posts(ax, centres, radius)
        ax.plot(path[:, 0], path[:, 1], color=color)
        if end != "arrived":
            ax.add_patch(Circle(path[-1], 0.18, fc="none", ec=color, lw=1.5))
        ends(ax, start, goal)
        ax.set_xlim(0, 6)
        ax.set_ylim(0, 4)
    save(fig, "local")


def fig_eso():
    fig, axes = plt.subplots(1, 2, figsize=(7.4, 2.7))
    t = np.arange(2000) / 1000
    chart(axes[0], "Tốc độ bánh khi có tải từ giây thứ 1", "thời gian (s)", "rad/s")
    axes[0].plot(t, ia.run_eso(use_f=False)[:, 0], color=ORANGE, label="không ước lượng nhiễu")
    axes[0].plot(t, ia.run_eso()[:, 0], color=BLUE, label="ESO 60 rad/s")
    axes[0].set_ylim(0, 5)
    axes[0].legend(loc="lower right")
    chart(axes[1], "Nhiễu tổng f mà ESO nhìn thấy", "thời gian (s)", "rad/s²")
    axes[1].plot(t, ia.run_eso()[:, 2], color=BLUE)
    axes[1].axhline(-0.1 * ia.GAIN / ia.TAU, xmin=0.5, color=SOFT, lw=1, ls=(0, (4, 3)))
    axes[1].text(1.05, -22.5, "giá trị thật −19.2", color=SOFT, fontsize=8.5)
    axes[1].set_ylim(-26, 6)
    fig.tight_layout()
    save(fig, "eso")


def fig_smith():
    kp, ki = 0.065, 0.8125
    t = np.arange(3000) / 1000
    fig, ax = plt.subplots(figsize=(7.2, 2.9))
    chart(ax, "Đáp ứng bước 4 rad/s qua đường truyền trễ 0.2 s", "thời gian (s)", "tốc độ (rad/s)")
    ax.plot(t, ia.run_pi(kp, ki, ia.Lag(dead=0.2), seconds=3), color=ORANGE, label="PI nhanh, bỏ qua trễ")
    ax.plot(t, ia.run_pi(*ia.simc(dead=0.2), ia.Lag(dead=0.2), seconds=3), color=AQUA, label="PI chậm (SIMC)")
    ax.plot(t, ia.run_smith(kp, ki, 0.2), color=BLUE, label="Smith + PI nhanh")
    ax.set_ylim(-14, 16)
    ax.set_xlim(0, 3)
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.2), ncols=3)
    save(fig, "smith")


def fig_lines():
    p, _, lines, circles = ia.scan_features()
    fig, ax = plt.subplots(figsize=(6.2, 4.3))
    plan(ax, "Một vòng quét: 6 đoạn thẳng, 6 góc, 1 cột tròn")
    ax.plot(p[:, 0], p[:, 1], ".", color="#a9a9a9", ms=3.5, label="điểm LiDAR")
    for k, (n, rho, _, a, b) in enumerate(lines):
        q = np.array([v - (v @ n - rho) * n for v in (a, b)])
        ax.plot(q[:, 0], q[:, 1], color=BLUE, label="đoạn thẳng" if k == 0 else None)
    found = np.array([min((ia.corner(l1, l2) for i, l1 in enumerate(lines) for l2 in lines[:i] if abs(l1[0] @ l2[0]) < 0.5),
                          key=lambda c: np.linalg.norm(c - v)) for v in ia.ROOM])
    ax.plot(found[:, 0], found[:, 1], "s", color=ORANGE, ms=8, mec="white", mew=1.5, label="góc = giao hai đường")
    ax.add_patch(Circle(circles[0][0], circles[0][1], fc="none", ec=AQUA, lw=2, label="cột tròn"))
    ax.plot(0, 0, "o", color=INK, ms=8, mec="white", mew=1.5)
    ax.annotate("robot", (0, 0), (0.12, 0.12), fontsize=8.5)
    ax.annotate("góc bị cột che,\nvẫn tìm được", found[1], (1.75, -1.2), fontsize=8.5, color=SOFT)
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, 0.0), ncols=4)
    save(fig, "lines")


def fig_cover():
    b, start = ia.rooms(), (5, 5)
    stand = ia.swell(b, 2)
    path = np.array(ia.cover(stand, start, 5))
    walk = np.array(ia.bounce(stand, start, int(1.4 * len(path)), np.random.default_rng(0)))
    total = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(walk, axis=0), axis=1))])
    walk = walk[total <= len(path) - 1]
    fig, axes = plt.subplots(1, 2, figsize=(7.4, 3.2))
    for ax, name, q, color in ((axes[0], "Boustrophedon: phủ 100 %", path, BLUE), (axes[1], "Nảy ngẫu nhiên, cùng quãng đường", walk, ORANGE)):
        seen = ia.painted([tuple(c) for c in q], b.shape, 5) > 0
        plan(ax, name if color == BLUE else f"{name}: phủ {100 * seen[~b].mean():.0f} %")
        ax.imshow(np.where(seen & ~b, 1.0, np.nan), cmap=LinearSegmentedColormap.from_list("c", ["#dfecfb" if color == BLUE else "#fde5d9"] * 2),
                  origin="lower")
        plan(ax, ax.get_title(loc="left"), b)
        ax.plot(q[:, 1], q[:, 0], color=color, lw=1)
        ax.plot(start[1], start[0], "o", color=INK, ms=7, mec="white", mew=1.5)
    fig.tight_layout()
    save(fig, "cover")


def fig_frontier():
    b, start = ia.office(), (29, 5)
    fig, axes = plt.subplots(1, 2, figsize=(7.4, 2.7))
    cmap = LinearSegmentedColormap.from_list("k", ["#d9d9d9", "#ffffff", WALL])
    for ax, legs in ((axes[0], 14), (axes[1], 400)):
        known, path, log = ia.explore(b, start, "nearest", limit=legs)
        plan(ax, f"Sau {0.05 * log[-1][0]:.1f} m: thấy {100 * log[-1][1]:.0f} % sàn")
        ax.imshow(known, cmap=cmap, origin="lower", vmin=-1, vmax=1, interpolation="nearest")
        path = np.array(path)
        ax.plot(path[:, 1], path[:, 0], color=BLUE, lw=1.6, label="đường đã đi")
        groups = [g for g in ia.frontiers(known) if len(g) >= 3]
        for k, g in enumerate(groups):
            ax.plot(*np.array(g).T[::-1], "s", color=ORANGE, ms=2.2, label="biên giới" if k == 0 else None)
        ax.plot(path[-1, 1], path[-1, 0], "o", color=INK, ms=7, mec="white", mew=1.5)
    axes[0].legend(loc="upper center", bbox_to_anchor=(0.5, 0.02), ncols=2, markerscale=2)
    fig.tight_layout()
    save(fig, "frontier")


def fig_tsdf():
    rng = np.random.default_rng(0)
    f = aa.Tsdf((-2.4, -1.9), (3.4, 2.4), 0.05, 0.15)
    a = np.linspace(-math.pi, math.pi, 720, endpoint=False)
    for _ in range(16):
        o = rng.uniform((-1.0, -0.8), (1.0, 0.6))
        f.integrate(o, aa.cast(o, a) + rng.normal(0, 0.02, 720))
    fig, ax = plt.subplots(figsize=(5.8, 3.9))
    plan(ax, "TSDF sau 16 vòng quét: tường là chỗ hàm đổi dấu")
    cmap = LinearSegmentedColormap.from_list("d", [ORANGE, "#efefef", BLUE])
    im = ax.imshow(np.where(f.W > 0, f.D, np.nan), cmap=cmap, origin="lower", vmin=-1, vmax=1, extent=(-2.425, 3.425, -1.925, 2.425))
    s = f.surface()
    ax.plot(s[:, 0], s[:, 1], ".", color=INK, ms=2.2)
    bar = fig.colorbar(im, ax=ax, shrink=0.75, ticks=[-1, 0, 1])
    bar.outline.set_visible(False)
    bar.ax.set_yticklabels(["−15 cm\n(sau tường)", "0", "≥ 15 cm\n(trống)"])
    save(fig, "tsdf")


def fig_orca():
    fig, axes = plt.subplots(1, 2, figsize=(7.2, 3.7))
    for ax, tilt, name in ((axes[0], 0, "Ai cũng nhắm thẳng đích: kẹt"), (axes[1], 10, "Lệch phải 10°: qua hết sau 10.9 s")):
        log, _ = aa.crossing(10, tilt=math.radians(tilt))
        plan(ax, name)
        for k in range(10):
            ax.plot(log[:, k, 0], log[:, k, 1], color=BLUE, lw=1.3, alpha=0.85)
            ax.add_patch(Circle(log[0, k], 0.2, fc="none", ec=AXIS, lw=1))
            ax.add_patch(Circle(log[-1, k], 0.2, fc=ORANGE, ec="white", lw=1, zorder=4))
        ax.set_xlim(-2.9, 2.9)
        ax.set_ylim(-2.9, 2.9)
    save(fig, "orca")


def fig_ilqr():
    task, x0 = aa.parking_task()
    fig, ax = plt.subplots(figsize=(6.6, 3.5))
    plan(ax, "Cùng bài toán, hai cực tiểu địa phương")
    for c in task.posts:
        ax.add_patch(Circle(c, task.clear, fc="#efefef", ec=AXIS, lw=1))
        ax.plot(*c, "o", color=WALL, ms=6)
    guess, _ = aa.gradient_descent(task, x0, aa.first_guess(task), 2000)
    for U0, color, name in ((aa.first_guess(task), BLUE, "đoán ban đầu: đi thẳng, chi phí 0.323"),
                            (guess, ORANGE, "đoán từ gradient descent, chi phí 0.236")):
        X = aa.ilqr(task, x0, U0)[0]
        ax.plot(X[:, 0], X[:, 1], color=color, label=name)
    ends(ax, (0, 0), task.goal[:2])
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, 0.0), ncols=2)
    save(fig, "ilqr")


def fig_wave():
    """Joint 1 of wave.py: what joint_trajectory_controller makes of the same points without and with speeds."""
    times, angles = np.array([0, 2, 3, 4, 5, 6, 8.0]), np.array([0, 0, 0.8, -0.8, 0.8, -0.8, 0])
    speeds = np.zeros(7)
    speeds[2:-1] = (angles[3:] - angles[1:-2]) / (times[3:] - times[1:-2])        # as with_speeds(): at rest at the first point and the last
    t = np.arange(0, 8, 0.01)
    k = np.clip(np.searchsorted(times, t, "right") - 1, 0, 5)
    h, s = np.diff(times)[k], (t - times[k]) / np.diff(times)[k]
    a, b, va, vb = angles[k], angles[k + 1], speeds[k] * h, speeds[k + 1] * h
    line = a + (b - a) * s
    cubic = a + va * s + (3 * (b - a) - 2 * va - vb) * s**2 + (2 * (a - b) + va + vb) * s**3
    fig, axes = plt.subplots(1, 2, figsize=(7.4, 2.5))
    for ax, title, unit in zip(axes, ("Góc khớp 1", "Tốc độ khớp 1"), ("rad", "rad/s")):
        chart(ax, title, "giây", unit)
    for q, colour, label in ((line, ORANGE, "chỉ gửi góc"), (cubic, BLUE, "gửi góc và tốc độ")):
        axes[0].plot(t, q, color=colour, label=label)
        axes[1].plot(t, np.gradient(q, t), color=colour)
    axes[0].plot(times, angles, "o", color=INK, ms=4, zorder=5)
    fig.legend(*axes[0].get_legend_handles_labels(), loc="upper center", bbox_to_anchor=(0.5, 0.0), ncol=2)
    print(f"wave: {np.abs(cubic).max():.3f} rad, {np.abs(np.gradient(cubic, t)).max():.2f} rad/s")
    save(fig, "wave")


def fig_slam():
    full = aa.slam_run(0)[0]
    lap = len(full) // 2
    fig, axes = plt.subplots(1, 2, figsize=(7.4, 3.6), width_ratios=(1, 1.1))
    d = 32 * np.arange(len(full)) / lap
    chart(axes[0], "Độ lệch chuẩn của mốc tệ nhất", "quãng đường gần đúng (m)", "cm")
    axes[0].plot(d, 100 * full[:, 4], color=BLUE)
    axes[0].set_ylim(0)
    axes[0].axvline(32, color=SOFT, lw=1, ls=(0, (4, 3)))
    axes[0].text(33, 1, "hết vòng 1", color=SOFT, fontsize=8.5)
    _, f, marks = aa.slam_run(0)
    ax = axes[1]
    plan(ax, "Bản đồ mốc sau hai vòng (elip 3σ)")
    for m, k in f.slot.items():
        w, V = np.linalg.eigh(f.P[k:k + 2, k:k + 2])
        ax.add_patch(Ellipse(f.x[k:k + 2], 6 * math.sqrt(w[1]), 6 * math.sqrt(w[0]), angle=math.degrees(math.atan2(V[1, 1], V[0, 1])),
                             fc="#b6d5f8", ec=BLUE, lw=1.2, label="ước lượng" if m == 0 else None))
    ax.plot(marks[:, 0], marks[:, 1], "o", color=ORANGE, ms=2.6, label="vị trí thật")
    ax.plot([0, 8, 8, 0, 0], [0, 0, 8, 8, 0], color=AXIS, lw=1)
    ax.legend(loc="center")
    fig.tight_layout()
    save(fig, "slam")


if __name__ == "__main__":
    for draw in (fig_filter, fig_bug, fig_local, fig_eso, fig_smith, fig_lines, fig_cover, fig_frontier, fig_tsdf, fig_orca, fig_ilqr, fig_slam, fig_wave):
        draw()
    print(f"figures written to {OUT}")
