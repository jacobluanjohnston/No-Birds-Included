"""Draws the figures for docs/kalman_filter.md in the style of the project blueprint.

Run from the repo root:

    python docs/figures/kalman_figures.py
"""
import os
import sys

sys.path.insert(0, os.getcwd())

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.offsetbox import AnnotationBbox, DrawingArea
from matplotlib.patches import Circle, Ellipse, FancyBboxPatch, Rectangle

OUT = "docs/figures"

# Blueprint colours. Prediction is cyan, detection is white, the updated track is amber.
SHEET, INK, MUTED, LINE = "#071829", "#e8f0f7", "#a5b8cb", "#36597b"
AMBER, CYAN = "#ffb357", "#7ad6e3"
GRID = (122 / 255, 214 / 255, 227 / 255, 0.08)
DASH = (0, (4, 3))

plt.rcParams.update({
    "font.family": ["Consolas", "DejaVu Sans Mono"], "font.size": 10,
    "text.color": INK, "axes.labelcolor": MUTED, "xtick.color": MUTED, "ytick.color": MUTED,
    "axes.edgecolor": LINE, "axes.spines.top": False, "axes.spines.right": False,
    "axes.linewidth": 1.1,
})


def sheet(w, h, tag, name, view):
    """A navy drawing sheet with a fine grid, a border, a tag box and a title."""
    fig = plt.figure(figsize=(w, h), facecolor=SHEET)
    bg = fig.add_axes([0, 0, 1, 1])
    bg.set_xlim(0, w); bg.set_ylim(0, h); bg.axis("off")
    bg.vlines(np.arange(0, w, 0.16), 0, h, color=GRID, lw=0.6)
    bg.hlines(np.arange(0, h, 0.16), 0, w, color=GRID, lw=0.6)
    bg.add_patch(Rectangle((0.03, 0.03), w - 0.06, h - 0.06, fill=False, ec=LINE, lw=1.2))
    bg.add_patch(Rectangle((0.2, h - 0.5), 0.52, 0.26, fill=False, ec=CYAN, lw=1))
    bg.text(0.46, h - 0.375, tag, color=CYAN, ha="center", va="center", fontsize=9.5)
    bg.text(0.84, h - 0.375, name, color=INK, ha="left", va="center", fontsize=12, fontweight="bold")
    bg.text(w - 0.2, h - 0.375, view, color=MUTED, ha="right", va="center", fontsize=8.5)
    return fig


def panel(fig, rect):
    return fig.add_axes(rect, facecolor="none")


def save(fig, name):
    fig.savefig(f"{OUT}/{name}", dpi=130, facecolor=SHEET)
    plt.close(fig)


def drone(ax, x, y, color, s=13, dashed=False, zorder=6):
    """A four-rotor drone seen from above, drawn at a fixed size in points."""
    da = DrawingArea(0, 0, 0, 0, clip=False)
    ls = (0, (2.5, 2)) if dashed else "-"
    for dx, dy in [(-1, -1), (1, -1), (-1, 1), (1, 1)]:
        ax_, ay_ = dx * s * 0.74, dy * s * 0.64
        da.add_artist(Line2D([0, ax_], [0, ay_], color=color, lw=1.5, ls=ls))
        da.add_artist(Circle((ax_, ay_), s * 0.44, fill=False, ec=color, lw=0.9, ls=(0, (2, 1.6))))
        da.add_artist(Circle((ax_, ay_), s * 0.1, fc=color, ec=color))
    da.add_artist(FancyBboxPatch((-s * 0.24, -s * 0.33), s * 0.48, s * 0.66,
                                 boxstyle=f"round,pad=0,rounding_size={s * 0.12}",
                                 fc=SHEET, ec=color, lw=1.4, ls=ls))
    ax.add_artist(AnnotationBbox(da, (x, y), frameon=False, pad=0, zorder=zorder))


def chip(ax, x, y, text, color, ha="center"):
    ax.text(x, y, text, color=INK, ha=ha, va="center", fontsize=9.5, transform=ax.transAxes,
            bbox=dict(boxstyle="round,pad=0.45", fc=SHEET, ec=color, lw=1.1))


def bell(x, mean, var):
    return np.exp(-(x - mean) ** 2 / (2 * var)) / np.sqrt(2 * np.pi * var)


# One coordinate of the notebook's filter: constant velocity, q = 0.01, sensor variance 1.
Q_NUDGE, R = 0.01, 1.0
F = np.array([[1.0, 1.0], [0.0, 1.0]])
Q = Q_NUDGE * np.array([[1 / 3, 1 / 2], [1 / 2, 1.0]])
H = np.array([[1.0, 0.0]])


def predict(x, P):
    return F @ x, F @ P @ F.T + Q


def update(x, P, z):
    K = P @ H.T / (H @ P @ H.T + R)
    return x + K[:, 0] * (z - x[0]), (np.eye(2) - K @ H) @ P, K[:, 0]


# ---------------------------------------------------------------- Fig. 1: one tracked target
def fig_track():
    import sim
    from stonesoup.types.detection import TrueDetection

    truths = sim.make_truths(0.01)
    scans = sim.make_detections(truths)
    path = truths[0]
    tx = [float(s.state_vector[0]) for s in path]
    ty = [float(s.state_vector[2]) for s in path]
    zs = []
    for _, dets in scans:
        z = None
        for d in dets:
            if isinstance(d, TrueDetection) and d.groundtruth_path is path:
                z = (float(d.state_vector[0]), float(d.state_vector[1]))
        zs.append(z)
    first = next(i for i, z in enumerate(zs) if z is not None)
    xs, ys = np.array([zs[first][0], 0.0]), np.array([zs[first][1], 0.0])
    P = np.diag([R, 1.0])
    est, missed = [(first, xs[0], ys[0], P[0, 0])], []
    for k in range(first + 1, len(zs)):
        xs, P1 = predict(xs, P)
        ys, _ = predict(ys, P)
        P = P1
        if zs[k] is None:
            missed.append(k)
        else:
            xs, P2, _ = update(xs, P, zs[k][0])
            ys, _, _ = update(ys, P, zs[k][1])
            P = P2
        est.append((k, xs[0], ys[0], P[0, 0]))

    fig = sheet(9, 6.6, "K-1", "ONE TARGET, TRACKED", "PLAN VIEW · SIMULATED WITH sim.py")
    ax = panel(fig, [0.08, 0.1, 0.86, 0.76])
    ax.set_aspect("equal")
    ax.plot(tx, ty, color=MUTED, lw=1, ls=DASH, zorder=2)
    for k, ex, ey, var in est:
        if k % 4 == 0 or k in missed:
            ax.add_patch(Circle((ex, ey), 2 * np.sqrt(var), fill=False, ec=CYAN, lw=0.9, alpha=0.75, zorder=3))
    ax.plot([e[1] for e in est], [e[2] for e in est], color=AMBER, lw=2.5, zorder=4,
            solid_joinstyle="round", solid_capstyle="round")
    for z in zs:
        if z is not None:
            ax.plot(*z, "o", color=INK, ms=4.5, zorder=5)
    for k, ex, ey, _ in est:
        if k in missed:
            ax.plot(ex, ey, "o", mfc="none", mec=MUTED, ms=11, mew=1, ls="none", zorder=5)
    drone(ax, tx[-1], ty[-1], INK, s=15)
    ax.set_xlabel("POSITION X"); ax.set_ylabel("POSITION Y")
    ax.set_xlim(-19, 33); ax.set_ylim(-4.5, max(ty) + 3.5)
    info = dict(first=first, missed=missed, n_det=sum(z is not None for z in zs), est=est, zs=zs, tx=tx, ty=ty)
    return fig, ax, info


# ---------------------------------------------------------------- Fig. 2: the update on one axis
def fig_blend():
    P, Rz, xp, z = 4.0, 1.0, 10.0, 12.0
    K = P / (P + Rz); xn = xp + K * (z - xp); Pn = (1 - K) * P
    fig = sheet(9, 5.6, "K-2", "THE UPDATE STEP", "ONE AXIS · EXAMPLE OF SECTION 4.3")
    ax = panel(fig, [0.05, 0.1, 0.9, 0.7])
    x = np.linspace(3, 17, 600)
    for mean, var, col, ls in [(xp, P, CYAN, DASH), (z, Rz, INK, "-"), (xn, Pn, AMBER, "-")]:
        y = bell(x, mean, var)
        ax.plot(x, y, color=col, lw=2, ls=ls, zorder=3)
        ax.fill_between(x, y, color=col, alpha=0.08, lw=0)
        ax.plot([mean, mean], [-0.19 if col == INK else -0.1, bell(mean, mean, var)], color=col, lw=0.9, ls=(0, (1, 2)), zorder=2)
    ax.axhline(0, color=LINE, lw=1)
    drone(ax, xp, -0.1, CYAN, s=13, dashed=True)
    drone(ax, xn, -0.1, AMBER, s=13)
    ax.plot(z, -0.19, "o", color=INK, ms=6, zorder=7)
    ax.plot(z, -0.19, "o", mfc="none", mec=INK, ms=13, mew=1, zorder=7)
    # innovation bracket and the step actually taken
    yb = -0.275
    ax.plot([xp, z], [yb, yb], color=MUTED, lw=1); ax.plot([xp, xp], [yb - 0.012, yb + 0.012], color=MUTED, lw=1)
    ax.plot([z, z], [yb - 0.012, yb + 0.012], color=MUTED, lw=1)
    ax.plot([xp, xn], [yb, yb], color=AMBER, lw=3, solid_capstyle="butt")
    ax.plot(xn, yb, "o", color=AMBER, ms=8, mec=SHEET, mew=1.5, zorder=6)
    ax.text(xp - 0.25, yb, "INNOVATION 12 − 10 = 2", color=MUTED, ha="right", va="center", fontsize=9)
    ax.text(z + 0.25, yb, "GAIN 0.8: MOVE 0.8 OF THE WAY", color=INK, ha="left", va="center", fontsize=9)
    ax.text(6.9, 0.205, "PREDICTION", color=INK, ha="right", fontsize=9.5)
    ax.text(13.35, 0.25, "DETECTION", color=INK, ha="left", fontsize=9.5)
    ax.text(10.45, 0.4, "UPDATED", color=INK, ha="right", fontsize=9.5)
    chip(ax, 0.02, 1.03, "PREDICTION  10  ·  VARIANCE 4", CYAN, ha="left")
    chip(ax, 0.5, 1.03, "UPDATED  11.6  ·  VARIANCE 0.8", AMBER)
    chip(ax, 0.98, 1.03, "DETECTION  12  ·  VARIANCE 1", INK, ha="right")
    ax.set_xlim(3, 17); ax.set_ylim(-0.33, 0.47)
    ax.set_yticks([]); ax.spines["left"].set_visible(False)
    ax.set_xticks(range(4, 17, 2)); ax.set_xlabel("POSITION X")
    return fig


# ---------------------------------------------------------------- Fig. 3: variance as a function of the gain
def fig_gain_curve():
    P, Rz = 4.0, 1.0
    K = np.linspace(0, 1, 400)
    fig = sheet(9, 5.2, "K-3", "CHOOSING THE GAIN", "EQUATION (2) · PREDICTION VARIANCE 4, DETECTION VARIANCE 1")
    ax = panel(fig, [0.09, 0.14, 0.84, 0.7])
    ax.plot(K, (1 - K) ** 2 * P, color=CYAN, lw=2, ls=DASH)
    ax.plot(K, K ** 2 * Rz, color=INK, lw=2)
    ax.plot(K, (1 - K) ** 2 * P + K ** 2 * Rz, color=AMBER, lw=2.8)
    ax.plot([0.66, 0.94], [0.8, 0.8], color=INK, lw=1)
    ax.plot([0.8, 0.8], [0, 0.8], color=AMBER, lw=0.9, ls=(0, (1, 2)))
    ax.plot(0.8, 0.8, "o", color=AMBER, ms=10, mec=SHEET, mew=2, zorder=6)
    ax.annotate("MINIMUM: SLOPE 0\nK = 0.8, VARIANCE 0.8", (0.79, 0.88), (0.63, 1.85), ha="center", color=INK, fontsize=9.5,
                arrowprops=dict(arrowstyle="-", color=MUTED, lw=1))
    ax.text(0.3, 2.62, "TOTAL  (1 − K)² · 4 + K² · 1", color=INK, fontsize=9.5, ha="left")
    ax.text(0.2, 1.75, "FROM THE PREDICTION\n(1 − K)² · 4", color=INK, fontsize=9.5, ha="right", va="top")
    ax.text(0.5, 0.36, "FROM THE DETECTION  K² · 1", color=INK, fontsize=9.5, ha="right")
    ax.plot([0, 1], [4, 1], "o", color=AMBER, ms=6, clip_on=False, zorder=6)
    ax.text(0.015, 4.0, "K = 0: PREDICTION ONLY", color=MUTED, fontsize=9, va="center")
    ax.text(0.985, 1.2, "K = 1: DETECTION ONLY", color=MUTED, fontsize=9, ha="right")
    ax.set_xlim(0, 1); ax.set_ylim(0, 4.3)
    ax.set_xticks([0, 0.25, 0.5, 0.75, 0.8, 1]); ax.set_xticklabels(["0", "0.25", "0.5", "", "0.8", "1"])
    ax.set_xlabel("GAIN K"); ax.set_ylabel("VARIANCE OF THE BLEND")
    return fig


# ---------------------------------------------------------------- Fig. 4: gain and blended variance
def fig_gain():
    Pv = np.linspace(0, 10, 400); Rz = 1.0
    fig = sheet(11, 4.8, "K-4", "GAIN AND UPDATED VARIANCE", "DETECTION VARIANCE FIXED AT 1")
    a = panel(fig, [0.07, 0.15, 0.39, 0.66]); b = panel(fig, [0.56, 0.15, 0.39, 0.66])
    a.plot(Pv, Pv / (Pv + Rz), color=AMBER, lw=2.5)
    a.plot(4, 0.8, "o", color=AMBER, ms=9, mec=SHEET, mew=2, zorder=6)
    a.annotate("EXAMPLE\nVARIANCE 4, GAIN 0.8", (4.1, 0.77), (5.0, 0.42), color=INK, fontsize=9.5,
               arrowprops=dict(arrowstyle="-", color=MUTED, lw=1))
    a.axhline(1, color=LINE, lw=1, ls=DASH)
    a.set_xlim(0, 10); a.set_ylim(0, 1.08)
    a.set_xlabel("VARIANCE OF THE PREDICTION"); a.set_ylabel("KALMAN GAIN")
    a.set_title("LESS SURE PREDICTION, LARGER GAIN", color=MUTED, fontsize=9.5, loc="left", pad=8)
    b.plot(Pv, Pv, color=CYAN, lw=2, ls=DASH)
    b.plot(Pv, np.full_like(Pv, Rz), color=INK, lw=2)
    b.plot(Pv, Pv * Rz / (Pv + Rz), color=AMBER, lw=2.8)
    b.text(2.75, 2.5, "PREDICTION ALONE", color=INK, fontsize=9.5, ha="right")
    b.text(9.85, 1.1, "DETECTION ALONE", color=INK, fontsize=9.5, ha="right")
    b.text(9.85, 0.6, "UPDATED", color=INK, fontsize=9.5, ha="right")
    b.set_xlim(0, 10); b.set_ylim(0, 3)
    b.set_xlabel("VARIANCE OF THE PREDICTION"); b.set_ylabel("VARIANCE")
    b.set_title("THE UPDATE IS BELOW BOTH, EVERYWHERE", color=MUTED, fontsize=9.5, loc="left", pad=8)
    return fig


# ---------------------------------------------------------------- shared 20-scan run
def run_cycle():
    P = np.diag([R, 1.0]); x = np.zeros(2)
    missed = {12, 13}
    ts, vs, rows, Ps = [0.0], [P[0, 0]], [], {}
    for k in range(1, 21):
        x, P = predict(x, P)
        Ps[k] = P.copy()
        ts.append(k); vs.append(P[0, 0])
        if k in missed:
            rows.append((k, P[0, 0], None, None)); continue
        pred = P[0, 0]
        x, P, K = update(x, P, 0.0)
        ts.append(k); vs.append(P[0, 0]); rows.append((k, pred, K[0], P[0, 0]))
    return ts, vs, rows, Ps, missed


# ---------------------------------------------------------------- Fig. 5: position and speed are linked
def fig_covariance(Ps, scan=3, innov=1.0):
    Pm = Ps[scan]
    K = (Pm @ H.T / (H @ Pm @ H.T + R))[:, 0]
    Pp = (np.eye(2) - np.outer(K, H[0])) @ Pm
    shift = K * innov
    fig = sheet(10.4, 5.6, "K-5", "POSITION AND SPEED ARE LINKED", f"ONE AXIS · SCAN {scan} OF FIG. K-6 · 1-SIGMA ELLIPSES")
    ax = panel(fig, [0.08, 0.14, 0.5, 0.7])
    ax.axvspan(innov - np.sqrt(R), innov + np.sqrt(R), color=INK, alpha=0.07, lw=0)
    ax.axvline(innov, color=INK, lw=1.2, ls=(0, (1, 2)))
    for mean, cov, col, ls in [((0, 0), Pm, CYAN, DASH), (tuple(shift), Pp, AMBER, "-")]:
        v, w = np.linalg.eigh(cov)
        ang = np.degrees(np.arctan2(w[1, 1], w[0, 1]))
        ax.add_patch(Ellipse(mean, 2 * np.sqrt(v[1]), 2 * np.sqrt(v[0]), angle=ang, fc=col, ec="none", alpha=0.10, zorder=3))
        ax.add_patch(Ellipse(mean, 2 * np.sqrt(v[1]), 2 * np.sqrt(v[0]), angle=ang, fc="none", ec=col, lw=2, ls=ls, zorder=4))
    ax.plot(0, 0, "o", color=CYAN, ms=6, zorder=6); ax.plot(*shift, "o", color=AMBER, ms=7, zorder=6)
    ax.annotate("", shift, (0, 0), arrowprops=dict(arrowstyle="-|>", color=INK, lw=1.2, shrinkA=4, shrinkB=5), zorder=7)
    ax.axhline(0, color=LINE, lw=0.8, zorder=1); ax.axvline(0, color=LINE, lw=0.8, zorder=1)
    ax.set_xlim(-2.4, 2.4); ax.set_ylim(-1.25, 1.25)
    ax.set_xlabel("ERROR IN POSITION"); ax.set_ylabel("ERROR IN SPEED")
    ax.text(-1.25, -0.98, "PREDICTION", color=INK, fontsize=9.5, ha="center")
    ax.text(innov + 0.06, 1.1, "DETECTION: POSITION ONLY", color=INK, fontsize=9, ha="left")
    ax.text(shift[0] - 0.55, shift[1] + 0.55, "UPDATED", color=INK, fontsize=9.5, ha="left")

    bg = fig.axes[0]

    def matrix(y, title, M, color):
        bg.text(6.5, y + 0.62, title, color=color, fontsize=9.5, fontweight="bold")
        bg.text(7.55, y + 0.33, "POSITION    SPEED", color=MUTED, fontsize=8.5)
        for i, lab in enumerate(["POSITION", "SPEED"]):
            bg.text(6.5, y + 0.05 - i * 0.33, lab, color=MUTED, fontsize=8.5, va="center")
            for j in range(2):
                bg.text(7.95 + j * 1.05, y + 0.05 - i * 0.33, f"{M[i, j]:.2f}", color=INK, fontsize=12,
                        fontweight="bold", ha="center", va="center")
        bg.plot([7.45, 7.38, 7.38, 7.45], [y + 0.22, y + 0.22, y - 0.45, y - 0.45], color=MUTED, lw=1)
        bg.plot([9.5, 9.57, 9.57, 9.5], [y + 0.22, y + 0.22, y - 0.45, y - 0.45], color=MUTED, lw=1)

    matrix(3.75, "COVARIANCE BEFORE THE UPDATE", Pm, CYAN)
    matrix(2.15, "COVARIANCE AFTER THE UPDATE", Pp, AMBER)
    bg.text(6.5, 1.0, f"GAIN: POSITION {K[0]:.2f}, SPEED {K[1]:.2f}", color=INK, fontsize=9.5)
    bg.text(6.5, 0.72, "ONE DETECTION CORRECTS BOTH", color=MUTED, fontsize=9)
    return fig, Pm, Pp, K


# ---------------------------------------------------------------- Fig. 6: twenty scans
def fig_cycle(ts, vs, rows, missed):
    fig = sheet(9.6, 6.6, "K-6", "PREDICT, UPDATE, REPEAT", "ONE AXIS · q = 0.01, R = 1 · SCANS 12 AND 13 MISSED")
    ax = panel(fig, [0.09, 0.44, 0.8, 0.42]); gx = panel(fig, [0.09, 0.1, 0.8, 0.23])
    ax.axhline(R, color=INK, lw=1.6)
    ax.text(20.9, R, "ONE DETECTION\nALONE", color=INK, fontsize=9, va="center")
    ax.plot(ts, vs, color=AMBER, lw=2.2)
    ax.text(20.9, 0.46, "TRACK", color=INK, fontsize=9, va="center")
    ax.annotate("SPEED STILL UNKNOWN:\nEACH PREDICTION IS A BIG JUMP", (1.05, 2.0), (2.7, 1.84), color=INK, fontsize=9,
                arrowprops=dict(arrowstyle="-", color=MUTED, lw=1))
    ax.annotate("TWO MISSED SCANS:\nTHE TRACK COASTS", (12.6, 0.75), (10.6, 1.48), color=INK, fontsize=9,
                arrowprops=dict(arrowstyle="-", color=MUTED, lw=1))
    ax.set_xlim(0, 20.6); ax.set_ylim(0, 2.25); ax.set_xticks(range(0, 21, 2)); ax.set_xticklabels([])
    ax.set_ylabel("VARIANCE OF POSITION")
    for k, _, K, _ in rows:
        if K is None:
            gx.bar(k, 0.72, width=0.62, fc="none", ec=MUTED, lw=1, ls=(0, (3, 2)))
            gx.text(k, 0.18, "MISS", color=MUTED, fontsize=7.5, ha="center", va="center", rotation=90)
        else:
            gx.bar(k, K, width=0.62, fc=AMBER, ec=AMBER, alpha=0.9)
    steady = rows[-1][2]
    gx.axhline(steady, color=INK, lw=1, ls=DASH)
    gx.text(20.9, steady, f"SETTLES\nAT {steady:.2f}", color=INK, fontsize=9, va="center")
    gx.set_xlim(0, 20.6); gx.set_ylim(0, 0.78); gx.set_xticks(range(0, 21, 2)); gx.set_yticks([0, 0.25, 0.5, 0.75])
    gx.set_xlabel("SCAN NUMBER"); gx.set_ylabel("GAIN")
    return fig


if __name__ == "__main__":
    fig, ax, info = fig_track()
    e = {k: (x, y) for k, x, y, _ in info["est"]}
    lead = dict(arrowstyle="-", color=MUTED, lw=1)
    ax.text(info["tx"][-1] + 2.2, info["ty"][-1], "THE DRONE", color=INK, fontsize=9.5, va="center")
    ax.annotate("TRUE PATH", (info["tx"][8], info["ty"][8]), (19, 7.5), color=INK, fontsize=9.5, va="center", arrowprops=lead)
    zk = max(range(9, 17), key=lambda k: -1 if info["zs"][k] is None else info["zs"][k][0] - info["tx"][k])
    ax.annotate("DETECTION, NOISY", info["zs"][zk], (19, 12.5), color=INK, fontsize=9.5, va="center", arrowprops=lead)
    ax.annotate("TRACK", e[17], (-17.5, 22), color=INK, fontsize=9.5, va="center", arrowprops=lead)
    r8 = 2 * np.sqrt(info["est"][8][3])
    ax.annotate("UNCERTAINTY OF THE TRACK\n(2 SIGMA)", (e[8][0] - r8, e[8][1]), (-17.5, 15), color=INK, fontsize=9.5, va="center",
                arrowprops=lead)
    if info["missed"]:
        m = info["missed"][0]
        ax.annotate("MISS: NO DETECTION,\nTHE TRACK COASTS", (e[m][0] - 0.5, e[m][1]), (-17.5, 8), color=INK, fontsize=9.5, va="center",
                    arrowprops=lead)
    save(fig, "kalman_track.png")
    print("track: first", info["first"], "missed", info["missed"], "detections", info["n_det"])

    save(fig_blend(), "kalman_blend.png")
    save(fig_gain_curve(), "kalman_gain_curve.png")
    save(fig_gain(), "kalman_gain.png")
    ts, vs, rows, Ps, missed = run_cycle()
    fig, Pm, Pp, K = fig_covariance(Ps)
    save(fig, "kalman_covariance.png")
    print("covariance before", Pm.round(3).tolist(), "after", Pp.round(3).tolist(), "gain", K.round(3).tolist())
    save(fig_cycle(ts, vs, rows, missed), "kalman_cycle.png")
