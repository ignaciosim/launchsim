"""3D sketches for the README (docs/sketch_*.png).

    PYTHONPATH=.pylib python3 docs/sketches.py [trajectory.csv]

1. sketch_avionics.png   the vehicle, its body axes, the three IMUs (case axes) and the two star trackers
2. sketch_mission.png    Earth, pad, ascent, transfer orbit, kick burn, final orbit (from a flown trajectory.csv)
3. sketch_trackers.png   the coast attitude, the trackers' lines of sight and their Sun and Earth exclusion cones

The geometry follows the flight software's defaults (mountings C_bc, C_bt; roll law of 5.4; 97.4 deg orbit).
"""
import csv
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
INK, INK2, STRUCT, EARTH = "#191919", "#666666", "#b8b8b8", "#d9d9d9"
BLUE, ORANGE, AQUA = "#257de0", "#f47230", "#00b894"      # categorical slots 1-3 (validated defaults)
RE = 6378.137


def setup(ax, lim, elev, azim, c=(0.0, 0.0, 0.0)):
    ax.set_box_aspect((1, 1, 1))
    for f, ci in zip((ax.set_xlim, ax.set_ylim, ax.set_zlim), c):
        f(ci - lim, ci + lim)
    ax.view_init(elev=elev, azim=azim)
    ax.set_axis_off()


def arrow(ax, p, d, color, label=None, lw=2.0, off=1.12, fs=10, ha="center"):
    p, d = np.asarray(p, float), np.asarray(d, float)
    ax.quiver(*p, *d, color=color, lw=lw, arrow_length_ratio=0.12)
    if label:
        q = p + off * d
        ax.text(*q, label, color=INK, fontsize=fs, ha=ha, va="center")


def cone(ax, apex, axis, half_angle, length, color, alpha):
    axis = np.asarray(axis, float) / np.linalg.norm(axis)
    a = np.cross(axis, [1.0, 0, 0]) if abs(axis[0]) < 0.9 else np.cross(axis, [0, 1.0, 0])
    a /= np.linalg.norm(a)
    b = np.cross(axis, a)
    th = np.linspace(0, 2 * np.pi, 49)
    s = np.linspace(0, length, 2)
    T, S = np.meshgrid(th, s)
    r = S * math.tan(half_angle)
    pts = [apex[i] + S * axis[i] + r * (np.cos(T) * a[i] + np.sin(T) * b[i]) for i in range(3)]
    ax.plot_surface(*pts, color=color, alpha=alpha, linewidth=0, shade=False)
    rim = [apex[i] + length * axis[i] + length * math.tan(half_angle) * (np.cos(th) * a[i] + np.sin(th) * b[i]) for i in range(3)]
    ax.plot(*rim, color=color, lw=1.0)


def basis(axis):
    axis = np.asarray(axis, float) / np.linalg.norm(axis)
    a = np.cross(axis, [1.0, 0, 0]) if abs(axis[0]) < 0.9 else np.cross(axis, [0, 1.0, 0])
    a /= np.linalg.norm(a)
    return axis, a, np.cross(axis, a)


def cap(ax, axis, half_angle, R, color, alpha, rim=True, ls="-"):
    """a cap of the sphere of radius R about the centre: the directions within half_angle of axis"""
    w, a, b = basis(axis)
    th = np.linspace(0, 2 * np.pi, 61)
    ph = np.linspace(0, half_angle, 16)
    T, P = np.meshgrid(th, ph)
    pts = [R * (np.cos(P) * w[i] + np.sin(P) * (np.cos(T) * a[i] + np.sin(T) * b[i])) for i in range(3)]
    ax.plot_surface(*pts, color=color, alpha=alpha, linewidth=0, shade=False)
    if rim:
        ax.plot(*[R * (math.cos(half_angle) * w[i] + math.sin(half_angle) * (np.cos(th) * a[i] + np.sin(th) * b[i]))
                  for i in range(3)], color=color, lw=1.2, ls=ls)


def cylinder(ax, x0, x1, radius, color, alpha=0.25):
    """along body x (drawn as the vertical axis of the sketch)"""
    th = np.linspace(0, 2 * np.pi, 41)
    X, T = np.meshgrid(np.array([x0, x1]), th)
    ax.plot_surface(radius * np.cos(T), radius * np.sin(T), X, color=color, alpha=alpha, linewidth=0, shade=False)
    for x in (x0, x1):
        ax.plot(radius * np.cos(th), radius * np.sin(th), x, color=INK2, lw=0.6)


# ---------------------------------------------------------------------------------------------------------------
def sketch_avionics(path):
    """Body frame drawn as: body x up the page (sketch z), body y = sketch x, body z = sketch y."""
    B = np.array([[0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]])   # columns: body x, y, z in sketch axes

    def b(v):
        return B @ np.asarray(v, float)

    h = lambda x_from_nose: 3.0 - x_from_nose          # sketch height: nose at +3 (lengths from the nose, m)
    o = np.array([0.0, 0.0, h(2.6)])                   # centre of the avionics bay (kick stage)
    fig = plt.figure(figsize=(10, 9.5))
    ax = fig.add_subplot(projection="3d")
    setup(ax, 1.45, 16, -52, c=o + np.array([0.0, 0.0, 0.15]))
    th = np.linspace(0, 2 * np.pi, 41)
    xs = np.linspace(0.0, 1.6, 12)
    for i in range(len(xs) - 1):                       # fairing nose, translucent
        r0, r1 = 0.6 * math.sqrt(xs[i] / 1.6), 0.6 * math.sqrt(xs[i + 1] / 1.6)
        T, Z = np.meshgrid(th, [h(xs[i]), h(xs[i + 1])])
        R = np.array([[r0], [r1]]) * np.ones_like(T)
        ax.plot_surface(R * np.cos(T), R * np.sin(T), Z, color=STRUCT, alpha=0.10, linewidth=0, shade=False)
    cylinder(ax, h(2.0), h(1.6), 0.6, STRUCT, 0.10)
    cylinder(ax, h(3.2), h(2.0), 0.6, STRUCT, 0.22)    # kick stage: avionics bay
    cylinder(ax, h(4.0), h(3.2), 0.6, STRUCT, 0.12)    # top of stage 2
    lab = dict(color=INK2, fontsize=9, va="center")
    ax.text(-0.62, 0.0, h(1.3), "fairing (dropped at 110 km:\ntrackers blind until then)  ", ha="right", **lab)
    ax.text(-0.62, 0.0, h(2.3), "kick stage: avionics bay  ", ha="right", **lab)
    ax.text(-0.62, 0.0, h(3.7), "stage 2  ", ha="right", **lab)
    # body axes, drawn from the vehicle axis below the bay
    ob = np.array([0.0, 0.0, h(3.7)])
    for v, name in (((1, 0, 0), None), ((0, 1, 0), "body y"), ((0, 0, 1), "body z")):
        arrow(ax, ob, (0.75 if v[0] else 1.0) * b(v), INK, name, lw=1.6, off=1.15)
    ax.text(*(ob + b((0.45, -0.06, 0.0))), "body x (nose)  ", color=INK, fontsize=10, ha="right")
    # three IMUs on one plate; case axes: x = body x, y = body -y, z = body -z (upside down on the shelf)
    Cbc = np.diag([1.0, -1.0, -1.0])
    for k, dy in enumerate((-0.42, 0.0, 0.42)):
        p = o + b((-0.2, dy, 0.25))
        ax.scatter(*p, color=BLUE, s=45, depthshade=False)
        for j in range(3):
            arrow(ax, p, 0.25 * b(Cbc[:, j]), BLUE, None, lw=1.5)
        ax.text(*(p + b((-0.14, 0.0, 0.0))), "IMU %d" % k, color=INK, fontsize=9, ha="center", va="top")
    p = o + b((-0.2, -0.42, 0.25))                     # label the case axes on IMU 0 only
    ax.text(*(p + 0.3 * b(Cbc[:, 1])), "case y ", color=INK, fontsize=8, ha="right")
    ax.text(*(p + 0.3 * b(Cbc[:, 2])), "case z ", color=INK, fontsize=8, ha="right")
    ax.text(*(p + 0.3 * b(Cbc[:, 0])), "case x", color=INK, fontsize=8, ha="center", va="bottom")
    # star trackers: A boresight body -z, B boresight body +y (mounted higher in the bay)
    pA, pB = o + b((0.3, 0.0, -0.45)), o + b((0.35, 0.45, 0.0))
    for p, d, name in ((pA, (0, 0, -1), "tracker A, boresight −z\n(the zenith in the coast)"),
                       (pB, (0, 1, 0), "tracker B, boresight +y\n(the orbit normal)")):
        cone(ax, p, b(d), math.radians(10), 0.75, ORANGE, 0.22)
        arrow(ax, p, 0.9 * b(d), ORANGE, None, lw=2.0)
        ax.scatter(*p, color=ORANGE, s=45, depthshade=False)
        ax.text(*(p + 1.12 * b(d) + b((0.12, 0, 0))), name, color=INK, fontsize=9.5, ha="right" if d[2] else "left")
    ax.set_title("Avionics bay: three IMUs (blue, each with its case axes) and two star trackers (orange, 20° field of view)\n"
                 "The IMUs are mounted upside down: case y, z = body −y, −z. The flight software applies these nominal mountings.",
                 color=INK, fontsize=10.5, pad=0)
    fig.savefig(path, dpi=130, bbox_inches="tight", facecolor="white")
    plt.close(fig)


# ---------------------------------------------------------------------------------------------------------------
def load(csv_path):
    with open(csv_path) as fh:
        rows = list(csv.reader(fh))
    head = rows[0]
    d = {k: np.array([float(r[i]) for r in rows[1:]]) for i, k in enumerate(head)}
    return d


def sketch_mission(path, csv_path, k_alt=6.0):
    d = load(csv_path)
    lat, lon = math.radians(-39.26), math.radians(177.87)
    pad = np.array([math.cos(lat) * math.cos(lon), math.cos(lat) * math.sin(lon), math.sin(lat)])
    # orbit plane through the pad at 97.4 deg, flying south (inertial view at T0)
    inc = math.radians(97.4)
    # unit normal n with n.z = cos(inc) and n.pad = 0
    a = math.cos(inc)
    e = np.cross([0, 0, 1.0], pad)
    e /= np.linalg.norm(e)
    f = np.cross(pad, e)
    # n = (a - pad_z * 0) ... solve n = alpha*e + beta*f + gamma*pad with gamma = 0 and n_z = a
    beta = a / f[2]
    alpha = math.sqrt(max(0.0, 1 - beta * beta))
    n = alpha * e + beta * f
    t_dir = np.cross(n, pad)                           # along-track direction at the pad
    if t_dir[2] > 0:
        n, t_dir = -n, -t_dir                          # southward
    mode = d["mode"]
    ang = d["downrange_km"] / RE
    alt = d["alt_km"]

    def pos(theta, h):
        return (RE + k_alt * h) * (math.cos(theta) * pad + math.sin(theta) * t_dir)

    fig = plt.figure(figsize=(10, 9.5))
    ax = fig.add_subplot(projection="3d")
    view = n + 0.45 * pos(1.6, 0) / RE                 # nearly face-on to the orbit, tilted for depth
    view /= np.linalg.norm(view)
    azim = math.degrees(math.atan2(view[1], view[0]))
    elev = math.degrees(math.asin(view[2]))
    setup(ax, 0.70 * (RE + k_alt * 600), elev, azim)
    # Earth: wire sphere with the equator and the pad's meridian
    u, v = np.meshgrid(np.linspace(0, 2 * np.pi, 49), np.linspace(-np.pi / 2, np.pi / 2, 25))
    ax.plot_surface(RE * np.cos(v) * np.cos(u), RE * np.cos(v) * np.sin(u), RE * np.sin(v), color=EARTH, alpha=0.35,
                    linewidth=0, shade=False)
    th = np.linspace(0, 2 * np.pi, 200)
    ax.plot(RE * np.cos(th), RE * np.sin(th), 0 * th, color=INK2, lw=0.6)
    ax.text(RE * 1.02, 0, 0, "equator", color=INK2, fontsize=8)
    ax.plot([0, 0], [0, 0], [RE, 1.25 * RE], color=INK2, lw=1.0)
    ax.text(0, 0, 1.3 * RE, "N", color=INK2, fontsize=9, ha="center")
    ax.scatter(*(RE * pad), color=INK, s=25, depthshade=False)
    ax.text(*(RE * pad * 1.01), "Mahia, the pad at T0   ", color=INK, fontsize=9, ha="right", va="bottom")
    # flown path (CSV) by phase
    asc = mode <= 6                                    # up to SEP2
    coast = (mode == 7)
    final = mode >= 8
    P = np.array([pos(t, h) for t, h in zip(ang, alt)])
    ax.plot(*P[asc].T, color=BLUE, lw=2.4)
    ax.plot(*P[coast].T, color=BLUE, lw=1.6, ls=(0, (4, 2)))
    ax.plot(*P[final].T, color=ORANGE, lw=2.4)
    # final orbit continued (circle at 500 km) for the rest of the revolution
    t_end = ang[-1]
    rest = np.linspace(t_end, ang[asc][0] + 2 * np.pi, 300)
    ax.plot(*np.array([pos(t, 500.0) for t in rest]).T, color=ORANGE, lw=1.0, alpha=0.6)
    i_sep = np.argmax(mode == 7)
    i_circ = np.argmax(mode == 8)
    for i, txt, k, ha in ((np.argmax(mode == 4), "stage-1 cutoff, T+154 s, 80 km   ", 1.0, "right"),
                          (i_sep, "   stage-2 cutoff, T+432 s, 200 km:\n   perigee of the transfer orbit", 1.02, "left"),
                          (i_circ, "kick burn at apogee   \nT+3076 s, 500 km   ", 1.0, "right")):
        ax.scatter(*P[i], color=INK, s=22, depthshade=False)
        ax.text(*(P[i] * k), txt, color=INK, fontsize=8.5, ha=ha, va="top" if i == i_sep else "center")
    mid = np.argmin(np.abs(ang - (ang[i_sep] + 0.33 * (ang[i_circ] - ang[i_sep]))))
    ax.text(*(P[mid] * 1.02), "  coast, half an orbit (44 min)", color=INK, fontsize=8.5, ha="left", va="top")
    ax.text(*(pos(t_end + 2.0, 500) * 1.05), "final orbit 500 km, 97.4°   \n(sun-synchronous)   ", color=INK, fontsize=8.5, ha="right")
    ax.set_title("The mission in the inertial frame at T0, from a flown trajectory (altitudes exaggerated x%g)\n"
                 "blue: ascent (solid) and coast (dashed); orange: final orbit" % k_alt, color=INK, fontsize=10.5, pad=2)
    fig.savefig(path, dpi=130, bbox_inches="tight", facecolor="white")
    plt.close(fig)


# ---------------------------------------------------------------------------------------------------------------
def sketch_trackers(path, h_km=480.0):
    """The sky around the vehicle in the coast, as a sphere of directions. Attitude (5.4): nose along the velocity,
    body z at the Earth (nadir). Sketch axes: x = velocity, y = orbit normal, z = zenith."""
    fig = plt.figure(figsize=(10, 9))
    ax = fig.add_subplot(projection="3d")
    setup(ax, 1.45, 12, -58)
    R = 1.0
    xb, zb = np.array([1.0, 0, 0]), np.array([0, 0, -1.0])
    yb = np.cross(zb, xb)                              # body y (tracker B's side)
    # the sky sphere: faint wireframe
    u, v = np.meshgrid(np.linspace(0, 2 * np.pi, 37), np.linspace(-np.pi / 2, np.pi / 2, 19))
    ax.plot_wireframe(R * np.cos(v) * np.cos(u), R * np.cos(v) * np.sin(u), R * np.sin(v), color=STRUCT, lw=0.3, alpha=0.6)
    th = np.linspace(0, 2 * np.pi, 121)
    ax.plot(np.cos(th), np.sin(th), 0 * th, color=INK2, lw=0.6, ls=":")
    # the Earth: its disc seen from 480 km, plus the 15 deg limb margin (the excluded band above the horizon)
    rho = math.asin(RE / (RE + h_km))
    cap(ax, zb, rho, R, INK2, 0.30)
    cap(ax, zb, rho + math.radians(15), R * 1.001, INK2, 0.10, ls="--")
    # the Sun and its 30 deg exclusion: 25 deg above the horizon, behind and to the -y side
    sun = np.array([0.75, 0.35, 0.45])                 # ahead and above, on the side away from B
    sun /= np.linalg.norm(sun)
    cap(ax, sun, math.radians(30), R * 1.002, AQUA, 0.30)
    arrow(ax, np.zeros(3), 1.45 * sun, AQUA, None, lw=1.6)
    # trackers: 10 deg half-angle fields of view where their boresights meet the sky
    for d in (-zb, yb):
        cap(ax, d, math.radians(10), R * 1.003, ORANGE, 0.55)
        arrow(ax, np.zeros(3), 1.4 * d, ORANGE, None, lw=2.0)
    arrow(ax, np.zeros(3), 0.6 * xb, INK, None, lw=1.4)
    ax.scatter(0, 0, 0, color=INK, s=30, depthshade=False)
    t = dict(color=INK, fontsize=9.5, ha="center", va="center")
    ax.text(0, 0, 1.62, "tracker A: zenith", **t)
    ax.text(*(1.7 * yb + np.array([0, 0, -0.22])), "tracker B:\norbit normal", **t)
    ax.text(*(1.65 * sun), "the Sun:\n30° exclusion", **t)
    ax.text(0.62, -0.1, -0.16, "velocity", **t)
    ax.text(0, 0, -1.35, "the Earth (68° disc seen from 480 km)\nand its 15° limb margin (dashed)", **t)
    ax.set_title("The sky seen from the vehicle in the coast: a tracker gives no fix while its field of view (orange)\n"
                 "touches the Sun's exclusion (aqua) or the Earth and its margin (grey); two trackers looking in\n"
                 "different directions are rarely blinded together", color=INK, fontsize=10.5, pad=0)
    fig.savefig(path, dpi=130, bbox_inches="tight", facecolor="white")
    plt.close(fig)


if __name__ == "__main__":
    csv_path = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "..", "results", "electron", "trajectory.csv")
    sketch_avionics(os.path.join(HERE, "sketch_avionics.png"))
    sketch_trackers(os.path.join(HERE, "sketch_trackers.png"))
    if os.path.exists(csv_path):
        sketch_mission(os.path.join(HERE, "sketch_mission.png"), csv_path)
    else:
        print("no %s: fly first (lv/fly.py) for the mission sketch" % csv_path)
    print("written to", HERE)
