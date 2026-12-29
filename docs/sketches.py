"""3D sketches for the README (docs/sketch_*.png).

    PYTHONPATH=.pylib python3 docs/sketches.py [trajectory.csv]

1. sketch_avionics.png   the vehicle, its body axes, the three IMUs (case axes) and the two star trackers
2. sketch_mission.png    Earth, pad, ascent, transfer orbit, kick burn, final orbit (from a flown trajectory.csv)
3. sketch_trackers.png   the coast attitude, the trackers' lines of sight and their Sun and Earth exclusion cones
4. sketch_rcs_layout.png the kick stage's reaction jets: pods, facing, lever arms
5. sketch_rcs_firing.png which jets fire for +roll, +pitch, +yaw, and the moment they make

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


# ---------------------------------------------------------------------------------------------------------------
# Reaction jets on the kick stage: 4 pods at 90 deg on the aft ring, 2 jets each, firing tangentially.
# Lengths from the nose (m): payload 1.0-2.0, kick stage 2.0-3.2, ring at 3.1; CG of the full stack 1.90 m.
X_CG, X_RING, R_KS = 1.90, 3.10, 0.60
# pod position (body y, z) and the jets' force directions (body); the nozzle points the other way
JETS = [("J1", (R_KS, 0), (0, 0, 1)), ("J2", (R_KS, 0), (0, 0, -1)),
        ("J3", (-R_KS, 0), (0, 0, 1)), ("J4", (-R_KS, 0), (0, 0, -1)),
        ("J5", (0, R_KS), (0, 1, 0)), ("J6", (0, R_KS), (0, -1, 0)),
        ("J7", (0, -R_KS), (0, 1, 0)), ("J8", (0, -R_KS), (0, -1, 0))]
FIRE = {"+roll": ("J1", "J4"), "+pitch": ("J1", "J3"), "+yaw": ("J6", "J8")}


def _ks_frame():
    B = np.array([[0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]])   # body x up the page
    h = lambda x_from_nose: 3.0 - x_from_nose
    return B, h


def _draw_kick_stack(ax, B, h):
    cylinder(ax, h(2.0), h(1.0), 0.45, STRUCT, 0.10)                     # payload (envelope)
    cylinder(ax, h(3.2), h(2.0), R_KS, STRUCT, 0.22)                      # kick stage
    th = np.linspace(0, 2 * np.pi, 61)
    ax.plot(R_KS * np.cos(th), R_KS * np.sin(th), np.full_like(th, h(X_RING)), color=INK2, lw=1.0, ls="--")
    cone(ax, np.array([0.0, 0.0, h(3.2)]), B @ np.array([-1.0, 0, 0]), math.radians(22), 0.32, STRUCT, 0.35)   # kick engine bell


def _jet(ax, B, h, name, yz, f, active=True, label=True):
    p = np.array([0.0, 0.0, h(X_RING)]) + B @ np.array([0.0, yz[0], yz[1]])
    d = B @ np.array(f, float)
    col = BLUE if active else STRUCT
    ax.scatter(*p, color=INK if active else STRUCT, s=18, depthshade=False)
    cone(ax, p, -d, math.radians(14), 0.32 if active else 0.12, col, 0.45 if active else 0.25)   # exhaust plume
    if label:
        q = p + 0.16 * d + B @ np.array([0.0, 0.10 * np.sign(yz[0] or 0), 0.10 * np.sign(yz[1] or 0)])
        ax.text(*q, name, color=INK if active else INK2, fontsize=8.5, ha="center", va="center")


def sketch_rcs_layout(path):
    B, h = _ks_frame()
    fig = plt.figure(figsize=(10, 9.5))
    ax = fig.add_subplot(projection="3d")
    setup(ax, 1.25, 20, -52, c=(0.0, 0.0, h(2.45)))
    _draw_kick_stack(ax, B, h)
    for name, yz, f in JETS:
        _jet(ax, B, h, name, yz, f)
    cg = np.array([0.0, 0.0, h(X_CG)])
    ax.scatter(*cg, color=INK, s=60, marker="o", depthshade=False)
    ax.text(*(cg + np.array([-0.08, 0, 0.05])), "CG (full)  ", color=INK, fontsize=9.5, ha="right")
    # lever arms: L along the axis (CG to the ring), R = ring radius
    ax.plot([0, 0], [0, 0], [h(X_CG), h(X_RING)], color=INK, lw=1.0, ls=":")
    ax.text(0.04, 0, 0.5 * (h(X_CG) + h(X_RING)), "  L = 1.2 m\n  (pitch, yaw arm)", color=INK, fontsize=9, ha="left")
    pr = np.array([0.0, 0.0, h(X_RING)])
    ax.plot([pr[0], pr[0] + R_KS], [0, 0], [pr[2], pr[2]], color=INK, lw=1.0, ls=":")
    ax.text(0.72, 0, pr[2] - 0.12, "  R = 0.6 m\n  (roll arm, ring radius)", color=INK, fontsize=9, ha="left")
    for v, name in (((1, 0, 0), "body x"), ((0, 1, 0), "body y"), ((0, 0, 1), "body z")):
        arrow(ax, np.array([0.0, 0.0, h(1.35)]), (0.45 if v[0] else 0.55) * (B @ np.array(v, float)), INK2, name, lw=1.2, fs=9)
    ax.text(-0.5, 0.0, h(1.25), "payload  ", color=INK2, fontsize=9, ha="right")
    ax.text(-0.62, 0.0, h(2.5), "kick stage  ", color=INK2, fontsize=9, ha="right")
    ax.set_title("Kick-stage reaction jets: four pods at 90° on the aft ring, two jets each (8 x 5 N), all firing\n"
                 "tangentially; the blue cones are the exhaust plumes, so each jet pushes the opposite way",
                 color=INK, fontsize=10.5, pad=0)
    fig.savefig(path, dpi=130, bbox_inches="tight", facecolor="white")
    plt.close(fig)


def sketch_rcs_firing(path):
    B, h = _ks_frame()
    fig = plt.figure(figsize=(15, 7))
    for i, (axis_name, on) in enumerate(FIRE.items()):
        ax = fig.add_subplot(1, 3, i + 1, projection="3d")
        setup(ax, 0.72, 22, -52, c=(0.0, 0.0, h(2.55)))
        _draw_kick_stack(ax, B, h)
        for name, yz, f in JETS:
            _jet(ax, B, h, name, yz, f, active=name in on, label=name in on)
        # resulting moment: sum of r x F over the firing jets (body), drawn at the CG
        m = np.zeros(3)
        for name, yz, f in JETS:
            if name in on:
                r = np.array([-(X_RING - X_CG), yz[0], yz[1]])
                m += np.cross(r, f)
        cg = np.array([0.0, 0.0, h(X_CG)])
        ax.scatter(*cg, color=INK, s=40, depthshade=False)
        arrow(ax, cg, 0.5 * (B @ (m / np.linalg.norm(m))), ORANGE, None, lw=2.6)
        trans = sum(np.array(f, float) for name, yz, f in JETS if name in on)
        txt = {"+roll": "J1 + J4: a pure couple 2RF = 6 N·m,\nno net force",
               "+pitch": "J1 + J3: 2LF = 12 N·m, plus a\n10 N push along +z (a small Δv)",
               "+yaw": "J6 + J8: 2LF = 12 N·m, plus a\n10 N push along −y"}[axis_name]
        ax.set_title("%s moment (orange, at the CG)\n%s" % (axis_name, txt), color=INK, fontsize=10, pad=0)
        _ = trans
    fig.suptitle("Which jets fire for each axis (the opposite sign uses the other jet of each pod). Roll can also use "
                 "J6 + J7: every axis keeps\na way to be controlled after any single jet fails, which is what the "
                 "layout is chosen for", color=INK, fontsize=10.5, y=1.02)
    fig.savefig(path, dpi=120, bbox_inches="tight", facecolor="white")
    plt.close(fig)


def sketch_jet_signatures(path):
    """Jet FDIR in moment space: each kick-stage jet's moment direction (its signature) and a residual that falls
    inside one jet's acceptance cone"""
    L = X_RING - X_CG
    fig = plt.figure(figsize=(7.2, 6.0))
    ax = fig.add_subplot(projection="3d")
    setup(ax, 0.95, 32, -57)
    for d, lab in (((1, 0, 0), "roll"), ((0, 1, 0), "pitch"), ((0, 0, 1), "yaw")):
        d = np.array(d, float)
        ax.plot(*np.array([-1.15 * d, 1.15 * d]).T, color=STRUCT, lw=0.8)
        ax.text(*(1.25 * d), lab, color=INK2, fontsize=10, ha="center", va="center")
    sig = {}
    for name, (y, z), f in JETS:
        r = np.array([-L, y, z])
        m = np.cross(r, f)
        m /= np.linalg.norm(m)
        sig[name] = m
        arrow(ax, (0, 0, 0), 0.9 * m, BLUE, name, lw=1.6, off=1.13, fs=10)
    # a stuck-open J1: the residual lands near J1's signature, inside its 26 deg acceptance cone (cos > 0.9)
    cone(ax, np.zeros(3), sig["J1"], math.acos(0.9), 0.9, AQUA, 0.12)
    rot = np.array([0.0, 0.0, 0.14])
    res = sig["J1"] + np.cross(rot, sig["J1"]) + np.array([0, 0, 0.08])
    res = 0.78 * res / np.linalg.norm(res)
    ax.quiver(0, 0, 0, *res, color=ORANGE, lw=2.8, arrow_length_ratio=0.14)
    ax.text(*(res * 0.55 + np.array([0.0, 0.0, -0.17])), "residual", color=INK, fontsize=10, ha="center")
    ax.text2D(0.02, 0.97, "Jet moment directions (kick stage, unit length) and a measured residual",
              transform=ax.transAxes, color=INK, fontsize=11)
    ax.text2D(0.02, 0.92, "The residual lies inside J1's cone (within 26 deg): J1 is stuck open",
              transform=ax.transAxes, color=INK2, fontsize=9.5)
    fig.savefig(path, dpi=130, bbox_inches="tight", pad_inches=0.05)
    plt.close(fig)


def chart_latch_search(path, csv_path, t_fault=300.0, tests=(300.73, 301.77, 302.80), t_found=303.83):
    """The latch-valve isolation search for a stuck-open stage-2 jet (lv/fly.py --fault jetA6:open@300 --rec 0.05):
    roll moment demanded and roll rate, with the pod tests shaded. Event times from the flight's FDIR log."""
    r = load(csv_path)
    t, m, p = r["t_s"], r["rcs_roll_nm"], r["roll_rate_dps"]
    k = (t >= t_fault - 1.5) & (t <= t_found + 4.0)
    fig, axs = plt.subplots(2, 1, figsize=(8.4, 5.4), sharex=True)
    for ax, y, lab in ((axs[0], m[k], "roll moment demanded [N·m]"), (axs[1], p[k], "roll rate [deg/s]")):
        ends = list(tests[1:]) + [t_found]
        for i, (a0, a1) in enumerate(zip(tests, ends)):
            ax.axvspan(a0, a1, color=STRUCT, alpha=0.25 if i % 2 == 0 else 0.4, lw=0)
        ax.axvspan(t_found, t[k][-1], color=AQUA, alpha=0.12, lw=0)
        ax.axvline(t_fault, color=INK2, lw=1.0, ls="--")
        ax.axhline(0, color=STRUCT, lw=0.8)
        ax.plot(t[k], y, color=BLUE, lw=2.0)
        ax.set_ylabel(lab, color=INK, fontsize=10)
        ax.tick_params(colors=INK2, labelsize=9)
        for sp in ("top", "right"):
            ax.spines[sp].set_visible(False)
        for sp in ("left", "bottom"):
            ax.spines[sp].set_color(STRUCT)
    y0 = axs[0].get_ylim()[1]
    axs[0].text(t_fault + 0.05, y0, "A6 sticks open", color=INK, fontsize=9, va="top")
    for i, a0 in enumerate(tests):
        axs[0].text(a0 + 0.08, y0 * 0.55 if y0 > 0 else y0, "pod %d\nclosed" % i, color=INK, fontsize=9, va="top")
    axs[0].text(t_found + 0.08, y0 * 0.55, "pod 2 stays closed:\nA6 found", color=INK, fontsize=9, va="top")
    axs[1].set_xlabel("time from lift-off [s]", color=INK, fontsize=10)
    axs[0].set_title("Latch-valve isolation search on stage 2 (stuck-open jet A6, stellar navigation)", color=INK, fontsize=11, loc="left")
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


if __name__ == "__main__":
    if len(sys.argv) > 2 and sys.argv[1] == "--latch":     # the search chart from a jetA6:open@300 flight (6.14)
        chart_latch_search(os.path.join(HERE, "chart_latch_search.png"), sys.argv[2])
        sys.exit()
    csv_path = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "..", "results", "electron", "trajectory.csv")
    sketch_avionics(os.path.join(HERE, "sketch_avionics.png"))
    sketch_trackers(os.path.join(HERE, "sketch_trackers.png"))
    sketch_rcs_layout(os.path.join(HERE, "sketch_rcs_layout.png"))
    sketch_rcs_firing(os.path.join(HERE, "sketch_rcs_firing.png"))
    sketch_jet_signatures(os.path.join(HERE, "sketch_jet_signatures.png"))
    if os.path.exists(csv_path):
        sketch_mission(os.path.join(HERE, "sketch_mission.png"), csv_path)
    else:
        print("no %s: fly first (lv/fly.py) for the mission sketch" % csv_path)
    print("written to", HERE)
