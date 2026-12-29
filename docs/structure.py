"""Figures for README 4.6-4.11 (how the vehicle is built): docs/struct_*.png.

    PYTHONPATH=.pylib python3 docs/structure.py

1. struct_schematic.png  system schematic: tanks, pressurant, feedlines, valves, pumps, engines, jets, avionics,
                         data bus, separation planes (2D, not to scale)
2. struct_avionics.png   avionics block diagram: sensors, flight computer, actuators, power, telemetry, flight
                         termination, ground; what launchsim models and what it does not
3. struct_stack.png      3D cutaway of the stack: tanks, domes, feedline tunnel, skirts, interstage, kick stage
4. struct_metal_tank.png 3D: plate -> machined isogrid -> formed panel -> welded barrel with domes
5. struct_composite.png  3D: a composite barrel laid up on a mandrel by a fibre-placement head
6. struct_engines.png    3D: stage 1's engine section: nine engines, thrust structure, gimbals

Dimensions follow the vehicle model (README 4.1, 4.7): diameter 1.2 m, stations from the nose.
"""
import math
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.patches import FancyBboxPatch, Polygon, Circle, Ellipse, Rectangle  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
INK, INK2, STRUCT, EARTH = "#191919", "#666666", "#b8b8b8", "#d9d9d9"
BLUE, ORANGE, AQUA = "#257de0", "#f47230", "#00b894"      # categorical slots 1-3 (validated defaults)
LOX, RP1, GAS = BLUE, ORANGE, AQUA                         # liquid oxygen, kerosene, pressurant / cold gas


# ---------------------------------------------------------------------------------------------------------------
# 1. System schematic (2D)

def _tank(ax, x0, x1, color, label, y=0.0, h=1.7):
    ax.add_patch(FancyBboxPatch((x0, y - h / 2), x1 - x0, h, boxstyle="round,pad=0,rounding_size=0.45",
                                fc=color, ec=color, alpha=0.16, lw=0))
    ax.add_patch(FancyBboxPatch((x0, y - h / 2), x1 - x0, h, boxstyle="round,pad=0,rounding_size=0.45",
                                fc="none", ec=color, lw=1.6))
    ax.text((x0 + x1) / 2, y + 0.05, label, color=INK, fontsize=9, ha="center", va="center")


def _valve(ax, x, y, vertical=False, s=0.13):
    if vertical:
        ax.add_patch(Polygon([(x - s, y - s), (x + s, y - s), (x - s, y + s), (x + s, y + s)], closed=True,
                             fc="white", ec=INK, lw=1.1, zorder=5))
    else:
        ax.add_patch(Polygon([(x - s, y - s), (x - s, y + s), (x + s, y - s), (x + s, y + s)], closed=True,
                             fc="white", ec=INK, lw=1.1, zorder=5))


def _box(ax, x, y, w, h, text, fs=7.5, fc="white", ec=INK2):
    ax.add_patch(Rectangle((x - w / 2, y - h / 2), w, h, fc=fc, ec=ec, lw=1.0, zorder=4))
    ax.text(x, y, text, color=INK, fontsize=fs, ha="center", va="center", zorder=6, linespacing=1.05)


def _pipe(ax, pts, color, lw=2.4, ls="-", z=3):
    pts = np.array(pts, float)
    ax.plot(pts[:, 0], pts[:, 1], color=color, lw=lw, ls=ls, solid_capstyle="round", zorder=z)


def _nozzle(ax, x0, y, L, r0, r1):
    ax.add_patch(Polygon([(x0, y - r0), (x0 + L, y - r1), (x0 + L, y + r1), (x0, y + r0)], closed=True,
                         fc=EARTH, ec=INK2, lw=1.0, zorder=4))


def _engine(ax, x, y, s=1.0, label=True):
    """pump + chamber + nozzle, inlet at x"""
    ax.add_patch(Circle((x + 0.15 * s, y), 0.13 * s, fc="white", ec=INK, lw=1.1, zorder=5))
    ax.text(x + 0.15 * s, y, "P", fontsize=6.5 * s, ha="center", va="center", color=INK, zorder=6)
    ax.add_patch(Rectangle((x + 0.32 * s, y - 0.12 * s), 0.3 * s, 0.24 * s, fc=EARTH, ec=INK2, lw=1.0, zorder=4))
    _nozzle(ax, x + 0.62 * s, y, 0.55 * s, 0.07 * s, 0.24 * s)


def _callout(ax, xy, xytext, text, ha="center"):
    ax.annotate(text, xy=xy, xytext=xytext, fontsize=8.3, color=INK, ha=ha, va="center",
                arrowprops=dict(arrowstyle="-", color=INK2, lw=0.7, shrinkA=2, shrinkB=2), zorder=7)


def schematic_system(path):
    fig, ax = plt.subplots(figsize=(20, 8.6))
    ax.set_xlim(-0.4, 20.6)
    ax.set_ylim(-4.0, 4.0)
    ax.set_aspect("equal")
    ax.axis("off")
    R = 1.0
    # outer mould line: ogive nose + cylinder, stage-1 aft end
    th = np.linspace(0, 1, 30)
    nose_x = 1.3 * th
    nose_y = R * np.sqrt(1 - (1 - th) ** 2)
    xs = np.concatenate([nose_x, [19.4], [19.4], nose_x[::-1]])
    ys = np.concatenate([nose_y, [R], [-R], -nose_y[::-1]])
    ax.add_patch(Polygon(np.c_[xs, ys], closed=True, fc="none", ec=INK2, lw=1.3, zorder=2))
    # separation planes
    for x, lab in ((4.6, "fairing base +\nkick-stage separation"), (11.2, "stage separation")):
        ax.plot([x, x], [-1.25, 1.25], color=INK, lw=1.0, ls=(0, (5, 3)), zorder=6)
        ax.text(x + 0.08, -1.12, lab, fontsize=7.8, color=INK, ha="left", va="top", style="italic")
    ax.plot([1.3, 4.6], [0, 0], alpha=0)  # (keeps the limits honest)
    ax.text(0.5, -1.12, "fairing (two halves)", fontsize=7.8, color=INK, ha="left", va="top", style="italic")
    # stage labels along the top
    for x0, x1, lab in ((0, 4.6, "FAIRING + PAYLOAD + KICK STAGE"), (4.6, 11.2, "STAGE 2 (+ interstage)"),
                        (11.2, 20.1, "STAGE 1")):
        ax.annotate("", xy=(x0 + 0.05, 3.35), xytext=(x1 - 0.05, 3.35),
                    arrowprops=dict(arrowstyle="<->", color=INK2, lw=0.8))
        ax.text((x0 + x1) / 2, 3.5, lab, fontsize=9.5, color=INK, ha="center", va="bottom", weight="bold")

    # --- payload and kick stage -------------------------------------------------------------------------------
    _box(ax, 1.6, 0, 1.1, 1.0, "payload\n(satellite)", fs=8, fc="white")
    ax.add_patch(Rectangle((2.25, -0.85), 0.08, 1.7, fc=STRUCT, ec="none"))           # payload adapter / sep ring
    # avionics bay (2.4-3.5)
    _box(ax, 2.95, 0.62, 0.95, 0.36, "flight computer", fs=6.8, fc="#f2f2f2")
    _box(ax, 2.95, 0.2, 0.95, 0.3, "3 IMUs", fs=6.8, fc="#f2f2f2")
    _box(ax, 2.95, -0.18, 0.95, 0.3, "telemetry", fs=6.8, fc="#f2f2f2")
    _box(ax, 2.95, -0.6, 0.95, 0.36, "batteries,\npower", fs=6.5, fc="#f2f2f2")
    for yy in (R, -R):                                                                 # star-tracker windows
        ax.add_patch(Rectangle((2.75, yy - 0.06 if yy > 0 else yy - 0.06), 0.3, 0.12, fc="white", ec=INK, lw=1.0, zorder=6))
    # kick propulsion (3.55-4.6): fuel, oxidizer, helium, jets
    ax.add_patch(Circle((3.85, 0.45), 0.3, fc=RP1, alpha=0.18, ec="none"))
    ax.add_patch(Circle((3.85, 0.45), 0.3, fc="none", ec=RP1, lw=1.4))
    ax.add_patch(Circle((3.85, -0.45), 0.3, fc=LOX, alpha=0.18, ec="none"))
    ax.add_patch(Circle((3.85, -0.45), 0.3, fc="none", ec=LOX, lw=1.4))
    ax.add_patch(Ellipse((4.3, 0.0), 0.22, 0.42, fc=GAS, alpha=0.25, ec=GAS, lw=1.2))
    _pipe(ax, [(4.15, 0.45), (4.5, 0.12)], RP1, lw=1.6)
    _pipe(ax, [(4.15, -0.45), (4.5, -0.12)], LOX, lw=1.6)
    _nozzle(ax, 4.55, 0, 0.35, 0.06, 0.16)
    for yy in (R, -R):                                                                 # kick-stage jet pods
        ax.add_patch(Polygon([(4.42, yy), (4.32, yy + (0.14 if yy > 0 else -0.14)), (4.52, yy + (0.14 if yy > 0 else -0.14))],
                             closed=True, fc=GAS, ec=INK, lw=0.8, zorder=6))

    # --- stage 2 ------------------------------------------------------------------------------------------------
    _box(ax, 4.95, -0.45, 0.5, 0.62, "stage\navion-\nics", fs=6.3, fc="#f2f2f2")
    _tank(ax, 5.3, 7.5, LOX, "liquid oxygen\n1.5 t")
    _tank(ax, 7.65, 8.75, RP1, "kerosene\n0.6 t")
    ax.add_patch(Ellipse((6.6, 0.45), 0.5, 0.4, fc=GAS, alpha=0.3, ec=GAS, lw=1.2, zorder=4))   # helium bottle
    _pipe(ax, [(6.6, 0.65), (6.6, 0.75), (7.57, 0.75), (7.57, 0.0)], GAS, lw=1.4, z=4)
    _box(ax, 7.57, 0.0, 0.2, 0.2, "R", fs=6)
    _pipe(ax, [(7.57, 0.1), (7.57, 0.62), (7.85, 0.62)], GAS, lw=0.01)
    _pipe(ax, [(7.66, 0.0), (7.85, 0.0), (7.85, 0.62)], GAS, lw=1.2, z=4)
    _pipe(ax, [(6.6, 0.75), (6.6, 0.85), (5.5, 0.85), (5.5, 0.75)], GAS, lw=1.4, z=4)
    # LOX through the fuel tank, fuel out of its aft dome
    _pipe(ax, [(7.5, -0.4), (8.98, -0.4), (8.98, -0.04), (9.05, -0.04)], LOX, lw=2.6, z=5)
    _valve(ax, 7.6, -0.4)
    _pipe(ax, [(8.75, 0.45), (8.95, 0.45), (8.95, 0.14), (9.05, 0.14)], RP1, lw=2.4, z=5)
    _valve(ax, 8.85, 0.45)
    _engine(ax, 9.05, 0.05, s=1.35)
    ax.add_patch(Ellipse((9.3, -0.65), 0.5, 0.36, fc=GAS, alpha=0.25, ec=GAS, lw=1.2))  # cold-gas bottle (N2)
    _pipe(ax, [(9.55, -0.65), (9.75, -0.65), (9.75, -0.9)], GAS, lw=1.3)
    _pipe(ax, [(9.55, -0.65), (9.75, -0.65), (9.75, 0.9)], GAS, lw=1.3, z=2)
    for yy in (0.6, -0.8):
        _valve(ax, 9.75, yy, vertical=True, s=0.07)
    for yy in (R, -R):                                                                 # stage-2 jet pods
        ax.add_patch(Polygon([(9.75, yy), (9.62, yy + (0.16 if yy > 0 else -0.16)), (9.88, yy + (0.16 if yy > 0 else -0.16))],
                             closed=True, fc=GAS, ec=INK, lw=0.8, zorder=6))
    _box(ax, 8.15, -1.25 + 0.0, 0.01, 0.01, "", fs=1)                                   # (anchor)
    for yy in (0.62, -0.62):
        ax.add_patch(Rectangle((8.95, yy - 0.08 if yy < 0 else yy - 0.08), 0.28, 0.16, fc="#f2f2f2", ec=INK2, lw=0.9, zorder=4))
    # interstage (9.95-11.2)
    ax.add_patch(Rectangle((9.95, -R), 1.25, 2 * R, fc=STRUCT, alpha=0.12, ec="none"))

    # --- stage 1 ------------------------------------------------------------------------------------------------
    _tank(ax, 11.4, 15.4, LOX, "liquid oxygen\n6.5 t")
    _tank(ax, 15.8, 18.0, RP1, "kerosene\n2.7 t")
    for xx in (12.4, 13.6):                                                            # helium bottles in the LOX
        ax.add_patch(Ellipse((xx, 0.45), 0.55, 0.42, fc=GAS, alpha=0.3, ec=GAS, lw=1.2, zorder=4))
    _pipe(ax, [(12.4, 0.66), (12.4, 0.75), (15.6, 0.75), (15.6, 0.0)], GAS, lw=1.4, z=4)
    _box(ax, 15.6, 0.0, 0.32, 0.26, "R", fs=7)
    _pipe(ax, [(15.6, -0.13), (15.6, -0.6), (15.95, -0.6)], GAS, lw=1.4, z=4)          # to fuel ullage
    _pipe(ax, [(15.47, 0.0), (15.3, 0.0)], GAS, lw=0.01)
    _pipe(ax, [(13.6, 0.75), (13.6, 0.85), (11.6, 0.85), (11.6, 0.75)], GAS, lw=1.4, z=4)  # to LOX ullage
    # vents and relief valves on the forward domes
    for x in (11.55, 15.95, 5.45, 7.8):
        _pipe(ax, [(x, -0.85), (x, -R)], INK2, lw=1.0)
        _valve(ax, x, -0.93, vertical=True, s=0.06)
    # LOX downcomer through the fuel tank, fuel out of the aft dome
    _pipe(ax, [(15.4, -0.25), (15.55, -0.25), (15.55, -0.25)], LOX, lw=0.1)
    _pipe(ax, [(15.4, -0.22), (18.3, -0.22)], LOX, lw=2.8, z=5)
    _valve(ax, 15.5, -0.22)
    _pipe(ax, [(18.0, 0.5), (18.15, 0.5)], RP1, lw=2.6, z=5)
    _valve(ax, 18.12, 0.5)
    # manifolds to three of the nine engines
    _pipe(ax, [(18.3, -0.22), (18.3, -0.62), (18.45, -0.62)], LOX, lw=2.0, z=5)
    _pipe(ax, [(18.3, -0.22), (18.3, 0.0), (18.45, 0.0)], LOX, lw=2.0, z=5)
    _pipe(ax, [(18.25, 0.5), (18.25, 0.62), (18.45, 0.62)], RP1, lw=2.0, z=5)
    _pipe(ax, [(18.2, 0.5), (18.36, 0.5), (18.36, 0.06), (18.45, 0.06)], RP1, lw=2.0, z=5)
    _pipe(ax, [(18.36, 0.5), (18.36, -0.56), (18.45, -0.56)], RP1, lw=1.6, z=4)
    _pipe(ax, [(18.3, 0.0), (18.3, 0.56), (18.45, 0.56)], LOX, lw=1.6, z=4)
    for yy in (0.6, 0.0, -0.6):
        _engine(ax, 18.45, yy, s=0.85)
    _box(ax, 17.0, -1.3 + 0.62 + 0.15, 0.01, 0.01, "", fs=1)
    ax.add_patch(Rectangle((18.42, -0.98), 0.45, 0.2, fc="#f2f2f2", ec=INK2, lw=0.9, zorder=4))   # stage-1 avionics
    # T-0 umbilical
    _pipe(ax, [(18.6, -R), (18.6, -1.45)], INK, lw=2.0)
    _pipe(ax, [(14.0, -R), (14.0, -1.45)], INK2, lw=1.0)
    # data bus (avionics bay -> stages through the separation connectors)
    bus = [(3.42, -0.18), (3.5, -0.18), (3.5, -0.78), (4.95, -0.78), (4.95, -0.76)]
    _pipe(ax, bus, INK, lw=1.0, ls=(0, (2, 1.5)), z=6)
    _pipe(ax, [(5.2, -0.78), (5.2, -0.93), (9.1, -0.93), (9.1, -0.7)], INK, lw=1.0, ls=(0, (2, 1.5)), z=6)
    _pipe(ax, [(9.1, -0.93), (18.64, -0.93), (18.64, -0.88)], INK, lw=1.0, ls=(0, (2, 1.5)), z=6)

    # --- callouts: two tiers above (A 2.0, B 2.7) and below (A -2.0, B -2.75) --------------------------------
    A, B, a_, b_ = 2.0, 2.7, -2.0, -2.75
    _callout(ax, (1.6, 0.5), (1.2, A), "payload, adapter,\nseparation ring")
    _callout(ax, (2.95, 0.62), (2.9, B), "AVIONICS BAY: flight computer,\nIMUs, star trackers, telemetry")
    _callout(ax, (3.85, 0.75), (4.4, A), "kick stage: pressure-fed\nengine, jets (6.13)")
    _callout(ax, (6.6, 0.6), (5.9, B), "helium bottle in the LOX\n(tank pressure)")
    _callout(ax, (7.6, -0.3), (7.4, A), "prevalve, regulator (R)")
    _callout(ax, (9.3, 0.25), (9.0, B), "pump-fed vacuum engine,\ngimballed (TVC)")
    _callout(ax, (9.75, 1.05), (10.6, A), "cold-gas jets: bottle,\nlatch valves, 4 pods")
    _callout(ax, (13.0, 0.55), (12.7, B), "helium bottles, submerged in the\nliquid oxygen (cold = more gas per litre)")
    _callout(ax, (15.6, 0.1), (15.0, A), "regulator: keeps\ntank pressure")
    _callout(ax, (17.0, -0.22), (16.9, B), "LOX feedline runs through\nthe kerosene tank (tunnel)")
    _callout(ax, (19.0, 0.65), (19.3, A), "9 pump-fed engines\n(3 drawn), gimballed")
    _callout(ax, (4.95, -0.6), (4.4, a_), "stage avionics: engine control,\npower, flight termination")
    _callout(ax, (5.45, -0.95), (6.6, b_), "vent / relief valves\non every tank")
    _callout(ax, (9.1, -0.62), (8.4, a_), "battery packs (electric pumps)\nor gas generator (turbopumps)")
    _callout(ax, (10.3, -0.93), (10.3, b_), "data bus, through the\nseparation connectors")
    _callout(ax, (10.6, -0.5), (11.6, a_), "interstage: hides stage 2's\nnozzle, carries the load")
    _callout(ax, (14.0, -1.45), (14.1, b_), "fill / drain lines\n(ground side)")
    _callout(ax, (15.6, 0.9), (15.2, a_), "intertank (dry): regulator,\nwiring, pipes")
    _callout(ax, (18.6, -1.45), (17.9, b_), "T-0 umbilical: power,\ndata, propellant, gas")
    _callout(ax, (18.65, -0.88), (19.4, a_), "stage-1 avionics: engine\ncontrollers, batteries")
    # legend
    lx, ly = 0.0, -2.55
    for i, (c, lab, ls) in enumerate(((LOX, "liquid oxygen", "-"), (RP1, "kerosene", "-"), (GAS, "helium / cold gas", "-"),
                                      (INK, "data bus", (0, (2, 1.5))))):
        ax.plot([lx, lx + 0.45], [ly - 0.3 * i] * 2, color=c, lw=2.4 if i < 3 else 1.0, ls=ls)
        ax.text(lx + 0.55, ly - 0.3 * i, lab, fontsize=8.3, color=INK, va="center")
    _valve(ax, 2.2, -3.45)
    ax.text(2.4, -3.45, "valve", fontsize=8.3, color=INK, va="center")
    ax.add_patch(Circle((2.2, -3.75), 0.11, fc="white", ec=INK, lw=1.0))
    ax.text(2.2, -3.75, "P", fontsize=6, ha="center", va="center")
    ax.text(2.4, -3.75, "pump", fontsize=8.3, color=INK, va="center")
    ax.text(5.5, -3.75, "not to scale (diameter ×1.7)", fontsize=8, color=INK2, va="center")
    fig.savefig(path, dpi=105, bbox_inches="tight", pad_inches=0.05)
    plt.close(fig)


# ---------------------------------------------------------------------------------------------------------------
# 2. Avionics block diagram (2D)

MOD_FC, MOD_EC = "#dbe9fa", BLUE          # modelled in launchsim: tinted fill, blue edge


def _blk(ax, x, y, w, h, text, modelled, fs=8.3, bold=False):
    ax.add_patch(FancyBboxPatch((x - w / 2, y - h / 2), w, h, boxstyle="round,pad=0,rounding_size=0.08",
                                fc=MOD_FC if modelled else "white", ec=MOD_EC if modelled else INK2,
                                lw=1.3 if modelled else 1.0, ls="-" if modelled else (0, (3, 2)), zorder=3))
    ax.text(x, y, text, fontsize=fs, color=INK, ha="center", va="center", zorder=4, linespacing=1.1,
            weight="bold" if bold else "normal")


def _arrow(ax, p, q, color=INK2, ls="-", lw=1.1, both=False):
    ax.annotate("", xy=q, xytext=p, arrowprops=dict(arrowstyle="<|-|>" if both else "-|>", color=color, lw=lw,
                                                     ls=ls, shrinkA=0, shrinkB=0, mutation_scale=9), zorder=2)


def diagram_avionics(path):
    fig, ax = plt.subplots(figsize=(15, 9.2))
    ax.set_xlim(0, 15)
    ax.set_ylim(0, 9.2)
    ax.axis("off")
    # column titles
    for x, t in ((1.9, "SENSORS"), (7.5, "FLIGHT COMPUTER"), (13.1, "ACTUATORS")):
        ax.text(x, 8.85, t, fontsize=10, color=INK, ha="center", weight="bold")
    # sensors
    sens = [("IMUs A, B, C\n(rates, specific force)", True), ("star trackers A, B\n(attitude vs stars)", True),
            ("GNSS receiver\n(position, velocity)", False), ("pressure, temperature,\nlevel transducers", False),
            ("valve and gimbal\nposition feedback", False), ("separation switches,\nbreakwires", False)]
    ys = np.linspace(7.85, 3.35, len(sens))
    for (t, m), y in zip(sens, ys):
        _blk(ax, 1.9, y, 3.0, 0.68, t, m)
        _arrow(ax, (3.4, y), (4.6, y if abs(y - 5.6) < 2.4 else (6.9 if y > 5.6 else 3.9)))
    # flight computer (big box with the software inside)
    ax.add_patch(FancyBboxPatch((4.6, 3.0), 5.8, 5.4, boxstyle="round,pad=0,rounding_size=0.12", fc="white",
                                ec=BLUE, lw=1.6, zorder=1))
    soft = [("sensor processing", "lv_sp", 7.75), ("navigation (Kalman filter)", "lv_nav", 7.05),
            ("guidance (PEG)", "lv_gnc", 6.35), ("attitude, throttle control", "lv_gnc", 5.65),
            ("jet selection, pulse modulation", "lv_rcs", 4.95), ("sequencer (flight modes, events)", "lv_gnc", 4.25)]
    for t, f, y in soft:
        _blk(ax, 6.95, y, 3.9, 0.55, "%s   (%s)" % (t, f), True, fs=8.3)
    _blk(ax, 9.65, 6.0, 1.05, 3.85, "FDIR\n\nunit checks,\nvote,\nselection,\ntracker and\njet arbitration\n\n(lv_fdir,\nlv_rcs)", True, fs=7.6)
    for (_, _, y1), (_, _, y2) in zip(soft[:-1], soft[1:]):
        _arrow(ax, (6.95, y1 - 0.28), (6.95, y2 + 0.28))
    ax.text(7.5, 3.38, "mission data load: mountings, pulse weights, jet layout, launch epoch, target", fontsize=7.6,
            color=INK2, ha="center", va="center")
    ax.text(7.5, 3.12, "real vehicles: 2-3 redundant computers voting (not modelled)", fontsize=7.6, color=INK2,
            ha="center", va="center", style="italic")
    # actuators
    act = [("engine controllers\n(stage 1 x9, stage 2, kick)", True), ("TVC actuators\n(engine gimbals)", True),
           ("jet valve drivers,\npod latch valves", True), ("pyrotechnics: stage, fairing,\npayload separation", True),
           ("prevalves, pressurization,\nvent valves", False), ("payload interface\n(power, signals)", False)]
    for (t, m), y in zip(act, ys):
        _blk(ax, 13.1, y, 3.0, 0.68, t, m)
        _arrow(ax, (10.4, y if abs(y - 5.6) < 2.4 else (6.9 if y > 5.6 else 3.9)), (11.6, y))
    # telemetry (top)
    # bottom row: power, umbilical, telemetry, flight termination
    _blk(ax, 1.9, 1.75, 3.0, 0.9, "batteries ->\npower distribution unit\n(switches, fuses)", False)
    _blk(ax, 5.6, 1.75, 2.9, 0.9, "T-0 umbilical:\nground power, data,\nlaunch control", False)
    _blk(ax, 9.4, 1.75, 3.0, 0.9, "telemetry: encoder ->\ntransmitter -> antennas\n-> ground stations", False)
    _blk(ax, 13.1, 1.75, 3.0, 0.9, "FLIGHT TERMINATION\nindependent receivers or\nautonomous unit, own battery", False, bold=False)
    _arrow(ax, (1.9, 2.2), (1.9, 3.0), color=INK2, ls=(0, (2, 2)))                 # power to sensors
    _arrow(ax, (3.4, 1.9), (4.6, 3.3), color=INK2, ls=(0, (2, 2)))                 # power to computer
    _arrow(ax, (5.6, 2.2), (5.6, 3.0), both=True)                                  # umbilical <-> computer
    _arrow(ax, (8.6, 3.0), (9.0, 2.2))                                             # computer -> telemetry
    ax.text(13.1, 0.95, "kept separate from the flight computer on purpose:\nit must work when everything else has failed",
            fontsize=7.6, color=INK2, ha="center", va="center", style="italic")
    ax.text(1.9, 0.95, "dashed: power (it feeds every box)", fontsize=7.6, color=INK2, ha="center", va="center", style="italic")
    # legend
    _blk(ax, 5.25, 0.45, 1.6, 0.42, "modelled", True, fs=8)
    _blk(ax, 7.05, 0.45, 1.6, 0.42, "not modelled", False, fs=8)
    fig.savefig(path, dpi=110, bbox_inches="tight", pad_inches=0.05)
    plt.close(fig)


# ---------------------------------------------------------------------------------------------------------------
# 3D helpers: surfaces of revolution about the vehicle's x axis (station from the nose), drawn along the page

RT = 0.57                       # tank radius inside the 0.6 m skin
DOME = RT / math.sqrt(2.0)      # elliptical dome height (the classic sqrt(2) ratio)


def tank_length(volume):
    """length of a barrel + two elliptical domes holding volume [m3]"""
    v_domes = 2 * (2.0 / 3.0) * math.pi * RT ** 2 * DOME
    return (volume - v_domes) / (math.pi * RT ** 2) + 2 * DOME


def rev(ax, x, r, color, alpha, th0=0.0, th1=2 * math.pi, n=48, edge=None, lw=0.6):
    """surface of revolution r(x); y = r sin(th), z = r cos(th)"""
    th = np.linspace(th0, th1, n)
    X, T = np.meshgrid(np.asarray(x, float), th)
    Rr = np.meshgrid(np.asarray(r, float), th)[0]
    ax.plot_surface(X, Rr * np.sin(T), Rr * np.cos(T), color=color, alpha=alpha, linewidth=0, shade=True,
                    antialiased=True)
    if edge:
        for xi, ri in ((x[0], r[0]), (x[-1], r[-1])):
            if ri > 0.01:
                ax.plot(np.full_like(th, xi), ri * np.sin(th), ri * np.cos(th), color=edge, lw=lw)


def tank_profile(x0, L, n=60):
    x = np.linspace(x0, x0 + L, n)
    r = np.full_like(x, RT)
    a = x < x0 + DOME
    r[a] = RT * np.sqrt(np.clip(1 - ((x0 + DOME - x[a]) / DOME) ** 2, 0, 1))
    b = x > x0 + L - DOME
    r[b] = RT * np.sqrt(np.clip(1 - ((x[b] - (x0 + L - DOME)) / DOME) ** 2, 0, 1))
    return x, r


def common_tank(ax, x0, v_fwd, v_aft, c_fwd, c_aft, alpha=0.42):
    """two propellants in one barrel, split by a common bulkhead (an elliptical dome bulging aft into the aft
    tank); returns (x0, x_bulkhead, x1)"""
    A = math.pi * RT ** 2
    vd = (2.0 / 3.0) * math.pi * RT ** 2 * DOME
    lf = (v_fwd - 2 * vd) / A                # forward tank: fwd dome + barrel + the bulkhead's bulge
    la = v_aft / A                           # aft tank: barrel - bulge + aft dome
    xb = x0 + DOME + lf
    x1 = xb + la + DOME
    x, r = tank_profile(x0, x1 - x0, n=90)
    f = x <= xb
    rev(ax, x[f], r[f], c_fwd, alpha)
    rev(ax, x[~f], r[~f], c_aft, alpha)
    rr = np.linspace(0, RT, 14)
    xc = xb + DOME * np.sqrt(1 - (rr / RT) ** 2)
    rev(ax, xc, rr, c_fwd, 0.55)             # the common bulkhead
    return x0, xb, x1


def label3(ax, p, q, text, ha="center", fs=8.5):
    ax.plot(*np.array([p, q]).T, color=INK2, lw=0.7)
    ax.text(*q, text, fontsize=fs, color=INK, ha=ha, va="bottom" if q[2] > p[2] else "top", linespacing=1.05)


STATIONS = {}


def layout():
    """stations [m from the nose] from the propellant volumes (densities 1141 and 810 kg/m3)"""
    A = math.pi * RT ** 2
    vd = (2.0 / 3.0) * math.pi * RT ** 2 * DOME

    def common(x0, v_fwd, v_aft):
        xb = x0 + DOME + (v_fwd - 2 * vd) / A
        return x0, xb, xb + v_aft / A + DOME
    st = {"payload": (1.0, 2.0), "kick": (2.0, 3.2), "s2_fwd": (3.2, 3.45)}
    a, b, c = common(3.45, 1518 / 1141.0, 632 / 810.0)
    st["s2_lox"], st["s2_rp1"] = (a, b), (b, c)
    st["s2_aft"] = (c, c + 0.32)
    st["inter"] = (st["s2_aft"][1], st["s2_aft"][1] + 1.15)
    st["s1_fwd"] = (st["inter"][1], st["inter"][1] + 0.2)
    a, b, c = common(st["s1_fwd"][1], 6529 / 1141.0, 2721 / 810.0)
    st["s1_lox"], st["s1_rp1"] = (a, b), (b, c)
    st["s1_eng"] = (c, 18.0)
    STATIONS.update(st)
    return st


# ---------------------------------------------------------------------------------------------------------------
# 3. The stack, cut away (3D)

def _stack_ax(fig, pos, xr):
    ax = fig.add_axes([0, 0, 1, 1], projection="3d")
    yr, zr = (-0.9, 0.9), (-1.75, 1.95)
    ax.set_xlim(*xr), ax.set_ylim(*yr), ax.set_zlim(*zr)
    ax.set_box_aspect((xr[1] - xr[0], yr[1] - yr[0], zr[1] - zr[0]), zoom=1.0)
    ax.set_proj_type("ortho")
    ax.view_init(elev=16, azim=-84)
    ax.set_axis_off()
    return ax


def _grab(fig, pad=12):
    """the figure as an RGB array, cropped to its non-white content"""
    fig.canvas.draw()
    img = np.asarray(fig.canvas.buffer_rgba())[:, :, :3].copy()
    plt.close(fig)
    ink = np.where(img.min(axis=2) < 245)
    r0, r1 = max(ink[0].min() - pad, 0), min(ink[0].max() + pad, img.shape[0])
    c0, c1 = max(ink[1].min() - pad, 0), min(ink[1].max() + pad, img.shape[1])
    return img[r0:r1, c0:c1]


def _stack_rows(path, rows):
    w = max(r.shape[1] for r in rows)
    out = [np.pad(r, ((0, 0), (0, w - r.shape[1]), (0, 0)), constant_values=255) for r in rows]
    plt.imsave(path, np.vstack(out))


def sketch_stack(path):
    st = layout()
    rows = []
    fig = plt.figure(figsize=(13, 13), dpi=100)
    far = (0.0, math.pi)                      # skin drawn on the far half only (y > 0): the near half is cut away
    T, Bt = 1.0, -0.95
    # ---- upper part: fairing, payload, kick stage, stage 2, interstage (0 - 7.26 m)
    ax = _stack_ax(fig, 211, (-0.2, 7.6))
    xo = np.linspace(0.02, 1.5, 30)
    rev(ax, xo, 0.6 * np.sqrt(1 - (1 - xo / 1.5) ** 2), STRUCT, 0.22, *far)
    rev(ax, [1.5, 3.2], [0.6, 0.6], STRUCT, 0.2, *far, edge=INK2)
    rev(ax, [1.0, 2.0], [0.42, 0.42], "#c9c9c9", 0.55, edge=INK2)                   # payload
    rev(ax, [2.0, 2.15], [0.45, 0.55], STRUCT, 0.5)                                  # adapter + separation ring
    for zz, c in ((0.25, RP1), (-0.25, LOX)):                                        # kick-stage tanks
        u, v = np.mgrid[0:2 * np.pi:20j, 0:np.pi:12j]
        ax.plot_surface(2.75 + 0.22 * np.cos(u) * np.sin(v), 0.22 * np.sin(u) * np.sin(v), zz + 0.22 * np.cos(v),
                        color=c, alpha=0.6, linewidth=0)
    ax.plot_surface(*np.array([[[2.3, 2.3], [2.55, 2.55]], [[-0.3, 0.3], [-0.3, 0.3]], [[0, 0], [0, 0]]]),
                    color="#9a9a9a", alpha=0.8)                                       # avionics plate
    rev(ax, [3.1, 3.45], [0.05, 0.17], EARTH, 0.95)                                   # kick engine
    common_tank(ax, st["s2_lox"][0], 1518 / 1141.0, 632 / 810.0, LOX, RP1)
    rev(ax, [st["s2_fwd"][0], st["s2_aft"][1]], [0.6, 0.6], STRUCT, 0.16, *far, edge=INK2)
    x0 = st["s2_aft"][0] - 0.05
    rev(ax, [st["s2_lox"][1] + DOME, x0], [0.045, 0.045], LOX, 0.9)
    rev(ax, [x0, x0 + 0.25], [0.12, 0.12], EARTH, 0.95)                               # pump + chamber
    rev(ax, [x0 + 0.25, x0 + 1.25], [0.1, 0.38], EARTH, 0.65, edge=INK2)               # vacuum nozzle
    rev(ax, list(st["inter"]), [0.6, 0.6], STRUCT, 0.22, *far, edge=INK2)
    label3(ax, (0.7, 0, 0.45), (0.5, 0, T), "fairing (cut away)")
    label3(ax, (1.5, 0, 0.42), (1.5, 0, T + 0.45), "payload")
    label3(ax, (2.1, 0, -0.5), (1.6, 0, Bt), "adapter,\nseparation ring")
    label3(ax, (2.75, 0, 0.47), (2.9, 0, T), "kick stage: tanks,\nengine, jets")
    label3(ax, (2.42, 0, -0.1), (2.75, 0, Bt - 0.45), "avionics plate\n(IMUs, trackers)")
    label3(ax, (3.3, 0, -0.6), (3.7, 0, Bt), "fairing base:\nseparation joint")
    label3(ax, (4.0, 0, 0.57), (4.1, 0, T + 0.45), "stage-2 liquid oxygen")
    label3(ax, (4.8, 0, -0.3), (5.0, 0, Bt - 0.45), "common bulkhead")
    label3(ax, (5.3, 0, 0.57), (5.7, 0, T), "stage-2 kerosene")
    label3(ax, (6.5, 0, -0.3), (6.2, 0, Bt), "vacuum nozzle,\ninside the interstage")
    label3(ax, (6.9, 0, 0.6), (7.0, 0, T + 0.45), "interstage")
    ax.text(-0.2, 0, 1.75, "Upper part (0-7.3 m from the nose)", fontsize=11, color=INK, weight="bold")
    rows.append(_grab(fig))
    # ---- stage 1 (7.26 - 18 m)
    k = (18.4 - 7.0) / 7.8                   # same scale as the upper row
    fig = plt.figure(figsize=(13 * k, 13 * k), dpi=100)
    ax = _stack_ax(fig, 212, (7.0, 18.4))
    rev(ax, [st["s1_fwd"][0], 18.0], [0.6, 0.6], STRUCT, 0.13, *far, edge=INK2)
    rev(ax, [st["s1_fwd"][0], st["s1_fwd"][0] + 0.06], [0.62, 0.62], "#9a9a9a", 0.7)   # separation ring
    common_tank(ax, st["s1_lox"][0], 6529 / 1141.0, 2721 / 810.0, LOX, RP1)
    for xx in (st["s1_lox"][0] + 1.4, st["s1_lox"][0] + 2.8):
        for yy in (0.24, -0.24):
            u, v = np.mgrid[0:2 * np.pi:16j, 0:np.pi:10j]
            ax.plot_surface(xx + 0.32 * np.cos(u) * np.sin(v), yy + 0.17 * np.sin(u) * np.sin(v), 0.3 + 0.17 * np.cos(v),
                            color=GAS, alpha=0.8, linewidth=0)
    rev(ax, [st["s1_lox"][1] + DOME, st["s1_eng"][0] + 0.25], [0.06, 0.06], LOX, 0.95)  # downcomer
    xe = st["s1_eng"][0]
    rev(ax, [xe + 0.2, xe + 0.27], [0.55, 0.55], "#9a9a9a", 0.8)                      # thrust plate
    for k in range(9):
        a_ = 2 * math.pi * (k - 1) / 8
        yy, zz = (0.0, 0.0) if k == 0 else (0.38 * math.sin(a_), 0.38 * math.cos(a_))
        th = np.linspace(0, 2 * np.pi, 20)
        X, Tt = np.meshgrid(np.array([xe + 0.35, xe + 0.75, xe + 1.38]), th)
        Rr = np.meshgrid(np.array([0.065, 0.045, 0.095]), th)[0]
        ax.plot_surface(X, yy + Rr * np.sin(Tt), zz + Rr * np.cos(Tt), color="#8c8c8c", alpha=0.85, linewidth=0)
    label3(ax, (st["s1_fwd"][0] + 0.05, 0, 0.6), (7.6, 0, T), "stage separation ring")
    c = sum(st["s1_lox"]) / 2
    label3(ax, (c, 0, 0.57), (c, 0, T), "stage-1 liquid oxygen: 6.5 t, 5.5 m of tank")
    label3(ax, (st["s1_lox"][0] + 1.4, 0, 0.3), (st["s1_lox"][0] + 1.3, 0, Bt), "helium bottles, in the LOX")
    label3(ax, (st["s1_lox"][1] + 0.25, 0, -0.4), (st["s1_lox"][1] - 0.2, 0, Bt), "common bulkhead")
    c = sum(st["s1_rp1"]) / 2
    label3(ax, (c, 0, 0.57), (c, 0, T), "stage-1 kerosene: 2.7 t")
    label3(ax, (c + 0.6, 0, -0.06), (c + 1.1, 0, Bt), "LOX downcomer through the kerosene")
    label3(ax, (xe + 0.23, 0, 0.55), (xe + 0.3, 0, T + 0.45), "thrust plate")
    label3(ax, (17.6, 0, 0.42), (17.6, 0, T), "9 engines")
    ax.text(7.0, 0, 1.75, "Stage 1 (7.3-18 m)", fontsize=11, color=INK, weight="bold")
    rows.append(_grab(fig))
    _stack_rows(path, rows)


# ---------------------------------------------------------------------------------------------------------------
# 4. Making a metal tank (3D, four steps)

def iso_lines(W, H, d):
    """isogrid rib lines (three families at 0, 60, 120 deg) clipped to the rectangle [0, W] x [0, H]"""
    lines = []
    for ang in (0.0, math.pi / 3, 2 * math.pi / 3):
        t = np.array([math.cos(ang), math.sin(ang)])
        nrm = np.array([-t[1], t[0]])
        cs = [c @ nrm for c in ((0, 0), (W, 0), (0, H), (W, H))]
        for off in np.arange(math.floor(min(cs) / d) * d, max(cs) + 1e-9, d):
            p0 = off * nrm
            ss = np.linspace(-3 * (W + H), 3 * (W + H), 1200)
            pts = p0[None, :] + ss[:, None] * t[None, :]
            k = (pts[:, 0] >= 0) & (pts[:, 0] <= W) & (pts[:, 1] >= 0) & (pts[:, 1] <= H)
            if k.sum() > 2:
                lines.append(pts[k])
    return lines


def _setup3(ax, lim, elev, azim, c=(0, 0, 0)):
    ax.set_box_aspect((1, 1, 1))
    for f, ci in zip((ax.set_xlim, ax.set_ylim, ax.set_zlim), c):
        f(ci - lim, ci + lim)
    ax.view_init(elev=elev, azim=azim)
    ax.set_proj_type("ortho")
    ax.set_axis_off()


def sketch_metal_tank(path):
    fig = plt.figure(figsize=(13, 10.5))
    W, H, D = 1.9, 1.2, 0.2              # panel arc length, height, rib spacing (schematic: ribs ~10x real size)
    Rb = 0.6
    # 1: flat plate, ribs left standing, pockets machined out
    ax = fig.add_subplot(221, projection="3d")
    _setup3(ax, 1.05, 32, -58, (W / 2, H / 2, 0))
    t = 0.08
    for z in (0.0, t):
        ax.plot_surface(*np.meshgrid([0, W], [0, H]), np.full((2, 2), z), color=STRUCT, alpha=0.35 if z else 0.55,
                        linewidth=0)
    for xs, ys in (([0, W], [0, 0]), ([0, W], [H, H]), ([0, 0], [0, H]), ([W, W], [0, H])):
        for z in (0.0, t):
            ax.plot(xs, ys, [z, z], color=INK2, lw=0.8)
    for L in iso_lines(W, H, D):
        k = L[:, 0] < 1.25                   # machined part (left), still solid on the right
        if k.sum() > 1:
            ax.plot(L[k, 0], L[k, 1], np.full(k.sum(), t), color=INK, lw=1.3)
    th = np.linspace(0, 2 * np.pi, 30)
    X, Z = np.meshgrid(th, [t + 0.02, t + 0.6])
    ax.plot_surface(1.32 + 0.06 * np.cos(X), 0.6 + 0.06 * np.sin(X), Z, color="#8c8c8c", alpha=0.9, linewidth=0)
    ax.plot_surface(1.32 + 0.12 * np.cos(X), 0.6 + 0.12 * np.sin(X), Z + 0.6, color="#5f5f5f", alpha=0.9, linewidth=0)
    ax.text(1.5, 0.6, 1.0, "milling cutter", fontsize=9.5, color=INK)
    ax.text(0.0, -0.9, -0.35, "ribs left standing, pockets cut down\nto a thin skin (~90 % of the plate removed)",
            fontsize=9, color=INK)
    ax.text2D(0.02, 0.95, "1  Machine the grid into a flat plate", transform=ax.transAxes, fontsize=11, color=INK,
              weight="bold")
    # 2: formed panel (a 120 deg sector)

    def cyl(u, v, r=Rb):
        a = u / Rb
        return r * np.sin(a), v, -r * np.cos(a)
    ax = fig.add_subplot(222, projection="3d")
    _setup3(ax, 0.85, 22, -62, (0, H / 2, -0.2))
    U, V = np.meshgrid(np.linspace(-W / 2, W / 2, 40), [0, H])
    ax.plot_surface(*cyl(U, V), color=STRUCT, alpha=0.45, linewidth=0)
    for L in iso_lines(W, H, D):
        x, y, z = cyl(L[:, 0] - W / 2, L[:, 1], Rb - 0.01)
        ax.plot(x, y, z, color=INK, lw=1.1)
    ax.text(0.0, H / 2, 0.35, "formed to the tank radius\n(rolled or brake-formed,\nribs on the inside)",
            fontsize=9, color=INK, ha="center")
    ax.text2D(0.02, 0.95, "2  Form it to the radius", transform=ax.transAxes, fontsize=11, color=INK, weight="bold")
    # 3: three panels welded into a barrel
    ax = fig.add_subplot(223, projection="3d")
    _setup3(ax, 0.9, 20, -28, (0, H / 2, 0))
    thb = np.linspace(0, 2 * np.pi, 90)
    X, Yb = np.meshgrid(thb, [0, H])
    ax.plot_surface(Rb * np.sin(X), Yb, Rb * np.cos(X), color=STRUCT, alpha=0.38, linewidth=0)
    for a0 in (math.radians(-60), math.radians(60), math.radians(180)):
        ax.plot([Rb * math.sin(a0)] * 2, [0, H], [Rb * math.cos(a0)] * 2, color=ORANGE, lw=3.0)
    for yy in (0, H):
        ax.plot(Rb * np.sin(thb), np.full_like(thb, yy), Rb * np.cos(thb), color=INK2, lw=0.8)
    a0 = math.radians(-60)
    px, pz = (Rb + 0.02) * math.sin(a0), (Rb + 0.02) * math.cos(a0)
    nx, nz = math.sin(a0), math.cos(a0)
    sh = np.linspace(0, 0.35, 2)
    X, Th = np.meshgrid(sh, np.linspace(0, 2 * np.pi, 24))
    e1 = np.array([0, 1, 0])
    e2 = np.cross([nx, 0, nz], e1)
    for r_, s0, s1, col in ((0.03, 0.0, 0.06, "#5f5f5f"), (0.09, 0.06, 0.4, "#8c8c8c")):
        S, T = np.meshgrid([s0, s1], np.linspace(0, 2 * np.pi, 24))
        ax.plot_surface(px + S * nx + r_ * (np.cos(T) * e1[0] + np.sin(T) * e2[0]),
                        0.55 + S * 0 + r_ * (np.cos(T) * e1[1] + np.sin(T) * e2[1]),
                        pz + S * nz + r_ * (np.cos(T) * e1[2] + np.sin(T) * e2[2]), color=col, alpha=0.95, linewidth=0)
    ax.text(px + 0.45 * nx, 0.55, pz + 0.45 * nz + 0.08, "friction-stir\nwelding tool", fontsize=9, color=INK)
    ax.text(0.0, 0.9, -0.95, "three panels; the seams (orange) are friction-stir welded:\nthe tool stirs the "
            "metal hot but solid, nothing melts", fontsize=9, color=INK, ha="center")
    ax.text2D(0.02, 0.95, "3  Weld the panels into a barrel", transform=ax.transAxes, fontsize=11, color=INK,
              weight="bold")
    # 4: tank: barrel + Y-rings + domes made of gores, circumferential welds
    ax = fig.add_subplot(224, projection="3d")
    _setup3(ax, 1.05, 22, -20, (0, 0, 0))
    Lb = 1.1
    X, Yb = np.meshgrid(thb, [-Lb / 2, Lb / 2])
    ax.plot_surface(Rb * np.sin(X), Yb, Rb * np.cos(X), color=STRUCT, alpha=0.32, linewidth=0)
    hd = Rb / math.sqrt(2)
    for sgn in (1, -1):
        ph = np.linspace(0, math.pi / 2, 16)
        P, T = np.meshgrid(ph, thb)
        ax.plot_surface(Rb * np.cos(P) * np.sin(T), sgn * (Lb / 2 + 0.08 + hd * np.sin(P)), Rb * np.cos(P) * np.cos(T),
                        color="#a9a9a9", alpha=0.6, linewidth=0)
        for k in range(8):                                                 # gore seams
            a_ = 2 * math.pi * k / 8
            ax.plot(Rb * np.cos(ph[:12]) * math.sin(a_), sgn * (Lb / 2 + 0.08 + hd * np.sin(ph[:12])),
                    Rb * np.cos(ph[:12]) * math.cos(a_), color=ORANGE, lw=1.3)
        ax.plot((Rb * 0.42) * np.sin(thb), np.full_like(thb, sgn * (Lb / 2 + 0.08 + hd * math.sin(ph[11]))),
                (Rb * 0.42) * np.cos(thb), color=ORANGE, lw=1.6)              # polar cap weld
        Y0 = sgn * (Lb / 2 + 0.04)
        X2, Y2 = np.meshgrid(thb, [Y0 - 0.04, Y0 + 0.04])
        ax.plot_surface((Rb + 0.015) * np.sin(X2), Y2, (Rb + 0.015) * np.cos(X2), color="#7a7a7a", alpha=0.9,
                        linewidth=0)
        for yy in (Y0 - 0.04, Y0 + 0.04):
            ax.plot(Rb * np.sin(thb), np.full_like(thb, yy), Rb * np.cos(thb), color=ORANGE, lw=1.8)
        X3, Y3 = np.meshgrid(thb, [Y0, Y0 + sgn * 0.3])                     # skirt continuing from the Y-ring
        ax.plot_surface(Rb * np.sin(X3), Y3, Rb * np.cos(X3), color=STRUCT, alpha=0.12, linewidth=0)
    ax.text(0.0, 0.35, 0.95, "dome: gores (petals) stretch-formed\nand welded, plus a polar cap\n(or spun in one piece)",
            fontsize=9, color=INK, ha="center")
    ax.text(0.0, -Lb / 2 - 0.1, -0.95, "Y-ring: where dome,\nbarrel and skirt meet", fontsize=9, color=INK, ha="center")
    ax.plot([0, 0], [-Lb / 2 - 0.04] * 2, [-0.62, -0.8], color=INK2, lw=0.7)
    ax.text(0.0, 0.3, -1.25, "every orange line is a weld; each one is inspected", fontsize=9, color=INK, ha="center")
    ax.text2D(0.02, 0.95, "4  Weld on Y-rings and domes: a tank", transform=ax.transAxes, fontsize=11, color=INK,
              weight="bold")
    fig.subplots_adjust(left=0, right=1, top=0.98, bottom=0.0, wspace=0.0, hspace=0.02)
    fig.savefig(path, dpi=110, bbox_inches="tight", pad_inches=0.05)
    plt.close(fig)


# ---------------------------------------------------------------------------------------------------------------
# 5. A composite barrel on its mandrel (3D)

def sketch_composite(path):
    fig = plt.figure(figsize=(13, 6.2))
    Rm, Lm = 0.6, 2.2
    ax = fig.add_subplot(121, projection="3d")
    _setup3(ax, 1.25, 20, -60, (0, 0, 0))
    th = np.linspace(0, 2 * np.pi, 80)
    X, T = np.meshgrid([-Lm / 2, Lm / 2], th)
    ax.plot_surface(X, Rm * np.sin(T), Rm * np.cos(T), color="#d7d7d7", alpha=0.55, linewidth=0)     # mandrel
    ax.plot([-Lm / 2 - 0.45, Lm / 2 + 0.45], [0, 0], [0, 0], color=INK2, lw=3)                   # shaft
    # tows laid at +45 and -45 deg over the left part (done), one band being laid now
    xs = np.linspace(-Lm / 2, 0.15, 60)
    for sgn, col in ((1, "#3b3b3b"), (-1, "#6a6a6a")):
        for k in range(18):
            a0 = 2 * np.pi * k / 18
            a = a0 + sgn * xs / Rm               # 45 deg helix: d(angle)/dx = 1/R
            ax.plot(xs, (Rm + 0.012) * np.sin(a), (Rm + 0.012) * np.cos(a), color=col, lw=1.1)
    # the band in progress, with the placement head
    xb = np.linspace(0.15, 0.55, 20)
    a = -0.35 + xb / Rm
    for w in (-0.04, 0.0, 0.04):
        ax.plot(xb, (Rm + 0.02) * np.sin(a + w), (Rm + 0.02) * np.cos(a + w), color=BLUE, lw=2.2)
    hx, ha_ = 0.55, -0.35 + 0.55 / Rm
    hy, hz = (Rm + 0.08) * math.sin(ha_), (Rm + 0.08) * math.cos(ha_)
    u = np.linspace(0, 2 * np.pi, 20)
    S, U = np.meshgrid([-0.12, 0.12], u)
    ax.plot_surface(hx + S, hy + 0.05 * np.cos(U) * math.cos(ha_), hz - 0.05 * np.cos(U) * math.sin(ha_) + 0.05 * np.sin(U) * 0,
                    color="#4d4d4d", alpha=0.9, linewidth=0)                               # compaction roller
    ny, nz = math.sin(ha_), math.cos(ha_)
    for d in ((0.0, 0.0), ):
        ax.plot([hx, hx + 0.1], [hy, hy + 0.55 * ny], [hz, hz + 0.55 * nz], color="#4d4d4d", lw=9)       # head
        ax.plot([hx + 0.1, hx + 0.6], [hy + 0.55 * ny, hy + 0.9 * ny], [hz + 0.55 * nz, hz + 1.0 * nz], color="#7a7a7a", lw=6)   # arm
    ax.text(hx + 0.55, hy + 0.9 * ny, hz + 1.12 * nz, "fibre-placement head\non a robot arm", fontsize=9, color=INK, ha="right")
    ax.text(-0.3, 0, -1.3, "mandrel turns; the head lays bands of pre-impregnated\ncarbon tows, ply after ply, at set angles",
            fontsize=9, color=INK, ha="center")
    ax.text(1.3, 0, -0.72, "bare mandrel\n(removed after cure)", fontsize=9, color=INK, ha="center")
    ax.text2D(0.02, 0.95, "Laying up a barrel", transform=ax.transAxes, fontsize=11, color=INK, weight="bold")
    # exploded ply stack
    ax = fig.add_subplot(122, projection="3d")
    _setup3(ax, 0.95, 26, -55, (0.75, 0.5, 0.4))
    plies = [(0, "0°: along the vehicle\n(thrust, bending)"), (45, "+45°: shear, torsion"),
             (-45, "−45°"), (90, "90°: hoop (pressure)")]
    for i, (ang, lab) in enumerate(plies):
        z = 0.22 * i
        ax.plot_surface(*np.meshgrid([0, 1], [0, 1]), np.full((2, 2), z), color="#cfcfcf", alpha=0.6, linewidth=0)
        for xs_, ys_ in (([0, 1, 1, 0, 0], [0, 0, 1, 1, 0]),):
            ax.plot(xs_, ys_, [z] * 5, color=INK2, lw=0.7)
        t = np.array([math.cos(math.radians(ang)), math.sin(math.radians(ang))])
        n = np.array([-t[1], t[0]])
        for off in np.linspace(-1.5, 1.5, 22):
            ss = np.linspace(-2, 2, 400)
            pts = np.array([0.5, 0.5]) + off * n * 0.7 + ss[:, None] * t
            k = (pts[:, 0] >= 0) & (pts[:, 0] <= 1) & (pts[:, 1] >= 0) & (pts[:, 1] <= 1)
            if k.sum() > 2:
                ax.plot(pts[k, 0], pts[k, 1], np.full(k.sum(), z), color=INK, lw=0.8)
        ax.text(1.05, 0.75, z + 0.03, lab, fontsize=9, color=INK, va="center")
    ax.text(0.5, -0.35, -0.35, "a laminate: plies stacked at angles chosen for the loads\n(drawn apart; in the part they are 0.1-0.2 mm each)",
            fontsize=9, color=INK, ha="center")
    ax.text2D(0.02, 0.95, "What a laminate is", transform=ax.transAxes, fontsize=11, color=INK, weight="bold")
    fig.subplots_adjust(left=0, right=1, top=1, bottom=0, wspace=0.0)
    fig.savefig(path, dpi=110, bbox_inches="tight", pad_inches=0.05)
    plt.close(fig)


# ---------------------------------------------------------------------------------------------------------------
# 6. Stage 1's engine section (3D)

def sketch_engines(path):
    fig = plt.figure(figsize=(12, 9))
    ax = fig.add_subplot(projection="3d")
    _setup3(ax, 0.95, 18, -55, (0.0, 0.0, -0.1))
    th = np.linspace(0, 2 * np.pi, 80)
    R = 0.6
    # body axis vertical (z): the kerosene tank's aft dome at the top, the engines below

    def surf_z(z, r, color, alpha, cx=0.0, cy=0.0, half=False):
        t = np.linspace(0, math.pi, 40) + math.pi / 2 if half else th
        Z, T = np.meshgrid(z, t)
        Rr = np.meshgrid(r, t)[0]
        ax.plot_surface(cx + Rr * np.cos(T), cy + Rr * np.sin(T), Z, color=color, alpha=alpha, linewidth=0)
    ph = np.linspace(0, math.pi / 2, 15)
    surf_z(0.25 + 0.4 * np.cos(ph) * 0 + (R * 0.95 / math.sqrt(2)) * np.cos(ph), R * 0.95 * np.sin(ph), RP1, 0.35)   # aft dome
    surf_z([0.25, 0.7], [R * 0.95, R * 0.95], RP1, 0.2)
    surf_z([-0.65, 0.7], [R, R], STRUCT, 0.13, half=True)                                         # skirt (back half)
    ax.plot(R * np.cos(th), R * np.sin(th), np.full_like(th, -0.65), color=INK2, lw=0.8)
    # thrust plate with lightening holes look: a disc at z = 0
    rr = np.linspace(0, 0.57, 2)
    Rr, Tt = np.meshgrid(rr, th)
    ax.plot_surface(Rr * np.cos(Tt), Rr * np.sin(Tt), np.zeros_like(Rr), color="#9a9a9a", alpha=0.75, linewidth=0)
    for k in range(8):                                                                            # struts to the skirt
        a = 2 * math.pi * (k + 0.5) / 8
        ax.plot([0.55 * math.cos(a), R * math.cos(a)], [0.55 * math.sin(a), R * math.sin(a)], [0.0, 0.22], color=INK2, lw=2)
    # LOX downcomer and manifolds
    surf_z([0.0, 0.62], [0.06, 0.06], LOX, 0.95)
    ax.plot(0.3 * np.cos(th), 0.3 * np.sin(th), np.full_like(th, 0.07), color=LOX, lw=3.2)
    ax.plot(0.47 * np.cos(th), 0.47 * np.sin(th), np.full_like(th, 0.1), color=RP1, lw=3.2)
    # nine engines: gimbal block, pump, chamber, bell
    pos = [(0.0, 0.0)] + [(0.38 * math.cos(2 * math.pi * k / 8), 0.38 * math.sin(2 * math.pi * k / 8)) for k in range(8)]
    for cx, cy in pos:
        ax.plot([cx, cx], [cy, cy], [0.0, -0.05], color=INK, lw=4)                                 # gimbal
        surf_z([-0.05, -0.17], [0.045, 0.045], "#5f5f5f", 0.95, cx, cy)                           # pump + chamber
        zb = np.linspace(-0.17, -0.62, 10)
        rb = 0.03 + 0.065 * np.sqrt((-(zb + 0.17)) / 0.45)
        surf_z(zb, rb, "#9a9a9a", 0.85, cx, cy)                                                   # bell
    # labels
    def lab(p, q, t, ha="left"):
        ax.plot(*np.array([p, q]).T, color=INK2, lw=0.7)
        ax.text(*q, t, fontsize=9.5, color=INK, ha=ha, va="center")
    lab((0.3, 0.0, 0.5), (0.8, 0.0, 0.75), "kerosene tank, aft dome")
    lab((0.0, 0.06, 0.45), (-0.8, 0.0, 0.62), "LOX downcomer", ha="right")
    lab((0.3 * math.cos(2.4), 0.3 * math.sin(2.4), 0.07), (-0.8, 0.0, 0.3), "LOX manifold", ha="right")
    lab((0.47 * math.cos(0.6), 0.47 * math.sin(0.6), 0.1), (0.8, 0.0, 0.35), "kerosene manifold")
    lab((0.5, 0.1, 0.0), (0.8, 0.0, 0.05), "thrust plate: takes 9 thrusts,\nspreads them into the skirt")
    lab((0.38, 0.0, -0.05), (0.8, 0.0, -0.25), "gimbal (one per engine)")
    lab((-0.38, 0.0, -0.4), (-0.8, 0.0, -0.45), "printed chamber and\nnozzle, cooled by fuel\nflowing in its walls", ha="right")
    lab((0.42, -0.55, -0.6), (0.8, 0.0, -0.75), "aft skirt (back half)")
    ax.text2D(0.02, 0.96, "Stage 1's engine section: eight engines around one, on a thrust plate", transform=ax.transAxes,
              fontsize=11, color=INK, weight="bold")
    fig.savefig(path, dpi=110, bbox_inches="tight", pad_inches=0.05)
    plt.close(fig)


# ---------------------------------------------------------------------------------------------------------------
# 7-9. Bending and slosh (README 4.12)

def _flex():
    import sys
    sys.path.insert(0, os.path.join(HERE, "..", "lv"))
    import flex
    return flex


def _segments(prop1_frac=1.0):
    """the lift-off stack's mass distribution, as lv/flex.py builds it from JSBSim (README 4.1 masses)"""
    fl = _flex()
    seg = [(1.0, 2.0, 150.0), (0.0, 3.2, 50.0), (2.0, 3.2, 40.0), (2.4, 3.2, 20.0), (3.2, 6.1, 250.0),
           (6.1, 16.6, 0.67 * 950.0), (16.6, 18.0, 0.33 * 950.0)]
    for k, m in (("o1", 6529.0 * prop1_frac), ("f1", 2721.0 * prop1_frac), ("o2", 1518.0), ("f2", 632.0)):
        it, prop, s_aft, st = fl.TANKS[k]
        if m > 1:
            seg.append((s_aft - m / fl.RHO[prop] / fl.A_TANK, s_aft, m))
    return seg


def chart_modes(path):
    fl = _flex()
    S = fl.Structure()
    fig, axs = plt.subplots(1, 2, figsize=(13, 4.6), gridspec_kw={"width_ratios": [1.6, 1]})
    ax = axs[0]
    for frac, ls, lab in ((1.0, "-", "lift-off"), (0.05, (0, (4, 2)), "near burnout")):
        S.nodes, S.w, S.phi = S.solve_modes(_segments(frac))
        ss = np.linspace(0, 18, 300)
        ph = np.array([S.phi_at(x)[0] for x in ss])
        for i, c in ((0, BLUE), (1, ORANGE)):
            ax.plot(ss, ph[:, i] / np.abs(ph[:, i]).max(), color=c, lw=2, ls=ls,
                    label="mode %d, %s (%.1f Hz)" % (i + 1, lab, S.w[i] / 2 / math.pi))
    ax.axhline(0, color=STRUCT, lw=0.8)
    for x, t in ((fl.S_IMU, "IMU"), (18.0, "gimbal")):
        ax.axvline(x, color=INK2, lw=0.9, ls=":")
        ax.text(x + 0.15, 1.08, t, color=INK, fontsize=9)
    ax.set_xlabel("station from the nose [m]", color=INK)
    ax.set_ylabel("lateral deflection (normalized)", color=INK)
    ax.set_ylim(-1.15, 1.2)
    ax.legend(fontsize=8.5, frameon=False, loc="lower left", ncol=2)
    ax.set_title("Mode shapes of the stack, free-free", color=INK, fontsize=11, loc="left")
    ax = axs[1]
    fr = np.linspace(0, 1, 15)
    f1, f2 = [], []
    for x in fr:
        _, w, _ = S.solve_modes(_segments(x))
        f1.append(w[0] / 2 / math.pi)
        f2.append(w[1] / 2 / math.pi)
    m = fr * 9250
    ax.plot(m, f1, color=BLUE, lw=2)
    ax.plot(m, f2, color=ORANGE, lw=2)
    ax.text(8800, f1[-1] * 0 + f1[0] - 2.2, "mode 1", color=INK, fontsize=9)
    ax.text(8800, f2[0] + 1.5, "mode 2", color=INK, fontsize=9)
    ax.axhline(9.0, color=INK2, lw=1, ls=(0, (4, 2)))
    ax.text(150, 9.6, "bending filter corner (9 Hz)", color=INK, fontsize=8.5)
    ax.axhline(30.0, color=INK2, lw=1, ls=":")
    ax.text(150, 30.6, "software Nyquist (30 Hz)", color=INK, fontsize=8.5)
    ax.set_xlabel("stage-1 propellant left [kg]", color=INK)
    ax.set_ylabel("frequency [Hz]", color=INK)
    ax.invert_xaxis()
    ax.set_ylim(0, 36)
    ax.set_title("Frequencies as stage 1 burns", color=INK, fontsize=11, loc="left")
    for a_ in axs:
        a_.tick_params(colors=INK2, labelsize=9)
        for sp in ("top", "right"):
            a_.spines[sp].set_visible(False)
        for sp in ("left", "bottom"):
            a_.spines[sp].set_color(STRUCT)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def sketch_flex(path):
    """3D: the stack bent in its first two modes (exaggerated), and a tank's slosh with its spring-mass model"""
    fl = _flex()
    S = fl.Structure()
    S.nodes, S.w, S.phi = S.solve_modes(_segments(1.0))
    fig = plt.figure(figsize=(14, 7), dpi=110)
    ax = fig.add_axes([0.0, 0.0, 0.62, 1.0], projection="3d")
    _setup3(ax, 9.6, 12, -88, (9.0, 0.0, 0.0))
    ss = np.linspace(0, 18, 120)
    th = np.linspace(0, 2 * np.pi, 24)
    for i, (dz, col, lab) in enumerate(((3.2, BLUE, "mode 1"), (-3.2, ORANGE, "mode 2"))):
        ph = np.array([S.phi_at(x)[0][i] for x in ss])
        dph = np.array([S.phi_at(x)[1][i] for x in ss])
        defl = 1.6 * ph / np.abs(ph).max()
        X, T = np.meshgrid(ss, th)
        D = np.meshgrid(defl, th)[0]
        ax.plot_surface(X, 0.6 * np.sin(T), dz + D + 0.6 * np.cos(T), color=col, alpha=0.35, linewidth=0)
        ax.plot(ss, np.zeros_like(ss), np.full_like(ss, dz), color=STRUCT, lw=0.8, ls=(0, (4, 3)))
        ax.text(-0.5, 0, dz + 2.2, "%s (%.1f Hz)" % (lab, S.w[i] / 2 / math.pi), fontsize=10, color=INK, weight="bold")
        for x, t in ((fl.S_IMU, "IMU"), (18.0, "engine")):
            k = np.argmin(abs(ss - x))
            sl = -1.6 * dph[k] / np.abs(ph).max()     # displacement up the page vs station: the local axis tilt
            v = np.array([-1.0, 0.0, -sl * -1.0])
            v = 1.6 * v / np.linalg.norm(v)
            p0 = np.array([x, 0, dz + defl[k]])
            if t == "engine":
                v = -v
            ax.quiver(*p0, *v, color=INK, lw=1.6, arrow_length_ratio=0.2)
            ax.text(*(p0 + v * 1.25 + np.array([0, 0, 0.35])), t, fontsize=9, color=INK, ha="center")
    ax.text(9.0, 0, -6.4, "deflection exaggerated about 150x; arrows: the local axis an IMU or engine follows", fontsize=9,
            color=INK2, ha="center")
    # slosh
    ax = fig.add_axes([0.6, 0.06, 0.4, 0.9], projection="3d")
    _setup3(ax, 1.1, 14, -70, (0, 0, 0.0))
    R, H = 0.57, 1.5
    Z, T = np.meshgrid([-H / 2, H / 2], th)
    ax.plot_surface(R * np.cos(T), R * np.sin(T), Z, color=STRUCT, alpha=0.18, linewidth=0)
    tilt = 0.22
    rr, tt = np.meshgrid(np.linspace(0, R, 8), np.linspace(0, 2 * np.pi, 40))
    xs, ys = rr * np.cos(tt), rr * np.sin(tt)
    ax.plot_surface(xs, ys, 0.1 + tilt * xs, color=LOX, alpha=0.55, linewidth=0)               # free surface
    Zl, Tl = np.meshgrid(np.linspace(-H / 2, 0.1, 2), th)
    ax.plot_surface(0.985 * R * np.cos(Tl), 0.985 * R * np.sin(Tl), Zl + 0 * Tl, color=LOX, alpha=0.18, linewidth=0)
    # equivalent: fixed mass + sloshing mass on springs
    ax.scatter([0.16], [0], [0.0], s=260, color=ORANGE, depthshade=False, zorder=10)
    for sgn in (1, -1):
        xs_ = np.linspace(0.16 + sgn * 0.06, sgn * R, 40)
        ax.plot(xs_, 0.03 * np.sin(np.linspace(0, 10 * np.pi, 40)), np.full(40, 0.0), color=INK, lw=1.2)
    ax.scatter([0], [0], [-0.45], s=420, color=INK2, depthshade=False)
    ax.quiver(0, 0, -1.15, 0, 0, 0.32, color=INK2, lw=1.2, arrow_length_ratio=0.25)
    ax.text(0.08, 0, -1.2, "thrust acceleration\n(sets the spring)", fontsize=8.5, color=INK)
    ax.text(0.0, 0, 0.85, "the free surface rocks\n(first lateral mode)", fontsize=9, color=INK, ha="center")
    ax.text(0.3, 0, 0.22, "sloshing mass m1\non a spring", fontsize=9, color=INK)
    ax.text(0.12, 0, -0.62, "fixed mass\n(moves with the tank)", fontsize=9, color=INK)
    ax.text2D(0.05, 0.97, "Slosh and its model", transform=ax.transAxes, fontsize=11, color=INK, weight="bold")
    fig.text(0.02, 0.72, "Bending: the stack's first two modes", fontsize=11, color=INK, weight="bold")
    plt.imsave(path, _grab(fig, pad=16))


def chart_flex_instability(path, csv_off, csv_on):
    import csv as _csv

    def load(p):
        r = list(_csv.DictReader(open(p)))
        return np.array([float(x["t_s"]) for x in r]), np.array([float(x["flex_rate_dps"]) for x in r]), \
            np.array([float(x["gimbal_pitch_deg"]) for x in r])
    fig, axs = plt.subplots(2, 1, figsize=(10, 5.6), sharex=True)
    for (p_, c, lab) in ((csv_off, ORANGE, "no bending filter"), (csv_on, BLUE, "9 Hz low-pass (default)")):
        t, fr, g = load(p_)
        k = t <= 25
        axs[0].plot(t[k], fr[k], color=c, lw=1.6, label=lab)
        axs[1].plot(t[k], g[k], color=c, lw=0.8, label=lab)
    axs[0].set_ylabel("flex rate at the IMU, |pitch, yaw| [deg/s]", color=INK)
    axs[1].set_ylabel("pitch gimbal [deg]", color=INK)
    axs[1].set_xlabel("time from lift-off [s]", color=INK)
    axs[0].legend(fontsize=9, frameon=False)
    axs[0].set_title("The first 25 s with bending and slosh: without the filter the loop feeds the second mode",
                     color=INK, fontsize=10.5, loc="left")
    for a_ in axs:
        a_.tick_params(colors=INK2, labelsize=9)
        for sp in ("top", "right"):
            a_.spines[sp].set_visible(False)
        for sp in ("left", "bottom"):
            a_.spines[sp].set_color(STRUCT)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def chart_bend_filter(path):
    """gain and phase of the bending-filter options against where the modes are during stage 1"""
    f = np.logspace(-1, np.log10(30), 600)
    s_ = 2j * np.pi * f

    def lp(fc, z=0.7):
        w = 2 * np.pi * fc
        return w * w / (s_ ** 2 + 2 * z * w * s_ + w * w)

    def notch(f0, zz=0.1, zp=0.5):
        w = 2 * np.pi * f0
        return (s_ ** 2 + 2 * zz * w * s_ + w * w) / (s_ ** 2 + 2 * zp * w * s_ + w * w)
    cases = ((lp(9.0), BLUE, "-", "low-pass, 9 Hz (default)"),
             (notch(6.3) * notch(18.3), ORANGE, "-", "notches on modes 1 and 2, as at lift-off"),
             (lp(2.0), INK2, (0, (4, 2)), "low-pass, 2 Hz (too slow: loses the vehicle)"))
    fig, axs = plt.subplots(2, 1, figsize=(10.5, 6.4), sharex=True, gridspec_kw={"height_ratios": [1.6, 1]})
    for ax in axs:
        ax.axvspan(6.3, 13.0, color=BLUE, alpha=0.08, lw=0)
        ax.axvspan(18.3, 30, color=ORANGE, alpha=0.08, lw=0)
        ax.axvline(0.4, color=INK2, lw=0.9, ls=":")
    for H, c, ls, lab in cases:
        axs[0].semilogx(f, 20 * np.log10(np.abs(H)), color=c, lw=2, ls=ls, label=lab)
        axs[1].semilogx(f, np.degrees(np.unwrap(np.angle(H))), color=c, lw=2, ls=ls)
    axs[0].text(6.5, 3.5, "mode 1 during\nstage 1", color=INK, fontsize=8.5)
    axs[0].text(18.8, 3.5, "mode 2 during\nstage 1", color=INK, fontsize=8.5)
    axs[0].text(0.42, 3.0, "rigid-body loop (0.4 Hz)", color=INK, fontsize=8.5)
    axs[0].set_ylim(-36, 9)
    axs[0].set_ylabel("gain [dB]", color=INK)
    axs[0].legend(fontsize=8.5, frameon=False, loc="lower left")
    axs[1].set_ylabel("phase [deg]", color=INK)
    axs[1].set_ylim(-190, 100)
    axs[1].set_xlabel("frequency [Hz]", color=INK)
    lag = -np.degrees(np.angle(lp(9.0)[np.argmin(abs(f - 0.4))]))
    axs[1].annotate("9 Hz: %.0f deg of lag at 0.4 Hz" % lag, xy=(0.4, -lag), xytext=(0.12, -95), fontsize=8.5, color=INK,
                    arrowprops=dict(arrowstyle="-", color=INK2, lw=0.8))
    lag2 = -np.degrees(np.angle(lp(2.0)[np.argmin(abs(f - 0.4))]))
    axs[1].annotate("2 Hz: %.0f deg" % lag2, xy=(0.4, -lag2), xytext=(0.12, -150), fontsize=8.5, color=INK,
                    arrowprops=dict(arrowstyle="-", color=INK2, lw=0.8))
    axs[0].set_title("The bending filter's options: gain where the modes are, phase where the rigid loop is",
                     color=INK, fontsize=10.5, loc="left")
    for a_ in axs:
        a_.tick_params(colors=INK2, labelsize=9)
        for sp in ("top", "right"):
            a_.spines[sp].set_visible(False)
        for sp in ("left", "bottom"):
            a_.spines[sp].set_color(STRUCT)
    axs[1].set_xticks([0.1, 0.4, 1, 2, 5, 10, 20, 30])
    axs[1].set_xticklabels(["0.1", "0.4", "1", "2", "5", "10", "20", "30"])
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


if __name__ == "__main__":
    schematic_system(os.path.join(HERE, "struct_schematic.png"))
    diagram_avionics(os.path.join(HERE, "struct_avionics.png"))
    sketch_stack(os.path.join(HERE, "struct_stack.png"))
    sketch_metal_tank(os.path.join(HERE, "struct_metal_tank.png"))
    sketch_composite(os.path.join(HERE, "struct_composite.png"))
    sketch_engines(os.path.join(HERE, "struct_engines.png"))
    chart_modes(os.path.join(HERE, "struct_modes.png"))
    sketch_flex(os.path.join(HERE, "struct_flex.png"))
    chart_bend_filter(os.path.join(HERE, "struct_bend_filter.png"))
    import sys as _sys
    if len(_sys.argv) > 2:                     # the instability chart from two flights: no filter, default filter
        chart_flex_instability(os.path.join(HERE, "struct_flex_instability.png"), _sys.argv[1], _sys.argv[2])
    print("written to", HERE)
