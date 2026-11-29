"""ggGridRunner whole-chassis layout from the printed prototype corner.

Mirrors the corner in prototype_corner_study.py to all four positions, then finds the usable
wheelbase range:
  * lower bound: front and rear steering sweeps on each side must not touch, and the battery
    and the centre towers must clear the motor sweeps;
  * upper bound: spin-in-place needs atan((WB/2) / (track/2)) <= the 45 deg steering limit.
Corner geometry is ESTIMATED FROM PHOTOS (see the corner study), so treat the numbers as a first
cut. Chassis frame: X right, Y forward, origin at the chassis centre. Local corner frame: x
outboard, y toward the vehicle end (rear corners mirrored).

    python3 simulation/chassis_layout_study.py
"""
import os
import runpy

import numpy as np
from matplotlib.path import Path
from matplotlib.patches import Rectangle, Circle, Polygon

import drafting as D

HERE = os.path.dirname(os.path.abspath(__file__))
C = runpy.run_path(os.path.join(HERE, "prototype_corner_study.py"))   # corner geometry (+ its sheet)

# ---- parameters (mm) ------------------------------------------------------------
KX = C["HALF_TOWER"] - C["UPPER"][-1][0]     # chassis centre -> kingpin (arm reach + tower)
STEER = C["STEER_TARGET"]
BAT_X, BAT_Y, BAT_Z = 144.0, 65.0, 36.0      # 4S4P, crosswise, on the deck between the axles
DECK_Z = 22.0                                # deck top (battery bottom)               DESIGN
TOWER_Y = 20.0                               # centre tower half-length fore/aft       ESTIMATE
CLEAR = 5.0                                  # required gap between anything that moves
WB_CHOSEN = 240.0                            # spec section 1 wheelbase, kept if in band  DESIGN
SCRUB, TW, TD = C["SCRUB"], C["TIRE_W"], C["TIRE_D"]
X0, X1, MR = C["MOTOR_X0"], C["MOTOR_X1"], C["MOTOR_R"]
SHOCK_X, SHOCK_R = C["sx_at_axle"], C["SHOCK_R"]
SX, SY = C["SERVO_X"], C["SERVO_Y"]

TIRE = np.array([[SCRUB - TW / 2, -TD / 2], [SCRUB + TW / 2, -TD / 2], [SCRUB + TW / 2, TD / 2],
                 [SCRUB - TW / 2, TD / 2]])
MOTOR = np.array([[X1, -MR], [X0, -MR], [X0, MR], [X1, MR]])
SWEEP = np.arange(-STEER, STEER + 0.01, 2.5)


def to_world(p, sx, sy, wb):
    p = np.atleast_2d(p)
    return np.c_[sx * (KX + p[:, 0]), sy * (wb / 2 + p[:, 1])]


def corner_polys(sx, sy, wb, parts=(TIRE, MOTOR)):
    return [to_world(D.place(p, 0, 0, a), sx, sy, wb) for a in SWEEP for p in parts]


def edge_pts(P, n=12):
    Q = np.vstack([P, P[:1]])
    return np.vstack([np.linspace(Q[i], Q[i + 1], n, endpoint=False) for i in range(len(P))])


def separation(A, B):
    """Min gap between two lists of polygons; negative if any overlap."""
    ea, eb = [edge_pts(p) for p in A], [edge_pts(p) for p in B]
    for pa, e_a in zip(A, ea):
        for pb, e_b in zip(B, eb):
            if Path(pa).contains_points(e_b).any() or Path(pb).contains_points(e_a).any():
                return -1.0
    Ea, Eb = np.vstack(ea), np.vstack(eb)
    return min(np.min(np.linalg.norm(Ea[i:i + 400, None] - Eb[None], axis=2))
               for i in range(0, len(Ea), 400))


def rect(cx, cy, hx, hy):
    return np.array([[cx - hx, cy - hy], [cx + hx, cy - hy], [cx + hx, cy + hy], [cx - hx, cy + hy]])


def circle(cx, cy, r, n=24):
    t = np.linspace(0, 2 * np.pi, n, endpoint=False)
    return np.c_[cx + r * np.cos(t), cy + r * np.sin(t)]


def checks(wb):
    front = corner_polys(1, 1, wb); rear = corner_polys(1, -1, wb)
    fr_gap = separation(front, rear)
    battery = [rect(0, 0, BAT_X / 2, BAT_Y / 2)]
    motors = corner_polys(1, 1, wb, (MOTOR,)) + corner_polys(-1, 1, wb, (MOTOR,))
    bat_gap = separation(battery, motors)
    tower = [rect(0, sy * wb / 2, C["HALF_TOWER"], TOWER_Y) for sy in (1, -1)]
    shocks = [circle(sx * (KX + SHOCK_X), sy * wb / 2, SHOCK_R) for sx in (1, -1) for sy in (1, -1)]
    tb_gap = separation(battery, tower + shocks)
    return fr_gap, bat_gap, tb_gap


wbs = np.arange(120, 262, 4)
res = np.array([checks(w) for w in wbs])
ok = (res >= CLEAR).all(axis=1)
WB_MIN = wbs[np.argmax(ok)] if ok.any() else np.nan
WB_MAX = 2 * KX * np.tan(np.radians(STEER))
assert WB_MIN <= WB_CHOSEN <= WB_MAX, (WB_MIN, WB_CHOSEN, WB_MAX)
WB = WB_CHOSEN
SPIN = np.degrees(np.arctan((WB / 2) / KX))
TRACK_TIRE = 2 * (KX + SCRUB)
WIDTH = 2 * (KX + SCRUB + TW / 2)
reach = max(np.linalg.norm(TIRE, axis=1))                  # tire corner radius about kingpin
SWEPT_W = 2 * (KX + reach)
LENGTH = WB + TD                                           # straight-ahead, tires only
ends = max(TD / 2, SY + 40.7 - 10)                        # servo body toward the vehicle end
LENGTH_ALL = WB + 2 * max(reach, ends)
fr, bt, tb = checks(WB)
print(f"kingpin track {2 * KX:.0f}  tire track {TRACK_TIRE:.0f}  width {WIDTH:.0f} "
      f"(swept {SWEPT_W:.0f})")
print(f"wheelbase band {WB_MIN:.0f} .. {WB_MAX:.0f}  -> chosen {WB:.0f}  spin {SPIN:.1f} deg")
print(f"at chosen: front/rear sweep gap {fr:.1f}  battery/motor {bt:.1f}  battery/tower {tb:.1f}")
print(f"length tires {LENGTH:.0f}  overall (swept, servos) {LENGTH_ALL:.0f}")

# ================================ SHEET ==========================================
fig = D.sheet()
ax = D.view(fig, [0.045, 0.08, 0.52, 0.85], (-235, 235), (-255, 285), "PLAN",
            f"whole chassis, from above  ·  wheelbase {WB:.0f}  ·  ±{STEER:.0f}° sweeps  ·  mm",
            grid=20)
D.centerline(ax, (-225, 0), (225, 0)); D.centerline(ax, (0, -235), (0, 230))
ax.add_patch(Circle((0, 0), np.hypot(KX, WB / 2), fill=False, lw=D.HAIR, ec=D.GREY, ls=D.CENTER))
# deck + battery
ax.add_patch(Rectangle((-BAT_X / 2, -BAT_Y / 2), BAT_X, BAT_Y, fc=D.INK, alpha=0.06, ec=D.INK,
                       lw=D.MED))
for i in range(8):
    ax.add_patch(Rectangle((-BAT_X / 2 + i * 18 + .8, -BAT_Y / 2 + .8), 16.4, BAT_Y - 1.6,
                           fill=False, ec=D.INK, lw=D.HAIR))
ax.plot([-C["HALF_TOWER"]] * 2, [-WB / 2, WB / 2], lw=D.THIN, c=D.STEEL, ls=D.DASH)
ax.plot([C["HALF_TOWER"]] * 2, [-WB / 2, WB / 2], lw=D.THIN, c=D.STEEL, ls=D.DASH)
for sy in (1, -1):
    ax.add_patch(Polygon(rect(0, sy * WB / 2, C["HALF_TOWER"], TOWER_Y), fc=D.STEEL, alpha=0.12,
                         ec=D.STEEL, lw=D.THIN))
    for sx in (1, -1):
        W = lambda p: to_world(p, sx, sy, WB)
        for P in corner_polys(sx, sy, WB):
            ax.add_patch(Polygon(P, fill=False, ec=D.VERM, lw=0.2, alpha=0.5))
        for y in (C["ARM_LEG_Y"], -C["ARM_LEG_Y"]):                          # arm legs
            ax.plot(*W([[C["UPPER"][1][0], y], [C["UPPER"][-1][0], y]]).T, lw=D.MED, c=D.STEEL)
        ax.plot(*W([[0, 0], [C["UPPER"][1][0], C["ARM_LEG_Y"]]]).T, lw=D.MED, c=D.STEEL)
        ax.plot(*W([[0, 0], [C["UPPER"][1][0], -C["ARM_LEG_Y"]]]).T, lw=D.MED, c=D.STEEL)
        ax.add_patch(Polygon(W(TIRE), fc=D.INK, ec=D.INK))
        ax.add_patch(Polygon(W(MOTOR), fc=D.PAPER, ec=D.INK, lw=D.MED, zorder=3))
        ax.add_patch(Circle(W([SHOCK_X, 0])[0], SHOCK_R, fc=D.PAPER, ec=D.INK, lw=D.THIN, zorder=4))
        ax.add_patch(Polygon(W(rect(SX, SY + 10.35, 10, 20.35)), fc=D.PAPER, ec=D.INK, lw=D.THIN,
                             zorder=4))                                     # servo
        ax.plot(*W([[0, C["STEER_ARM"]], [SX, SY + C["HORN"]]]).T, lw=D.MED, c=D.VERM, zorder=5)
        ax.add_patch(Circle(W([0, 0])[0], 3, fc=D.PAPER, ec=D.INK, lw=D.THIN, zorder=6))
D.dim(ax, -KX, KX, 222, f"KINGPIN TRACK {2 * KX:.0f}", tick=4)
D.dim(ax, -WIDTH / 2, WIDTH / 2, -238, f"WIDTH {WIDTH:.0f}  (swept {SWEPT_W:.0f})", tick=4)
D.dim(ax, -WB / 2, WB / 2, -212, f"WHEELBASE {WB:.0f}", horiz=False, tick=4)
D.dim(ax, -LENGTH_ALL / 2, LENGTH_ALL / 2, 222, f"LENGTH {LENGTH_ALL:.0f}", horiz=False, tick=4)
ax.text(40, -BAT_Y / 2 - 9, "BATTERY 4S4P  144 × 65", fontproperties=D.LABEL_M, fontsize=6,
        color=D.INK, ha="center", va="center", zorder=9,
        bbox=dict(fc=D.PAPER, ec="none", pad=0.8))
for sy, name in ((1, "FRONT TOWER"), (-1, "REAR TOWER")):
    D.leader(ax, (0, sy * (WB / 2 - TOWER_Y)), (0, sy * 72), name, col=D.STEEL, ha="center")
D.leader(ax, tuple(to_world([SX, SY + 30], -1, 1, WB)[0]), (-150, 250), "servos on the towers",
         ha="center")
rs = np.hypot(KX, WB / 2)
D.leader(ax, (-rs * np.cos(np.radians(60)), -rs * np.sin(np.radians(60))), (-150, -228),
         f"spin circle  ·  {SPIN:.1f}° at each wheel", col=D.GREY, ha="center")

# ---- wheelbase chart ----
cx = D.chart(fig, [0.60, 0.50, 0.36, 0.33], "WHEELBASE BAND",
             f"packaging gaps vs wheelbase  ·  need ≥ {CLEAR:.0f} mm", xlabel="wheelbase (mm)",
             ylabel="gap (mm)")
for k, (lab, col) in enumerate((("front / rear sweeps", D.SERIES[0]),
                                ("battery / motor sweep", D.SERIES[1]),
                                ("battery / towers + shocks", D.SERIES[2]))):
    cx.plot(wbs, np.maximum(res[:, k], -5), c=col, lw=D.MED, label=lab)
cx.axhline(CLEAR, c=D.VERM, lw=D.HAIR, ls=D.DASH)
cx.axvspan(WB_MIN, WB_MAX, color=D.STEEL, alpha=0.08, lw=0)
cx.axvline(WB_MAX, c=D.VERM, lw=D.THIN, ls=D.DASH)
cx.axvline(WB, c=D.INK, lw=D.THIN)
cx.text(WB_MAX + 1.5, cx.get_ylim()[0] + 0.05 * np.ptp(cx.get_ylim()), f"spin needs > {STEER:.0f}°",
        fontproperties=D.LABEL_M, fontsize=5.6, color=D.VERM, ha="left", va="bottom", rotation=90)
D.legend(cx, loc="upper left")
D.finish_ticks(cx)

D.schedule(fig, [0.60, 0.17, 0.355, 0.24], [
    ("Kingpin track  (tower + arm reach)", f"{2 * KX:.0f} mm"),
    ("Tire track / overall width", f"{TRACK_TIRE:.0f} / {WIDTH:.0f} mm  (swept {SWEPT_W:.0f})"),
    ("Wheelbase band  (packaging .. 45° spin)", f"{WB_MIN:.0f} .. {WB_MAX:.0f} mm"),
    ("Chosen wheelbase / spin angle", f"{WB:.0f} mm  /  {SPIN:.1f}°"),
    ("Overall length  (tires / swept + servos)", f"{LENGTH:.0f} / {LENGTH_ALL:.0f} mm"),
    ("Gaps at chosen: sweeps / battery", f"{fr:.0f} / {min(bt, tb):.0f} mm"),
], warn={"Chosen wheelbase / spin angle"},
   legend=[(D.VERM, "steering sweep / tie rod", "-"), (D.STEEL, "chassis / arms", "-"),
           (D.INK, "parts", "-")])
D.title_block(fig, "ggGridRunner", "chassis layout  —  study 01", date="2026-09-25",
              status="ESTIMATE")
D.save(fig, os.path.join(HERE, "chassis_layout_study.png"))
