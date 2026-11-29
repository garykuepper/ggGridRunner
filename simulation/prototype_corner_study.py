"""ggGridRunner printed prototype corner: low bent double A-arms that straddle the motor,
ring-clamp knuckle, coilover to the centre tower, servo on the tower + tie rod over the upper arm.

Study 02: the tie rod moved from motor height (hit the motor at one lock) to a level rod above
the upper arm. A post on the knuckle carries the steering arm up; the servo sits on the tower
at the same height. Clearances are checked in 3D over +/-45 deg steer and +/-12.5 mm travel.

Geometry is ESTIMATED FROM PHOTOS (motor Ø25 used as the scale). Replace the ESTIMATE
constants with caliper numbers and re-run; every clearance below is computed from them.
Local frame: kingpin axis at x = 0 (vertical), x outboard +, y forward +, z up, ground z = 0.

    python3 simulation/prototype_corner_study.py
"""
import os

import numpy as np
from matplotlib.patches import Rectangle, Circle, Polygon

import drafting as D

# ---- parameters (mm) ------------------------------------------------------------
TIRE_D, TIRE_W = 75.0, 30.0      # spec; photo tire looks larger -> CONFIRM
SCRUB = 22.0                     # kingpin -> tire centre            ESTIMATE
AXLE = TIRE_D / 2
MOTOR_R = 12.5
MOTOR_X0, MOTOR_X1 = 3.0, -57.0  # gearbox face .. encoder back       ESTIMATE (60 body)
UPPER = [(0, 57), (-35, 70), (-112, 70)]   # ball joint, bend, chassis pivot   ESTIMATE
LOWER = [(0, 20), (-50, 12), (-106, 23)]   # ball joint, dip, chassis pivot    ESTIMATE
ARM_LEG_Y = 12.0                 # A-arm legs at y = +/-12 (parallel bars)        ESTIMATE
SHOCK_LO_X, SHOCK_HI = -68.0, (-95.0, 114.0)   # lower mount x on lower arm; upper mount
SHOCK_R = 7.5                    # spring radius
TOWER_X = -112.0
STEER_ARM = 22.0                 # knuckle steering arm, pointing forward          DESIGN
HORN = 22.0                      # servo horn (1:1 parallelogram)                  DESIGN
SERVO_X = -115.0                 # servo spline x, 12 mm off the chassis centreline  DESIGN
SERVO_Y = 25.0                   # servo spline offset toward the vehicle end (clears the
                                 # shock top and the opposite servo)               DESIGN
HALF_TOWER = 15.0                # chassis centreline -> arm chassis pivots        ESTIMATE
TIE_Z_OLD = 30.0                 # study 01: rod at motor height (photo)            ESTIMATE
TIE_ZK, TIE_ZS = 84.0, 84.0      # study 02: knuckle / servo ball heights (level)   DESIGN
ROD_R = 3.5                      # ball end / rod half-thickness
ARM_R = 3.0                      # arm bar half-thickness
TRAVEL = 12.5
STEER_TARGET = 45.0


def arm_z(pts, x):
    xs, zs = zip(*pts[::-1])
    return np.interp(x, xs, zs)


sh_lo = np.array([SHOCK_LO_X, arm_z(LOWER, SHOCK_LO_X)])
sh_hi = np.array(SHOCK_HI)
sx_at_axle = np.interp(AXLE, [sh_lo[1], sh_hi[1]], [sh_lo[0], sh_hi[0]])


def knuckle_frame(P, th, t):
    """Chassis points -> steered/heaved knuckle frame (x along the motor axis)."""
    a = np.radians(-th)
    x = P[:, 0] * np.cos(a) - P[:, 1] * np.sin(a)
    y = P[:, 0] * np.sin(a) + P[:, 1] * np.cos(a)
    return x, y, P[:, 2] - t


def cyl_dist(P, th, t, xa, xb, cz, r):
    """Distance from points to an x-axis cylinder (x in [xa, xb], centre z cz, radius r)
    carried by the knuckle. Negative inside."""
    x, y, z = knuckle_frame(P, th, t)
    rr = np.hypot(y, z - cz)
    dx = np.maximum(np.maximum(xa - x, x - xb), 0); dr = np.maximum(rr - r, 0)
    inside = (dx == 0) & (dr == 0)
    return np.where(inside, -np.minimum(np.minimum(x - xa, xb - x), r - rr), np.hypot(dx, dr))


def arm_pts(arm, t):
    """Both legs of an A-arm (apex at the knuckle, legs at +/-ARM_LEG_Y from the bend)."""
    L = -arm[-1][0]
    xs = np.linspace(-1, arm[-1][0], 120)
    z = arm_z(arm, xs) + t * (1 - (-xs) / L)
    y = ARM_LEG_Y * np.clip(xs / arm[1][0], 0, 1)
    return np.vstack([np.c_[xs, y, z], np.c_[xs, -y, z]])


def shock_pts(t):
    lo = sh_lo + [0, t * (1 - (-sh_lo[0]) / -LOWER[-1][0])]
    u = np.linspace(0, 1, 60)[:, None]
    p = lo + (sh_hi - lo) * u
    return np.c_[p[:, 0], np.zeros(60), p[:, 1]]


def rod_pts(th, t, zk, zs):
    a = np.radians(th)
    k = np.array([-STEER_ARM * np.sin(a), STEER_ARM * np.cos(a), zk + t])
    sv = np.array([SERVO_X - HORN * np.sin(a), SERVO_Y + HORN * np.cos(a), zs])
    return np.linspace(k, sv, 150)[10:]        # skip the ball on the knuckle (moves with it)


def rod_clearances(th, zk, zs):
    """Worst clearance over the travel range from the tie rod to each part, at steer th."""
    w = dict(motor=np.inf, tire=np.inf, arms=np.inf, shock=np.inf)
    for t in (-TRAVEL, 0, TRAVEL):
        R = rod_pts(th, t, zk, zs)
        w["motor"] = min(w["motor"], cyl_dist(R, th, t, MOTOR_X1, MOTOR_X0, AXLE, MOTOR_R).min()
                         - ROD_R)
        w["tire"] = min(w["tire"], cyl_dist(R, th, t, SCRUB - TIRE_W / 2, SCRUB + TIRE_W / 2,
                                            AXLE, TIRE_D / 2).min() - ROD_R)
        for arm in (UPPER, LOWER):
            A = arm_pts(arm, t)
            w["arms"] = min(w["arms"], np.linalg.norm(R[:, None] - A[None], axis=2).min()
                            - ROD_R - ARM_R)
        w["shock"] = min(w["shock"], np.linalg.norm(R[:, None] - shock_pts(t)[None], axis=2).min()
                         - ROD_R - SHOCK_R)
    return w


def bump_steer(zk, zs):
    """Steer change at full droop / bump with the servo held still (knuckle heave only)."""
    sv = np.array([SERVO_X, SERVO_Y + HORN, zs]); L0 = np.linalg.norm([0, STEER_ARM, zk] - sv)
    th = np.linspace(-15, 15, 3001); a = np.radians(th)
    out = []
    for t in (-TRAVEL, TRAVEL):
        k = np.c_[-STEER_ARM * np.sin(a), STEER_ARM * np.cos(a), np.full_like(a, zk + t)]
        out.append(abs(th[np.argmin(np.abs(np.linalg.norm(k - sv, axis=1) - L0))]))
    return max(out)


angles = np.linspace(-STEER_TARGET, STEER_TARGET, 61)
new = [rod_clearances(th, TIE_ZK, TIE_ZS) for th in angles]
old_motor = np.array([rod_clearances(th, TIE_Z_OLD, TIE_Z_OLD)["motor"] for th in angles])
curves = {k: np.array([w[k] for w in new]) for k in new[0]}
worst = {k: v.min() for k, v in curves.items()}
bad = old_motor <= 1
old_lim = -angles[bad & (angles < 0)].max() if (bad & (angles < 0)).any() else STEER_TARGET
bs = bump_steer(TIE_ZK, TIE_ZS)
shock_clear = np.array([cyl_dist(np.c_[sx_at_axle + SHOCK_R * np.cos(np.linspace(0, 6.3, 60)),
                                       SHOCK_R * np.sin(np.linspace(0, 6.3, 60)),
                                       np.full(60, AXLE)], th, 0, MOTOR_X1, MOTOR_X0, AXLE,
                                 MOTOR_R).min() for th in angles])
print("study 02 tie rod worst clearance: " + "  ".join(f"{k} {v:.1f}" for k, v in worst.items()))
print(f"study 01 rod at z {TIE_Z_OLD:.0f}: motor hit beyond -{old_lim:.0f} deg;  bump steer {bs:.1f} deg")


def vgap(arm, sign, travel):
    """Worst vertical gap between arm and motor over the motor span at +/-travel.
    Arm end at the knuckle moves with the wheel; chassis pivot is fixed."""
    xs = np.linspace(MOTOR_X1, min(MOTOR_X0, -2), 60)
    L = -arm[-1][0]
    z = arm_z(arm, xs) + travel * (1 - (-xs) / L)
    m = (AXLE + MOTOR_R if sign > 0 else AXLE - MOTOR_R) + travel
    return ((z - m) * sign).min()


up_gap = min(vgap(UPPER, +1, t) for t in (-TRAVEL, 0, TRAVEL))
lo_gap = min(vgap(LOWER, -1, t) for t in (-TRAVEL, 0, TRAVEL))
print(f"shock to motor {shock_clear.min():.1f}  upper gap {up_gap:.1f}  lower gap {lo_gap:.1f}")

fig = D.sheet()
# ============================ ELEVATION ==========================================
ax = D.view(fig, [0.03, 0.40, 0.55, 0.53], (-155, 70), (-15, 145), "ELEVATION",
            "prototype corner, looking rearward  ·  outboard right  ·  photo estimates, mm",
            grid=10)
ax.plot([-148, 68], [0, 0], lw=D.MED, c=D.INK)
for x in np.arange(-146, 69, 5):
    ax.plot([x, x - 4], [0, -4], lw=D.HAIR, c=D.INK)
D.centerline(ax, (0, -8), (0, 128))
ax.add_patch(Rectangle((SCRUB - TIRE_W / 2, 0), TIRE_W, TIRE_D, fc=D.INK, ec=D.INK))
ax.add_patch(Rectangle((MOTOR_X1, AXLE - MOTOR_R), MOTOR_X0 - MOTOR_X1, 2 * MOTOR_R, fc=D.PAPER,
                       ec=D.INK, lw=D.MED, zorder=3))
ax.add_patch(Rectangle((MOTOR_X1, AXLE - MOTOR_R), 10, 2 * MOTOR_R, fc=D.INK, alpha=0.18,
                       ec="none", zorder=4))
ax.add_patch(Rectangle((MOTOR_X0, AXLE - 3), SCRUB - MOTOR_X0, 6, fc=D.PAPER, ec=D.INK,
                       lw=D.THIN, zorder=4))
ax.add_patch(Rectangle((-7, AXLE - MOTOR_R - 4), 12, 2 * MOTOR_R + 8, fc=D.VERM, alpha=0.25,
                       ec=D.VERM, lw=D.MED, zorder=5))                      # ring clamp
for arm in (UPPER, LOWER):
    xs, zs = zip(*arm)
    ax.plot(xs, zs, lw=D.MED * 2.2, c=D.STEEL, solid_capstyle="round", zorder=6)
    for x, z in (arm[0], arm[-1]):
        ax.add_patch(Circle((x, z), 2.4, fc=D.PAPER, ec=D.STEEL, lw=D.THIN, zorder=7))
ax.add_patch(Rectangle((TOWER_X - 14, 5), 14, 122, fc=D.STEEL, alpha=0.08, ec=D.STEEL, lw=D.THIN,
                       ls=D.DASH))
u = (sh_hi - sh_lo) / np.linalg.norm(sh_hi - sh_lo); n = np.array([-u[1], u[0]])
b0, b1 = sh_lo + u * 14, sh_hi - u * 10
ax.plot(*zip(sh_lo, sh_hi), lw=D.THIN, c=D.INK, zorder=4)
ax.add_patch(Polygon([b0 + n * SHOCK_R, b1 + n * SHOCK_R, b1 - n * SHOCK_R, b0 - n * SHOCK_R],
                     fc=D.PAPER, ec=D.INK, lw=D.THIN, zorder=4))
for k in np.linspace(0.08, 0.92, 14):
    p = b0 + (b1 - b0) * k
    ax.plot(*zip(p + n * SHOCK_R, p - n * SHOCK_R), lw=D.HAIR, c=D.INK, zorder=5)
for p in (sh_lo, sh_hi):
    ax.add_patch(Circle(p, 2.2, fc=D.PAPER, ec=D.INK, lw=D.THIN, zorder=6))
ax.plot([SERVO_X, 0], [TIE_Z_OLD] * 2, lw=D.THIN, c=D.GREY, ls=(0, (1, 2)), zorder=8)
ax.add_patch(Polygon([[-5, AXLE + MOTOR_R + 4], [5, AXLE + MOTOR_R + 4], [5, TIE_ZK + 4],
                      [-5, TIE_ZK + 4]], fc=D.VERM, alpha=0.25, ec=D.VERM, lw=D.MED, zorder=5))
ax.plot([SERVO_X, 0], [TIE_ZS, TIE_ZK], lw=D.MED * 1.4, c=D.VERM, zorder=8)       # tie rod
for x, z in ((SERVO_X, TIE_ZS), (0, TIE_ZK)):
    ax.add_patch(Circle((x, z), 2.4, fc=D.PAPER, ec=D.VERM, lw=D.THIN, zorder=9))
ax.add_patch(Rectangle((SERVO_X - 10, TIE_ZS + 3), 20, 36, fc=D.PAPER, ec=D.INK, lw=D.THIN,
                       zorder=7))                                                   # servo
ax.add_patch(Rectangle((SERVO_X - 3, TIE_ZS), 6, 3, fc=D.INK, ec=D.INK, zorder=8))
L = D.leader
L(ax, (SCRUB + 10, 60), (40, 100), "TIRE 75 x 30 (confirm)")
L(ax, (-5, AXLE - MOTOR_R - 2), (42, 12), "ring-clamp knuckle", col=D.VERM)
L(ax, (-30, AXLE), (-30, 50), "JGA25-370 + encoder", ha="center")
L(ax, (-60, 70), (-60, 60), "upper A-arm (bent up)", col=D.STEEL, ha="center")
L(ax, (-50, 12), (-40, -9), "lower A-arm (dips under motor)", col=D.STEEL, ha="center")
L(ax, tuple((sh_lo + sh_hi) / 2 + [4, 0]), (-128, 20), "coilover to tower", ha="center")
L(ax, (-45, TIE_ZK), (-45, 124), "tie rod, over the upper arm", col=D.VERM, ha="center")
L(ax, (-2, TIE_ZK - 6), (30, 92), "steering post on knuckle", col=D.VERM)
L(ax, (-80, TIE_Z_OLD), (-128, 45), f"old rod at z {TIE_Z_OLD:.0f} (hit motor)", col=D.GREY, ha="center")
L(ax, (SERVO_X - 10, TIE_ZS + 20), (-138, 104), "servo on tower,\nhorn down", ha="center")
D.dim(ax, 0, SCRUB, -9, f"scrub {SCRUB:.0f}", tick=1.5)

# ============================ PLAN ================================================
pv = D.view(fig, [0.60, 0.40, 0.37, 0.53], (-140, 50), (-80, 80), "PLAN",
            f"steering sweep ±{STEER_TARGET:.0f}°  ·  forward up", grid=10)
tire = np.array([[SCRUB - 15, -37.5], [SCRUB + 15, -37.5], [SCRUB + 15, 37.5], [SCRUB - 15, 37.5]])
motor = np.array([[MOTOR_X1, -MOTOR_R], [MOTOR_X0, -MOTOR_R], [MOTOR_X0, MOTOR_R],
                  [MOTOR_X1, MOTOR_R]])
for th in np.arange(-STEER_TARGET, STEER_TARGET + 0.1, 5):
    for p in (tire, motor):
        pv.add_patch(Polygon(D.place(p, 0, 0, th), fill=False, ec=D.VERM, lw=0.22, alpha=0.5))
for y in (ARM_LEG_Y, -ARM_LEG_Y):
    pv.plot([-6, TOWER_X], [y, y], lw=D.THIN, c=D.STEEL, ls=D.DASH)
pv.add_patch(Polygon(tire, fc=D.INK, ec=D.INK, alpha=0.9))
pv.add_patch(Polygon(motor, fc=D.PAPER, ec=D.INK, lw=D.MED))
pv.add_patch(Circle((sx_at_axle, 0), SHOCK_R, fc=D.PAPER, ec=D.INK, lw=D.THIN, zorder=5))
for th, a in ((0, 1), (-STEER_TARGET, 0.6), (STEER_TARGET, 0.6)):
    k = D.place([[0, STEER_ARM]], 0, 0, th)[0]; sv = D.place([[0, HORN]], SERVO_X, SERVO_Y, th)[0]
    pv.plot(*zip(k, sv), lw=D.MED if th == 0 else D.THIN, c=D.VERM, alpha=a, zorder=6)
    pv.plot(*zip((0, 0), k), lw=D.THIN, c=D.VERM, alpha=a, zorder=6)
    pv.plot(*zip((SERVO_X, SERVO_Y), sv), lw=D.THIN, c=D.INK, alpha=a, zorder=6)
pv.add_patch(Circle((0, 0), 2.5, fc=D.PAPER, ec=D.INK, zorder=7))
pv.add_patch(Circle((SERVO_X, SERVO_Y), 2.5, fc=D.PAPER, ec=D.INK, zorder=7))
pv.add_patch(Rectangle((SERVO_X - 10, SERVO_Y - 10), 20, 40.7, fc='none', ec=D.INK, lw=D.THIN, ls=D.DASH))
D.angle_dim(pv, (0, 0), 30, 90, 90 + STEER_TARGET, f"{STEER_TARGET:.0f}°", col=D.VERM)
D.leader(pv, (-50, STEER_ARM), (-60, 62), f"tie rod at z {TIE_ZK:.0f}, above motor + upper arm",
         col=D.VERM, ha="center")
D.leader(pv, (sx_at_axle - SHOCK_R, 0), (-100, -40), "shock", ha="center")
D.leader(pv, (SERVO_X, SERVO_Y), (-125, -60), "servo (on tower, offset to the vehicle end)", ha="center")
D.leader(pv, (-40, -ARM_LEG_Y), (-20, -62), "arm legs", col=D.STEEL, ha="center")

# ============================ CHART ===============================================
cx = D.chart(fig, [0.07, 0.10, 0.44, 0.20], "TIE ROD CLEARANCE",
             "worst over ±12.5 mm travel  ·  mm", xlabel="steer angle (deg)",
             ylabel="clearance (mm)")
for (k, v), col in zip(curves.items(), D.SERIES):
    cx.plot(angles, v, c=col, lw=D.MED, label=k)
cx.plot(angles, old_motor, c=D.VERM, lw=D.THIN, ls=D.DASH, label=f"motor, old rod z {TIE_Z_OLD:.0f}")
cx.axhline(0, c=D.VERM, lw=D.HAIR, ls=D.DASH)
cx.set_ylim(-20, 40)
D.legend(cx, loc="lower right", ncol=2)
D.finish_ticks(cx)

D.schedule(fig, [0.60, 0.17, 0.355, 0.22], [
    ("Tie rod ball heights, knuckle / servo", f"{TIE_ZK:.0f} / {TIE_ZS:.0f} mm  (level)"),
    ("Steering arm = horn", f"{STEER_ARM:.0f} mm  (1:1 parallelogram)"),
    ("Tie rod worst: motor / arms", f"{worst['motor']:.1f} / {worst['arms']:.1f} mm"),
    ("Tie rod worst: tire / shock", f"{worst['tire']:.1f} / {worst['shock']:.1f} mm"),
    ("Bump steer at full travel (est.)", f"{bs:.1f}°"),
    ("Arm to motor gap, +/-12.5 travel", f"upper {up_gap:.1f} / lower {lo_gap:.1f} mm"),
], warn={"Bump steer at full travel (est.)"},
   legend=[(D.VERM, "steers / sweep", "-"), (D.STEEL, "suspension", "-"),
           (D.INK, "parts", "-")])
D.title_block(fig, "ggGridRunner", "printed prototype corner  —  study 02", date="2026-09-24",
              status="ESTIMATE")
D.save(fig, os.path.join(os.path.dirname(__file__), "prototype_corner_study.png"))
