"""ggGridRunner corner module detail: servo beside the kingpin, driving the yoke through a link.

The servo sits behind the kingpin in the upright, spline down. Its horn and a lever on the yoke
form a 1:1 parallelogram with the link, so wheel angle = servo angle. The shaft carries only
the bearings, so the stack is no taller than the servo itself.

    python3 simulation/corner_module_detail.py
"""
import os

import numpy as np
from matplotlib.patches import Rectangle, Circle, Polygon

import drafting as D

# ---- parameters (mm) ------------------------------------------------------------
TIRE_D, TIRE_W = 75.0, 30.0
AXLE = TIRE_D / 2
HEX_SEAT = 10.0            # outer wheel face -> hex mating face (measured)
MOTOR_TOTAL = 72.0         # hex mating face -> encoder back (measured)
GAP = 6.0                  # tire inner face -> gearbox face  (TO MEASURE)
PLATE_T, RUN_CLEAR = 4.0, 1.0
GB_D = 25.0
SHAFT_OFF = 7.0            # output shaft offset from gearbox centre (TYPICAL, VERIFY)
BOLT_SPACING = 17.0        # 2x M3 on gearbox face (TYPICAL, VERIFY)
KP_D = 8.0
BRG_OD, BRG_W, BRG_GAP = 22.0, 7.0, 20.0
SERVO_L, SERVO_W, SERVO_H = 40.7, 19.7, 36.0   # MG996R body (H below the ears ~ 27, ears, top)
SPLINE_FROM_END = 10.0     # spline centre from the servo's short end
S = 38.0                   # kingpin <-> servo spline, fore-aft (link length)
LEVER = 15.0               # horn radius = yoke lever radius (1:1 parallelogram)
STEER = 45.0
ARM_CLEAR = 5.0

X_OUT, X_IN = TIRE_W / 2, -TIRE_W / 2
X_HEX = X_OUT - HEX_SEAT
X_GB = X_IN - GAP
X_ENC = X_HEX - MOTOR_TOTAL
GB_Z = AXLE + SHAFT_OFF
PLATE_OK = GAP >= PLATE_T + RUN_CLEAR
ARM_Z0 = TIRE_D + ARM_CLEAR
ARM_Z1 = ARM_Z0 + 10
LINK_Z = ARM_Z1 + 2                         # horn + link plane, just above the yoke arm
UP0 = LINK_Z + 3                            # upright clears the link sweep underneath
B1 = UP0 + 1                                # spacer sleeve yoke -> lower bearing takes thrust
B2 = B1 + BRG_GAP
UP1 = B2 + BRG_W + 4
SERVO0 = LINK_Z + 2.5                       # servo body bottom (spline end, horn under it)
SERVO1 = SERVO0 + SERVO_H
TOP = max(UP1, SERVO1)
# parallelogram check: link stays parallel, transmission angle at full lock
trans = 90 - STEER
print(f"plate fits: {PLATE_OK}  top {TOP:.0f} mm  transmission at ±{STEER:.0f}°: {trans:.0f}°")

fig = D.sheet()

# ============================ SECTION ============================================
ax = D.view(fig, [0.03, 0.07, 0.46, 0.86], (-115, 70), (-20, 200), "SECTION",
            "front-left corner, looking rearward  ·  outboard ->  ·  mm", grid=10)
D.centerline(ax, (0, -12), (0, 192))
ax.plot([-112, 66], [0, 0], lw=D.MED, c=D.INK)
for x in np.arange(-110, 67, 5):
    ax.plot([x, x - 4], [0, -4], lw=D.HAIR, c=D.INK)

ax.add_patch(Rectangle((X_IN, 0), TIRE_W, TIRE_D, fc=D.INK, ec=D.INK, lw=D.THIN))
for z in np.arange(6, TIRE_D - 4, 5):
    ax.plot([X_IN, X_OUT], [z, z], lw=D.HAIR, c=D.PAPER, alpha=0.35)
ax.add_patch(Rectangle((X_GB, AXLE - 2), X_HEX - X_GB, 4, fc=D.PAPER, ec=D.INK, lw=D.THIN,
                       zorder=4))
ax.add_patch(Rectangle((X_IN, AXLE - 6), X_HEX - X_IN, 12, fc=D.PAPER, ec=D.INK, lw=D.THIN,
                       ls=(0, (2, 1.5)), zorder=4))
ax.add_patch(Rectangle((X_ENC, GB_Z - GB_D / 2), X_GB - X_ENC, GB_D, fc=D.PAPER, ec=D.INK,
                       lw=D.MED, zorder=3))
ax.plot([X_GB - 21] * 2, [GB_Z - GB_D / 2, GB_Z + GB_D / 2], lw=D.HAIR, c=D.INK, zorder=4)
ax.add_patch(Rectangle((X_ENC, GB_Z - GB_D / 2), 14, GB_D, fc=D.INK, alpha=0.18, ec="none",
                       zorder=4))

px0, px1 = X_GB, X_GB + PLATE_T
GB_TOP = GB_Z + GB_D / 2
yoke = np.array([[px0, AXLE - 16], [px1, AXLE - 16], [px1, ARM_Z0], [KP_D / 2 + 7, ARM_Z0],
                 [KP_D / 2 + 7, ARM_Z1], [px0 - 10, ARM_Z1], [px0 - 10, GB_TOP + 3],
                 [px0, GB_TOP + 3]])
ax.add_patch(Polygon(yoke, closed=True, fc=D.VERM, alpha=0.18, ec=D.VERM, lw=D.MED, zorder=5))
ax.plot([px1, X_GB - 6], [GB_Z] * 2, lw=D.MED, c=D.INK, zorder=6)
ax.add_patch(Polygon([[px1, GB_Z - 2.8], [px1, GB_Z + 2.8], [px1 - 1.7, GB_Z + 1.5],
                      [px1 - 1.7, GB_Z - 1.5]], fc=D.INK, ec=D.INK, zorder=6))
ax.plot([KP_D / 2 + 9] * 2, [ARM_Z0 + 1, ARM_Z1 - 1], lw=D.MED, c=D.INK, zorder=7)

# shaft + bearings + upright
ax.add_patch(Rectangle((-KP_D / 2, ARM_Z0), KP_D, B2 + BRG_W + 3 - ARM_Z0, fc="#C9CDD1",
                       ec=D.INK, lw=D.THIN, zorder=6))
ax.add_patch(Rectangle((-5.5, B2 + BRG_W), 11, 2.5, fc=D.INK, ec=D.INK, zorder=7))  # e-clip
ax.add_patch(Rectangle((-20, UP0), 40, UP1 - UP0, fc=D.STEEL, alpha=0.08, ec=D.STEEL, lw=D.MED))
ax.add_patch(Rectangle((-KP_D / 2 - 3, ARM_Z1), KP_D + 6, B1 - ARM_Z1, fc=D.INK, alpha=0.6,
                       ec=D.INK, lw=D.HAIR, zorder=7))              # spacer sleeve
for b in (B1, B2):
    for x0 in (-BRG_OD / 2, KP_D / 2):
        ax.add_patch(Rectangle((x0, b), (BRG_OD - KP_D) / 2, BRG_W, fc=D.INK, alpha=0.35,
                               ec=D.INK, lw=D.HAIR, zorder=7))
# servo behind the kingpin (hidden line), horn + link in the plane above the yoke arm
sx0 = -SPLINE_FROM_END
ax.add_patch(Rectangle((-SERVO_L + SPLINE_FROM_END, SERVO0), SERVO_L, SERVO_H, fc="none",
                       ec=D.INK, lw=D.THIN, ls=D.DASH, zorder=8))
ax.add_patch(Rectangle((-LEVER - 3, LINK_Z - 1.2), LEVER + 6, 2.4, fc=D.INK, alpha=0.5,
                       ec=D.INK, lw=D.HAIR, zorder=8))
ax.add_patch(Circle((-LEVER, LINK_Z), 1.8, fc=D.PAPER, ec=D.INK, lw=D.THIN, zorder=9))
for z in (UP0 + 8, UP1 - 6):
    ax.plot([-82, -20], [z, z], lw=D.MED * 1.6, c=D.STEEL, solid_capstyle="round")
    for x in (-82, -20):
        ax.add_patch(Circle((x, z), 2.4, fc=D.PAPER, ec=D.STEEL, lw=D.THIN, zorder=9))

L = D.leader
R = 28
L(ax, (5, SERVO1 - 6), (R, SERVO1 + 8), "MG996R  behind the kingpin  (hidden)")
L(ax, (-LEVER - 2, LINK_Z), (-60, LINK_Z + 22), "link plane, under the upright  (see plan)", ha="center")
L(ax, (BRG_OD / 2 - 2, B2 + 3), (R, B2 + 8), "608ZZ  upper  +  e-clip")
L(ax, (BRG_OD / 2 - 2, B1 + 3), (R, B1 + 1), "608ZZ  lower")
L(ax, (KP_D / 2 + 3, ARM_Z1 + 3), (R, LINK_Z + 10), "spacer sleeve  (yoke thrusts up on bearing)")
L(ax, (KP_D / 2 + 7, ARM_Z0 + 4), (R, ARM_Z0 - 6), "YOKE arm = steering lever", col=D.VERM)
L(ax, (KP_D / 2 + 9, ARM_Z0 + 2), (R, ARM_Z0 - 15), "pinch bolt clamps yoke to shaft",
  col=D.VERM)
L(ax, (X_OUT, 45), (R, 40), "TIRE  75 x 30")
L(ax, (-KP_D / 2, B1 + 12), (-60, 160), "8 mm steel shaft = kingpin", ha="center")
L(ax, (-20, B2), (-60, 145), "UPRIGHT  (moves with suspension)", col=D.STEEL, ha="center")
L(ax, (-50, UP1 - 6), (-50, UP1 + 6), "upper arm", col=D.STEEL, ha="center")
L(ax, (-50, UP0 + 8), (-50, UP0 - 3), "lower arm", col=D.STEEL, ha="center")
L(ax, (px1, GB_Z + 2), (-92, 72), "2x M3 countersunk into gearbox face", ha="center")
L(ax, (-50, GB_Z - 8), (-92, 20), "JGA25-370  (hangs off the plate)", ha="center")
L(ax, (px0 + 2, AXLE - 12), (-45, 6), "YOKE face plate  (in the gap)", col=D.VERM, ha="center")
D.dim(ax, X_GB, X_IN, AXLE - 24, f"gap {GAP:.0f}?", col=D.VERM, tick=2)
for z, t in ((TOP, f"{TOP:.0f}"), (ARM_Z0, f"{ARM_Z0:.0f}"), (TIRE_D, f"{TIRE_D:.0f}")):
    ax.plot([58, 62], [z, z], lw=D.HAIR, c=D.GREY)
    ax.text(63, z, t, fontproperties=D.MONO, fontsize=5.4, color=D.GREY, va="center")

# ============================ PLAN (steering plane) =============================
pv = D.view(fig, [0.50, 0.40, 0.30, 0.52], (-70, 55), (-75, 55), "PLAN",
            "steering plane, from above  ·  forward up", grid=10)
tire = np.array([[-15, -37.5], [15, -37.5], [15, 37.5], [-15, 37.5]])
servo = np.array([[-SERVO_L + SPLINE_FROM_END, -SERVO_W / 2], [SPLINE_FROM_END, -SERVO_W / 2],
                  [SPLINE_FROM_END, SERVO_W / 2], [-SERVO_L + SPLINE_FROM_END, SERVO_W / 2]])
pv.add_patch(Polygon(D.place(servo, 0, -S), fc=D.PAPER, ec=D.INK, lw=D.MED, zorder=2))
pv.text(-22, -S, "MG996R", fontproperties=D.LABEL_M, fontsize=5.6, color=D.INK,
        ha="center", va="center", zorder=3)
arm = np.array([[-LEVER - 4, -4], [KP_D / 2 + 7, -4], [KP_D / 2 + 7, 4], [-LEVER - 4, 4]])
for a, alpha, lw in ((-STEER, 0.35, D.HAIR), (STEER, 0.35, D.HAIR), (0, 1, D.MED)):
    col = D.VERM
    pv.add_patch(Polygon(D.place(tire, 0, 0, a), fill=False, ls=D.DASH,
                         ec=D.GREY if a == 0 else D.VERM, lw=D.THIN if a == 0 else D.HAIR,
                         alpha=0.8 if a == 0 else alpha, zorder=1))
    pv.add_patch(Polygon(D.place(arm, 0, 0, a), fc=D.VERM, alpha=0.25 * alpha, ec=col, lw=lw,
                         zorder=4))
    p = D.place([[-LEVER, 0]], 0, 0, a)[0]
    q = D.place([[-LEVER, 0]], 0, -S, a)[0]
    pv.plot([0, p[0]], [0, p[1]], lw=lw, c=D.VERM, alpha=alpha, zorder=5)
    pv.plot([0, q[0]], [-S, q[1]], lw=lw, c=D.INK, alpha=alpha, zorder=5)       # horn
    pv.plot([p[0], q[0]], [p[1], q[1]], lw=D.MED if a == 0 else D.THIN, c=D.INK, alpha=alpha,
            zorder=6)                                                          # link
    for c in (p, q):
        pv.add_patch(Circle(c, 1.6, fc=D.PAPER, ec=D.INK, lw=D.HAIR, alpha=alpha, zorder=7))
for c in ((0, 0), (0, -S)):
    pv.add_patch(Circle(c, 3, fc=D.PAPER, ec=D.INK, lw=D.THIN, zorder=8))
D.centerline(pv, (-65, 0), (50, 0)); D.centerline(pv, (0, -70), (0, 50))
D.dim(pv, -S, 0, 38, f"{S:.0f}", horiz=False, tick=2)
D.angle_dim(pv, (0, 0), 30, 90, 90 + STEER, f"{STEER:.0f}°")
D.leader(pv, (-LEVER / 2, -S / 2), (-55, -20), "link", ha="center")
D.leader(pv, (-8, -S - 1), (-50, -62), "horn", ha="center")
D.leader(pv, (-LEVER + 2, 1), (-50, 20), "yoke lever", col=D.VERM, ha="center")
D.leader(pv, (12, 30), (40, 45), "tire below  (±45° ghosted)", ha="center")

# ============================ FACE PLATE =========================================
fv = D.view(fig, [0.81, 0.46, 0.16, 0.42], (-22, 22), (10, 95), "FACE PLATE",
            "looking inboard", grid=10)
fv.add_patch(Polygon([[-16, AXLE - 16], [16, AXLE - 16], [16, ARM_Z0], [-16, ARM_Z0]],
                     fc=D.VERM, alpha=0.15, ec=D.VERM, lw=D.MED))
fv.add_patch(Circle((0, GB_Z), GB_D / 2, fc="none", ec=D.INK, lw=D.THIN, ls=D.DASH))
fv.add_patch(Circle((0, AXLE), 5, fc=D.PAPER, ec=D.INK, lw=D.THIN))
fv.add_patch(Circle((0, AXLE), 2, fc=D.INK, ec=D.INK))
for dy in (-BOLT_SPACING / 2, BOLT_SPACING / 2):
    fv.add_patch(Circle((dy, GB_Z), 1.7, fc=D.PAPER, ec=D.INK, lw=D.THIN))
D.label(fv, 0, GB_Z + 16, f"M3 x2 · {BOLT_SPACING:.0f} c-c?", size=5)

# ============================ SCHEDULE + TITLE ===================================
D.schedule(fig, [0.60, 0.17, 0.355, 0.2], [
    ("Servo drive", f"1:1 parallelogram, {LEVER:.0f} mm arms, {S:.0f} mm link"),
    ("Transmission angle at full lock", f"{trans:.0f}°  (fine above ~40°)"),
    ("Top of corner above ground", f"{TOP:.0f} mm  (was 175 stacked)"),
    ("Tire -> gearbox gap / needed", f"{GAP:.0f}? / {PLATE_T + RUN_CLEAR:.0f} mm"),
    ("M3 spacing / shaft offset", f"{BOLT_SPACING:.0f} / {SHAFT_OFF:.0f} mm  VERIFY"),
], warn={"Tire -> gearbox gap / needed", "M3 spacing / shaft offset"},
   legend=[(D.VERM, "steers (yoke)", "-"), (D.STEEL, "moves with suspension", "-"),
           (D.INK, "bought parts", "-")])
D.title_block(fig, "ggGridRunner", "corner module  —  study 02", date="2026-09-24")
D.save(fig, os.path.join(os.path.dirname(__file__), "corner_module_detail.png"))
