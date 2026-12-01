"""Basic schematic of the plain base (trackball_base_plain.stl): a top view cut just
below the PCB plane, a long section through the middle and a cross section through the
pins, with the main heights.  Heights are from the box's flat bottom (z = 0).
Run: python3 docs/base_schema.py  ->  docs/base_schema.png"""
import os, sys
import numpy as np, trimesh, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon as P
from shapely.geometry import Polygon
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import build as B

m = trimesh.load("trackball_base_plain.stl")
Z0 = B.Z0
lvl = dict(floor=B.ZF - Z0, pcb=B.ZPCB - Z0, rim=B.SEAM - Z0, raised=B.SEAM + B.LIP_H - Z0,
           lip=B.SEAM + B.LIP_H + B.SKIRT_H - Z0, top=B.Z_TOP - Z0)

def polys(origin, normal, to2d):
    s = m.section(plane_origin=origin, plane_normal=normal)
    if s is None:
        return []
    out = []
    for ent in s.discrete:
        out.append(np.array([to2d(p) for p in ent]))
    return out

fig = plt.figure(figsize=(16, 10))
gs = fig.add_gridspec(2, 2, width_ratios=[1.35, 1], height_ratios=[1, 1])
LC, FC = "#555", "#e6e6e6"

# ---- top view: cut just below the PCB plane, plus outer outline and PCB ----
ax = fig.add_subplot(gs[:, 0])
zc = lvl["pcb"] - 0.3
s = m.section(plane_origin=[0, 0, zc], plane_normal=[0, 0, 1])
p2, T = s.to_2D()
for poly in p2.polygons_full:
    def tr(c):
        c = np.c_[np.asarray(c), np.zeros(len(c)), np.ones(len(c))] @ T.T
        return c[:, :2]
    ax.add_patch(P(tr(poly.exterior.coords), fc=FC, ec=LC, lw=1))
    for h in poly.interiors:
        ax.add_patch(P(tr(h.coords), fc="w", ec=LC, lw=1))
outer = np.array(B.RIM.buffer(B.SKIRT_OUT, 32).exterior.coords)
ax.plot(*outer.T, color=LC, lw=1.2)
ax.plot(*np.array(B.RIM.exterior.coords).T, color="#aaa", lw=.8, ls=":")
pcb = np.array(Polygon(B.PCB_SHAPE).exterior.coords)
ax.plot(*pcb.T, color="tab:green", lw=1.4, ls="--")
for (x, y), d in zip(B.PCB_HOLES, (1.9, 1.6)):
    ax.add_patch(plt.Circle((x, y), d / 2, fc="none", ec="tab:green", lw=1))
ux = (B.USB_X[0] + 0.6, B.USB_X[1] - 0.6); uy = (B.USB_Y0 + 0.2, B.USB_Y0 + 4.2)
ax.add_patch(plt.Rectangle((ux[0], uy[0]), ux[1] - ux[0], uy[1] - uy[0], fc="none", ec=LC, ls="--", lw=1))
ax.text(np.mean(B.WIN_X), B.YU - 1.9, "opening above the %.1f mm sill" % B.SILL_H, ha="center", fontsize=8, color="#555")
ax.text(B.XH - 4.5, 0, "HINGE\nEND", ha="center", va="center", fontsize=10, weight="bold", color="#777")
ax.text(B.XS + 4.5, 0, "SCREW\nEND", ha="center", va="center", fontsize=10, weight="bold", color="#777")
ax.text(0, B.YU - 4.2, "USB-C / SWITCH SIDE (opening)", ha="center", fontsize=10, weight="bold", color="#777")
ax.text(0, B.YB + 3.6, "BATTERY SIDE", ha="center", fontsize=10, weight="bold", color="#777")
notes = [((B.PCB_HOLES[0][0], B.PCB_HOLES[0][1]), (6, 0.5), "pin B Ø1.0\n(hole Ø1.9)"),
         ((B.PCB_HOLES[1][0], B.PCB_HOLES[1][1]), (-4, 4.5), "pin A Ø1.0\n(hole Ø1.6)"),
         ((B.XS - B.SCREW_EDGE, B.SCREW_DY / 2), (6, 12.5), "screw boss"),
         ((B.XS - B.SCREW_EDGE, -B.SCREW_DY / 2), (6, -13), "screw boss"),
         ((np.mean(ux), np.mean(uy)), (-3, -6.5), "USB-C support block\n(below cut, %.1f high)" % (B.ZPCB - B.USB_BELOW - B.CLR - Z0)),
         ((0, 10.7), (-2, 10.7), "battery bay"),
         ((B.XH + 2.0, 0), (-12, -2), "hinge (tabs at rim)"),
         ((B.XS + 0.3, np.mean(B.BTN_Y)), (B.XS + 5.5, 9), "side-button\nhole"),
         ((-14.6, 6.9), (-9.5, 12.5), "side support"),
         ((-14.6, -4.4), (-11, -8.5), "side support"),
         ((5.5, 7.4), (2, 3.5), "rail")]
for xy, txt_xy, t in notes:
    ax.annotate(t, xy, txt_xy, fontsize=8, ha="center", arrowprops=dict(arrowstyle="-", lw=.6, color="#888"))
ax.plot([], [], color="tab:green", ls="--", label="PCB outline")
ax.plot([], [], color="#aaa", ls=":", label="top-shell rim")
ax.legend(loc="lower right", fontsize=8)
ax.plot([B.XH - 2, B.XS + 2], [0, 0], "r-.", lw=.7); ax.text(B.XS + 2.2, 0.4, "A", color="r", fontsize=11)
xs = B.PCB_HOLES[0][0]
ax.plot([xs, xs], [B.YU - 2, B.YB + 2], "b-.", lw=.7); ax.text(xs + 0.3, B.YB + 2.2, "B", color="b", fontsize=11)
dx = (B.XS + B.SKIRT_OUT) - (B.XH - B.SKIRT_OUT); dy = (B.YB + B.SKIRT_OUT) - (B.YU - B.SKIRT_OUT)
ax.set_title("TOP VIEW, cut at z = %.1f (just under the PCB)   outside %.1f x %.1f mm" % (zc, dx, dy), fontsize=11)
ax.set_aspect("equal"); ax.set_xlim(B.XH - 9, B.XS + 9); ax.set_ylim(B.YU - 6, B.YB + 6)
ax.grid(alpha=.25); ax.set_xticks(range(-20, 21, 5)); ax.set_yticks(range(-15, 16, 5))

# ---- sections ----
def section(ax, normal, origin, to2d, title, xr, color):
    for poly in polys(origin, normal, to2d):
        ax.fill(*poly.T, fc=FC, ec=LC, lw=1)
    for k, z in lvl.items():
        ax.axhline(z, color="#bbb", lw=.6, ls=":")
        if k == "lip":
            continue
        name = "lip %.1f / top" % lvl["lip"] if k == "top" else k
        ax.text(xr[1] + 0.4, z, "%s %.1f" % (name, z), fontsize=8, va="center")
    ax.axhspan(lvl["pcb"], lvl["pcb"] + B.PCB_T, color="tab:green", alpha=.25, lw=0)
    ax.set_title(title, fontsize=10, color=color); ax.set_aspect("equal")
    ax.set_xlim(*xr); ax.set_ylim(-1.5, lvl["top"] + 2); ax.grid(alpha=.2)

ax2 = fig.add_subplot(gs[0, 1])
section(ax2, [0, 1, 0], [0, 0, 0], lambda p: (p[0], p[2]),
        "SECTION A (long axis, y = 0): hinge end left, screw end right", (B.XH - 3, B.XS + 3), "r")
ax3 = fig.add_subplot(gs[1, 1])
section(ax3, [1, 0, 0], [xs, 0, 0], lambda p: (p[1], p[2]),
        "SECTION B (across, x = %.1f through pin B): USB side left, battery right" % xs, (B.YU - 3, B.YB + 3), "b")
ax3.text(B.YU - 2.5, lvl["pcb"] + 0.5, "PCB", color="tab:green", fontsize=8)
plt.tight_layout(); plt.savefig("docs/base_schema.png", dpi=90)
