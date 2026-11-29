"""Dimensioned outline of the trackball PCB (HG66-8208BV3), traced from the top-down
test-fit photo (ref/pcb_test_fit.webp), and the same outline drawn over that photo.
Accuracy about +-0.5 mm (photo, scale from the two screw holes 17.5 mm apart).
Run: python3 docs/pcb_drawings.py  ->  docs/pcb_outline.png, docs/pcb_photo_dims.png"""
import numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon as P, Circle, Rectangle
from PIL import Image

# camera model for the test-fit photo (top-down; screw holes give scale and position)
UC, VC = 1536, 2040
S1_IMG, S1_BOX = np.array([1041.25, 1229.]), np.array([14.01, -8.75])
S_BOSS, S_PCB = 476.5 / 17.5, 26.5            # px/mm at the screw tops / at the PCB
M = np.array([[-1., 0.], [0., 1.]])           # photo is rotated 180 deg
WC = S1_BOX - np.linalg.solve(M, (S1_IMG - [UC, VC]) / S_BOSS)
to_mm = lambda p: WC + np.linalg.solve(M, (np.array(p, float) - [UC, VC]) / S_PCB)
to_px = lambda w: np.array([UC, VC]) + S_PCB * (np.atleast_2d(w) - WC) @ M.T

# PCB edge points picked on the photo (full-res pixels), going round the board
EDGE_PX = [(1067, 1360), (1067, 1620), (1128, 1620), (1128, 1690), (1860, 1690), (1860, 1450),
           (1857, 1400), (1848, 1350), (1840, 1300), (1830, 1250), (1803, 1200), (1770, 1183),
           (1130, 1183), (1130, 1360)]
HOLES_PX = [(1647.5, 1493.5), (1310.75, 1641.5)]
USB_PX = (1499, 1721, 1140)                   # shell u-range and mouth v
edge_mm = np.array([to_mm(p) for p in EDGE_PX])   # traced edges (used for the photo overlay)
import sys, os; sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from build import PCB_LOCAL, HOLES_LOCAL, USB_LOCAL   # caliper-measured model used by build.py
L = np.array(PCB_LOCAL)
holes = [np.array(h) for h in HOLES_LOCAL]
HOLE_D = (2.06, 1.74)
W_, H_ = L[:, 0].max(), L[:, 1].max()
usb = USB_LOCAL[:2]; usb_y0 = USB_LOCAL[2]

fig, ax = plt.subplots(figsize=(10.5, 7.2))
ax.add_patch(P(L, closed=True, fc="#3a9a5b", ec="k", lw=1.5, alpha=.85))
for h, d in zip(holes, HOLE_D):
    ax.add_patch(Circle(h, d / 2, fc="w", ec="k")); ax.plot(*h, "k+")
ax.add_patch(Rectangle((min(usb), usb_y0), abs(usb[1] - usb[0]), 8.0, fc="#bbb", ec="k", alpha=.85))
ax.text(np.mean(usb), usb_y0 + 4.5, "USB-C\n%.1f wide" % abs(usb[1] - usb[0]), ha="center", va="center", fontsize=8)

def dim(a, b, off, txt, vert=False):
    a, b = np.array(a, float), np.array(b, float)
    d = np.array([off, 0] if vert else [0, off]); a2, b2 = a + d, b + d
    ax.annotate("", a2, b2, arrowprops=dict(arrowstyle="<->", lw=1))
    for p, q in ((a, a2), (b, b2)):
        ax.plot([p[0], q[0]], [p[1], q[1]], "k:", lw=.6)
    m = (a2 + b2) / 2
    if vert:
        ax.text(m[0] + (0.5 if off > 0 else -0.5), m[1], txt, ha="left" if off > 0 else "right", va="center", fontsize=9)
    else:
        ax.text(m[0], m[1] + (0.4 if off > 0 else -0.4), txt, ha="center", va="bottom" if off > 0 else "top", fontsize=9)

yt0, yt1 = L[1, 1], L[0, 1]                    # tongue edges
xn = L[2, 0]                                   # notch inner edge
dim((0, H_), (W_, H_), 2.0, "%.1f overall" % W_)
dim((W_, 0), (W_, H_), 5.0, "%.1f overall" % H_, vert=True)
dim((W_, yt1), (W_, yt0), 1.6, "%.1f tongue" % (yt0 - yt1), vert=True)
dim((xn, 0), (W_, 0), -2.4, "%.1f" % (W_ - xn))
dim((0, 0), (xn, 0), -2.4, "%.1f" % xn)
ax.text(1.2, 0.8, "rounded\ncorner", fontsize=7)
for h, d in zip(holes, HOLE_D):
    ax.text(h[0], h[1] - 1.4, "Ø%.2f (%.2f, %.2f)" % (d, *h), ha="center", va="top", fontsize=8)
ax.plot(*zip(*holes), "k--", lw=.7); m = (holes[0] + holes[1]) / 2
ax.text(m[0], m[1] + .6, "%.2f c-c" % np.linalg.norm(holes[0] - holes[1]), fontsize=8, ha="center")
for x, y, t in ((W_ / 2, -6.6, "USB / switch edge"), (W_ / 2, H_ + 4.3, "battery edge"),
                (-4.5, H_ / 2, "hinge\nend"), (W_ + 10.5, H_ / 2, "screw\nend")):
    ax.text(x, y, t, ha="center", va="center", fontsize=9, color="#555")
ax.text(W_ / 2, 7.2, "component side up · 1.0 thick (\"FR4-1MM\" on silk)\n~4 mm parts on top, ~3 mm side button below\nholes and size: calipers; outline shape: traced from photo",
        ha="center", fontsize=8, color="w")
ax.set_xlim(-8, W_ + 14); ax.set_ylim(-8.5, H_ + 6); ax.set_aspect("equal"); ax.axis("off")
ax.set_title("Trackball PCB HG66-8208BV3, top view (mm; origin = hinge end / USB edge)", fontsize=10)
plt.tight_layout(); plt.savefig("docs/pcb_outline.png", dpi=110); plt.close(fig)

# ---- the traced outline over the photo (photo-scale numbers, about +-0.5) ----
im = Image.open("ref/pcb_test_fit.webp").convert("RGB")
crop = (1000, 1100, 1920, 1780)
fig, ax = plt.subplots(figsize=(9, 6.8))
ax.imshow(im.crop(crop), extent=(crop[0], crop[2], crop[3], crop[1]))
ax.add_patch(P(np.array(EDGE_PX), closed=True, fc="none", ec="yellow", lw=2))
def pdim(a, b, txt, n):
    a, b = np.array(a, float), np.array(b, float); n = np.array(n, float)
    ax.annotate("", a + n, b + n, arrowprops=dict(arrowstyle="<->", color="yellow", lw=1.6))
    ax.text(*((a + b) / 2 + n * 1.8), txt, color="yellow", fontsize=12, ha="center", va="center", weight="bold")
pdim((1067, 1720), (1860, 1720), "%.1f" % W_, (0, 25))
pdim((1890, 1183), (1890, 1690), "%.1f" % H_, (0, 0))
pdim((1040, 1360), (1040, 1620), "%.1f" % (yt0 - yt1), (0, 0))
for h in HOLES_PX:
    ax.add_patch(Circle(h, 27, fc="none", ec="cyan", lw=1.5))
ax.plot(*zip(*HOLES_PX), "c--", lw=1)
ax.text(np.mean([h[0] for h in HOLES_PX]), np.mean([h[1] for h in HOLES_PX]) - 25,
        "%.1f c-c" % np.linalg.norm(holes[0] - holes[1]), color="cyan", fontsize=11, ha="center", weight="bold")
ax.set_xlim(crop[0], crop[2]); ax.set_ylim(crop[3] + 60, crop[1]); ax.axis("off")
ax.set_title("Traced PCB outline (yellow) and holes (cyan) on your test-fit photo, mm", fontsize=10)
plt.tight_layout(); plt.savefig("docs/pcb_photo_dims.png", dpi=100); plt.close(fig)
print("overall %.2f x %.2f, tongue %.2f wide x %.2f long, holes %s, c-c %.2f, usb %.2f wide"
      % (W_, H_, yt0 - yt1, W_ - xn, [tuple(np.round(h, 2)) for h in holes], np.linalg.norm(holes[0] - holes[1]), abs(usb[1] - usb[0])))
