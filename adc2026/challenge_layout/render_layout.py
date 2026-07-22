"""
Render a challenge layout for the 2026 SKKU AI AutoDriving track.

Reads the blueprint-derived centerline + mission elements from the GitHub
project's track.yaml and draws the 4 competition challenges onto the real
track geometry:
    1. Time trial  (shortest 2-lap time, lane 2)
    2. Obstacle avoidance
    3. Traffic-signal stop & go (crosswalk)
    4. Perpendicular (T) parking
"""
import os
import numpy as np
import yaml
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Patch, Rectangle, FancyArrow
from matplotlib.lines import Line2D

HERE = os.path.dirname(os.path.abspath(__file__))
TRACK = os.path.join(HERE, "..", "..", "..", "..", "tmp", "adc_repo",
                     "carla_autodrive", "config", "track.yaml")
# fall back to absolute clone path
if not os.path.exists(TRACK):
    TRACK = "/tmp/adc_repo/carla_autodrive/config/track.yaml"

with open(TRACK) as f:
    cfg = yaml.safe_load(f)

pts = np.array([[p["x"], p["y"]] for p in cfg["centerline"]["points"]], float)
road_w = cfg["dimensions"]["road_width_mm"]          # 850 per lane
elements = cfg["elements"]

# cumulative arclength (mm)
seg = np.linalg.norm(np.diff(pts, axis=0), axis=1)
s = np.concatenate([[0], np.cumsum(seg)])
total = s[-1]

centroid = pts.mean(axis=0)

def at_s(s_mm):
    s_mm = s_mm % total
    i = np.searchsorted(s, s_mm) - 1
    i = np.clip(i, 0, len(pts) - 2)
    t = (s_mm - s[i]) / max(seg[i], 1e-6)
    p = pts[i] * (1 - t) + pts[i + 1] * t
    tang = pts[i + 1] - pts[i]
    tang = tang / (np.linalg.norm(tang) + 1e-9)
    return p, tang

def outward_normal(p, tang):
    n = np.array([-tang[1], tang[0]])
    if np.dot(n, p - centroid) < 0:   # make it point away from loop centre
        n = -n
    return n

# Build inner / divider / outer edges (reference centerline = inner solid line)
tangs = np.gradient(pts, axis=0)
tangs /= (np.linalg.norm(tangs, axis=1, keepdims=True) + 1e-9)
norms = np.stack([-tangs[:, 1], tangs[:, 0]], axis=1)
flip = np.sum(norms * (pts - centroid), axis=1) < 0
norms[flip] *= -1
inner = pts
divider = pts + norms * road_w
outer = pts + norms * 2 * road_w

# ---------------------------------------------------------------- plot
fig, ax = plt.subplots(figsize=(13, 11))
ax.set_aspect("equal")
ax.invert_yaxis()              # image y points down -> match blueprint
ax.axis("off")

# road band
band = np.vstack([inner, outer[::-1]])
ax.fill(band[:, 0], band[:, 1], color="#3a3a3a", zorder=1)
ax.plot(inner[:, 0], inner[:, 1], color="white", lw=2, zorder=3)
ax.plot(outer[:, 0], outer[:, 1], color="white", lw=2, zorder=3)
ax.plot(divider[:, 0], divider[:, 1], color="white", lw=1.2, ls=(0, (8, 8)), zorder=3)

C = dict(tt="#1f77b4", obs="#d62728", sig="#2ca02c", park="#9467bd")

def lane_point(s_mm, lane):
    """centre of lane 1 (inner) or lane 2 (outer) at arclength s."""
    p, tang = at_s(s_mm)
    n = outward_normal(p, tang)
    off = 0.5 * road_w if lane == 1 else 1.5 * road_w
    return p + n * off, tang, n

# ---- 1. START / FINISH  + time trial banner
sl = elements["start_line"]["s"]
p, tang, n = lane_point(sl, 2)
edge = outward_normal(*at_s(sl))
a = p - edge * road_w * 0.6
b = p + edge * road_w * 0.6
ax.plot([a[0], b[0]], [a[1], b[1]], color="yellow", lw=5, zorder=5)
ax.annotate("START / FINISH\n(lane 2)", p, p + np.array([1700, -200]),
            color=C["tt"], fontsize=11, weight="bold",
            arrowprops=dict(arrowstyle="->", color=C["tt"]))
# CCW direction arrow
pd, td = at_s(sl + 600)
ax.add_patch(FancyArrow(pd[0], pd[1], -td[0]*900, -td[1]*900,
             width=120, head_width=420, color=C["tt"], zorder=6, length_includes_head=True))

# ---- 2. OBSTACLE avoidance
def dot(s_mm, lane, color, label):
    p, _, _ = lane_point(s_mm, lane)
    ax.scatter(*p, s=420, marker="s", color=color, edgecolor="black",
               linewidth=1.3, zorder=6)
    ax.annotate(label, p, fontsize=8, color="white", ha="center", va="center",
                weight="bold", zorder=7)
    return p

o1 = dot(elements["obstacle_1"]["s"], 1, C["obs"], "1")
for k, pr in enumerate(elements["obstacle_2_presets"]):
    dot(pr["s"], pr["lane"], "#ff9896", "2")
for k, pr in enumerate(elements["obstacle_3_presets"]):
    dot(pr["s"], pr["lane"], "#ff9896", "3")
ax.annotate("OBSTACLE AVOIDANCE\nobs1 fixed (lane1) +\nobs2/obs3 random presets",
            o1, o1 + np.array([2200, 400]), color=C["obs"], fontsize=10,
            weight="bold", arrowprops=dict(arrowstyle="->", color=C["obs"]))

# ---- 3. TRAFFIC SIGNAL + crosswalk
cw = elements["crosswalk"]["s"]
pc, tc = at_s(cw)
nc = outward_normal(pc, tc)
# zebra stripes spanning the road
for j in range(5):
    base = inner_pt = pc + nc * (j * (2*road_w/5))
    s0 = base - tc * 450
    s1 = base + tc * 450
    ax.plot([s0[0], s1[0]], [s0[1], s1[1]], color="white", lw=6, zorder=4)
# stop line
sp = pc - tc * 700
ax.plot([sp[0]-nc[0]*1700, sp[0]], [sp[1]-nc[1]*1700, sp[1]], color="white", lw=4, zorder=4)
# traffic light marker (right side)
tl = pc + nc * (2*road_w + 600)
ax.scatter(*tl, s=260, marker="o", color=C["sig"], edgecolor="black", zorder=7)
ax.annotate("TRAFFIC SIGNAL\nstop on RED before crosswalk,\ngo within 5 s of GREEN",
            pc, pc + np.array([-5200, -300]), color=C["sig"], fontsize=10,
            weight="bold", arrowprops=dict(arrowstyle="->", color=C["sig"]))

# ---- 4. PARKING (perpendicular / T)
for zi, key in enumerate(["parking_zone1", "parking_zone2"], start=1):
    z = elements[key]["slot"]
    cx, cy, h = z["x"], z["y"], np.deg2rad(z["heading_deg"])
    w, L = z["width_mm"], z["length_mm"]
    dx, dy = np.cos(h), np.sin(h)        # slot forward
    px, py = -dy, dx                     # slot lateral
    corners = []
    for sgnL in (-0.5, 0.5):
        for sgnW in (0.5, -0.5):
            corners.append([cx + dx*L*sgnL + px*w*sgnW,
                            cy + dy*L*sgnL + py*w*sgnW])
    corners = np.array(corners)[[0, 1, 3, 2]]
    ax.fill(corners[:, 0], corners[:, 1], color=C["park"], alpha=0.35, zorder=5)
    ax.plot(np.append(corners[:, 0], corners[0, 0]),
            np.append(corners[:, 1], corners[0, 1]),
            color=C["park"], lw=2, zorder=6)
    ax.annotate(f"P{zi}", (cx, cy), color=C["park"], fontsize=11, weight="bold",
                ha="center", va="center", zorder=7)
ax.annotate("T-PARKING\n950 x 1500 mm slot,\nreverse in, hold 3-5 s, pull out",
            (elements["parking_zone1"]["slot"]["x"], elements["parking_zone1"]["slot"]["y"]),
            (5200, 10600), color=C["park"], fontsize=10, weight="bold",
            arrowprops=dict(arrowstyle="->", color=C["park"]))

legend = [
    Line2D([0], [0], color="yellow", lw=4, label="1. Time trial - 2 laps CCW, lane 2, <4 min"),
    Patch(facecolor=C["obs"], label="2. Obstacle avoidance (obs1 fixed + obs2/3 random)"),
    Line2D([0], [0], marker="o", color="w", markerfacecolor=C["sig"], markersize=12,
           label="3. Traffic signal stop & go @ crosswalk"),
    Patch(facecolor=C["park"], alpha=0.5, label="4. Perpendicular (T) parking P1/P2"),
]
ax.legend(handles=legend, loc="upper left", fontsize=11, framealpha=0.9)
ax.set_title("2026 SKKU AI AutoDriving - Challenge Layout (blueprint-derived geometry)",
             fontsize=14, weight="bold")

out = os.path.join(HERE, "challenge_layout.png")
fig.tight_layout()
fig.savefig(out, dpi=130, bbox_inches="tight")
print("saved", out)
print(f"track length = {total/1000:.1f} m (scaled mm) ; elements = {list(elements)}")
