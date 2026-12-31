"""Regenerates the figures in ../figures from the controller's parameters and the DH model."""
import math, numpy as np, matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle
import ur5_kinematics as k

NAVY, GREY, RED, GRN, BLU, ORG = "#14213D", "#8D99AE", "#C62828", "#2E7D32", "#1E50C8", "#F59E0B"

# 1. top view of the cell
fig, ax = plt.subplots(figsize=(9, 5.4), dpi=170)
x = lambda *a, **kw: ax.plot(*a, color=GREY, lw=14, alpha=.45, solid_capstyle="butt", **kw)
x([0.45, -1.35], [-0.9, -0.9]); x([-1.35, 0], [-0.5, -0.5])
ph = np.linspace(math.pi/2, 3*math.pi/2, 60); x(-1.35+0.2*np.cos(ph), -0.7+0.2*np.sin(ph))
for p, q in [((0.3,-0.9),(-0.2,-0.9)), ((-1.0,-0.5),(-0.6,-0.5))]:
    ax.annotate("", q, p, arrowprops=dict(arrowstyle="->", lw=2, color=NAVY))
ax.add_patch(Circle((0,0), 0.85, fill=False, ls="--", color=GREY)); ax.text(0.62, 0.66, "UR5 reach 0.85 m", fontsize=8, color=NAVY)
ax.add_patch(Circle((0,0), 0.09, color=NAVY)); ax.text(0.12, 0, "UR5 + suction cup", va="center")
for bx, c, n in [(-0.3,RED,"RED"), (0,GRN,"GREEN"), (0.3,BLU,"BLUE")]:
    ax.add_patch(Rectangle((bx-0.11, 0.44), 0.22, 0.22, color=c, alpha=.85)); ax.text(bx, 0.55, n, ha="center", va="center", color="white", fontsize=8, weight="bold")
ax.plot(-0.35, -0.5, "s", ms=11, color=ORG); ax.text(-0.35, -0.38, "vision sensor", ha="center")
ax.plot(0, -0.5, "X", ms=10, color=NAVY); ax.text(0.04, -0.38, "pick point", ha="left")
ax.text(0.45, -1.07, "brick feed (start)", ha="right"); ax.text(-1.35, -1.07, "U-turn", ha="center")
ax.set_xlim(-1.75, 1.15); ax.set_ylim(-1.15, 0.9); ax.set_aspect("equal"); ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
fig.tight_layout(); fig.savefig("../figures/cell_layout.png"); plt.close(fig)

# 2. DH frames at the home pose
q = k.preferred(k.ik(k.tool_pose(k.WAYPOINTS["Home / above pick"])))
q0 = k.OFFSET
fig = plt.figure(figsize=(8, 6), dpi=170); ax = fig.add_subplot(projection="3d")
T = k.T_WB.copy(); Ts = [T]
for i in range(6):
    T = T @ k.dh(q0[i], k.D[i], k.A[i], k.ALPHA[i]); Ts.append(T)
P = np.array([t[:3,3] for t in Ts] + [(Ts[-1] @ k.T_6T)[:3,3]])
ax.plot(*P.T, "-o", color=NAVY, lw=3, ms=5)
for i, t in enumerate(Ts):
    o = t[:3,3]
    ax.quiver(*o, *t[:3,2], length=0.1, color=BLU); ax.quiver(*o, *t[:3,0], length=0.1, color=RED)
    side = {4: (-0.13, 0, -0.07), 5: (0, 0, 0.11), 6: (-0.18, 0, 0.0)}.get(i, (0.04, 0, 0.02))
    ax.text(*(o+side), f"{{{i}}}", fontsize=11, weight="bold")
ax.set_xlim(-.55,.35); ax.set_ylim(-.45,.45); ax.set_zlim(.7,1.8); ax.set_box_aspect((.9,.9,1.1))
ax.view_init(14, -68); ax.set_xlabel("x"); ax.set_ylabel("y"); ax.set_zlabel("z (m)")
ax.set_title("DH frames, scene zero pose (red = x axis, blue = z axis)", fontsize=10)
fig.tight_layout(); fig.savefig("../figures/dh_frames.png"); plt.close(fig)

# 3. joint angles over one RED cycle, following the script's path and timing
P0, K, B, L = (0,-.5,.95), (0,-.5,.7736), (-.3,.55,.95), (-.3,.55,.83)
segs = [(P0,K,"lin"),(K,P0,"lin"),(P0,B,"cyl"),(B,L,"lin"),(L,B,"lin"),(B,P0,"cyl")]
def point(p0,p1,m,s):
    if m == "lin": return [a+(b-a)*s for a,b in zip(p0,p1)]
    a0,a1 = math.atan2(p0[1],p0[0]), math.atan2(p1[1],p1[0]); r0,r1 = math.hypot(*p0[:2]), math.hypot(*p1[:2])
    a, r = a0+(a1-a0)*s, r0+(r1-r0)*s
    return [r*math.cos(a), r*math.sin(a), p0[2]+(p1[2]-p0[2])*s]
def duration(p0,p1,m):
    if m == "lin": d = math.dist(p0,p1)
    else:
        a0,a1 = math.atan2(p0[1],p0[0]), math.atan2(p1[1],p1[0]); r0,r1 = math.hypot(*p0[:2]), math.hypot(*p1[:2])
        d = abs(a1-a0)*(r0+r1)/2 + abs(r1-r0) + abs(p1[2]-p0[2])
    return max(0.25, 1.5*d/0.6)
q = q - np.array([2*np.pi,0,0,0,0,0])   # J1 = -193 deg keeps the sweep inside +/-360
ts, qs, t0, prev = [], [], 0.0, q
for p0,p1,m in segs:
    Td = duration(p0,p1,m)
    for u in np.linspace(0,1,int(Td/0.01)+1)[1:]:
        sols = k.ik(k.tool_pose(point(p0,p1,m,u*u*(3-2*u))))
        wrap = lambda s: prev + (s-prev+np.pi) % (2*np.pi) - np.pi
        prev = min((wrap(s) for s in sols), key=lambda s: np.abs(s-prev).sum())
        ts.append(t0+u*Td); qs.append(prev)
    t0 += Td
ts, qs = np.array(ts), np.degrees(np.array(qs))
speed = np.abs(np.diff(qs,axis=0)/np.diff(ts)[:,None]).max(axis=0)
print("cycle", round(t0,2), "s; peak joint speeds deg/s", speed.round(1))
fig, ax = plt.subplots(figsize=(9, 4.4), dpi=170)
for i in range(6): ax.plot(ts, qs[:,i], lw=1.8, label=f"J{i+1}")
ax.set_xlabel("time in cycle (s)"); ax.set_ylabel("DH joint angle (deg)"); ax.grid(alpha=.3); ax.legend(ncol=6, fontsize=8, loc="upper center", bbox_to_anchor=(.5,1.11), frameon=False)
fig.tight_layout(); fig.savefig("../figures/joint_trajectory_red.png"); plt.close(fig)
