"""Forward and inverse kinematics of the UR5 used in the LEGO colour sorter (standard DH)."""
import numpy as np

D1, D4, D5, D6 = 0.089159, 0.10915, 0.09465, 0.0823
A2, A3 = -0.425, -0.39225
A = [0, A2, A3, 0, 0, 0]
D = [D1, 0, 0, D4, D5, D6]
ALPHA = [np.pi/2, 0, 0, np.pi/2, -np.pi/2, 0]
# DH angle = CoppeliaSim joint angle + OFFSET (the scene's zero pose is the arm pointing up)
OFFSET = np.array([0, -np.pi/2, 0, -np.pi/2, 0, 0])

def dh(theta, d, a, alpha):
    c, s, ca, sa = np.cos(theta), np.sin(theta), np.cos(alpha), np.sin(alpha)
    return np.array([[c, -s*ca,  s*sa, a*c],
                     [s,  c*ca, -c*sa, a*s],
                     [0,  sa,    ca,   d],
                     [0,  0,     0,    1]])

def rz(t):
    return dh(t, 0, 0, 0)

# World <- DH base frame, measured from the scene
T_WB = np.eye(4); T_WB[:3, 3] = [0, 0, 0.73539]; T_WB = T_WB @ rz(-np.pi/2)
TOOL_LEN = 0.0635   # flange (DH frame 6) to suction tip, along z6

def fk6(q):
    """Base -> flange for DH joint angles q."""
    T = np.eye(4)
    for i in range(6):
        T = T @ dh(q[i], D[i], A[i], ALPHA[i])
    return T

# Fixed rotation flange -> UR5_tip dummy (at zero pose the tip has z = -X world, x = +Z world)
_R_tip_zero = np.column_stack([[0, 0, 1], [0, 1, 0], [-1, 0, 0]])
T_6T = np.eye(4)
T_6T[:3, :3] = (T_WB @ fk6(OFFSET))[:3, :3].T @ _R_tip_zero
T_6T[2, 3] = TOOL_LEN

def fk_world(q):
    return T_WB @ fk6(q) @ T_6T

def tool_pose(p):
    """Same target as toolMatrix() in the Lua script: tool pointing down, yaw follows the base."""
    T = rz(np.arctan2(p[1], p[0])) @ dh(0, 0, 0, np.pi)
    T[:3, 3] = p
    return T

def ik(T_world_tip):
    """All closed-form solutions (up to 8) as DH joint angles."""
    T = np.linalg.inv(T_WB) @ T_world_tip @ np.linalg.inv(T_6T)
    R, p = T[:3, :3], T[:3, 3]
    p05 = p - D6*R[:, 2]
    r = np.hypot(p05[0], p05[1])
    if r < D4:
        return []
    sols = []
    for s1 in (1, -1):
        q1 = np.arctan2(p05[1], p05[0]) + s1*np.arccos(D4/r) + np.pi/2
        c5 = (p[0]*np.sin(q1) - p[1]*np.cos(q1) - D4)/D6
        if abs(c5) > 1 + 1e-9:
            continue
        for s5 in (1, -1):
            q5 = s5*np.arccos(np.clip(c5, -1, 1))
            sg = np.sign(np.sin(q5)) or 1
            q6 = np.arctan2((-R[1, 0]*np.sin(q1)*0 + (-R[0, 1]*np.sin(q1) + R[1, 1]*np.cos(q1)))*sg,
                            (R[0, 0]*np.sin(q1) - R[1, 0]*np.cos(q1))*sg)
            T01 = dh(q1, D1, 0, ALPHA[0])
            T45 = dh(q5, D5, 0, ALPHA[4]); T56 = dh(q6, D6, 0, 0)
            T14 = np.linalg.inv(T01) @ T @ np.linalg.inv(T45 @ T56)
            x, y = T14[0, 3], T14[1, 3]
            c3 = (x*x + y*y - A2*A2 - A3*A3)/(2*A2*A3)
            if abs(c3) > 1 + 1e-9:
                continue
            for s3 in (1, -1):
                q3 = s3*np.arccos(np.clip(c3, -1, 1))
                q2 = np.arctan2(y, x) - np.arctan2(A3*np.sin(q3), A2 + A3*np.cos(q3))
                q234 = np.arctan2(T14[1, 0], T14[0, 0])
                q4 = q234 - q2 - q3
                q = (np.array([q1, q2, q3, q4, q5, q6]) + np.pi) % (2*np.pi) - np.pi
                sols.append(q)
    return sols

WAYPOINTS = {
    "Home / above pick": (0.00, -0.50, 0.95),
    "Pick (brick top)":  (0.00, -0.50, 0.7736),
    "Above RED bin":     (-0.30, 0.55, 0.95),
    "Release RED":       (-0.30, 0.55, 0.83),
    "Above GREEN bin":   (0.00, 0.55, 0.95),
    "Release GREEN":     (0.00, 0.55, 0.83),
    "Above BLUE bin":    (0.30, 0.55, 0.95),
    "Release BLUE":      (0.30, 0.55, 0.83),
}

def preferred(sols):
    """Elbow-up branch with the wrist tool-down, chosen for a consistent posture."""
    def score(q):
        P = [np.eye(4)]
        for i in range(6):
            P.append(P[-1] @ dh(q[i], D[i], A[i], ALPHA[i]))
        return (round(P[2][2, 3], 3), np.sin(q[4]) < 0, -abs(q[0]))
    return max(sols, key=score)

if __name__ == "__main__":
    for name, p in WAYPOINTS.items():
        T = tool_pose(p)
        sols = ik(T)
        err = max(np.abs(fk_world(q) - T).max() for q in sols)
        q = preferred(sols)
        print(f"{name:20s} p={p}  solutions={len(sols)}  max FK error={err:.1e}")
        print("   DH deg   ", np.round(np.degrees(q), 2))
        print("   scene deg", np.round(np.degrees((q - OFFSET + np.pi) % (2*np.pi) - np.pi), 2))
