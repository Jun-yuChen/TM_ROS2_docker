"""SE(3) helpers, numpy only.

Naming: T_A_B is the pose of frame B expressed in frame A, so p_A = T_A_B @ p_B.
Quaternions are (x, y, z, w), the order used in the UMI CSVs.

TM Euler convention: tool_pose = [x, y, z, rx, ry, rz] (m, rad) with
R = Rz(rz) @ Ry(ry) @ Rx(rx), i.e. scipy's *extrinsic* 'xyz' ('xyz' lower case).
That is the convention py_gripper/tag_navigator.py, arm_dock_apriltag.py and
verify_euler_convention.py use (verified there on the real arm).
"""
import numpy as np


def make_T(Rm, t):
    T = np.eye(4)
    T[:3, :3] = Rm
    T[:3, 3] = t
    return T


def inv(T):
    Ri = T[:3, :3].T
    return make_T(Ri, -Ri @ T[:3, 3])


def as_T(m, name='matrix'):
    T = np.asarray(m, dtype=float)
    if T.shape != (4, 4):
        raise ValueError(f'{name} must be 4x4, got {T.shape}')
    Rm = T[:3, :3]
    if not np.allclose(Rm.T @ Rm, np.eye(3), atol=1e-4) or np.linalg.det(Rm) < 0.99:
        raise ValueError(f'{name} rotation part is not a proper rotation')
    if not np.allclose(T[3], [0, 0, 0, 1]):
        raise ValueError(f'{name} last row must be [0 0 0 1]')
    return T


# ---------- quaternions (x, y, z, w) ----------
def quat_to_R(q):
    x, y, z, w = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def R_to_quat(Rm):
    m = Rm
    tr = np.trace(m)
    if tr > 0:
        s = 2.0 * np.sqrt(tr + 1.0)
        q = [(m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s, 0.25 * s]
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = 2.0 * np.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2])
        q = [0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s, (m[2, 1] - m[1, 2]) / s]
    elif m[1, 1] > m[2, 2]:
        s = 2.0 * np.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2])
        q = [(m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s, (m[0, 2] - m[2, 0]) / s]
    else:
        s = 2.0 * np.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1])
        q = [(m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s, (m[1, 0] - m[0, 1]) / s]
    q = np.array(q)
    return q / np.linalg.norm(q)


def align_quat_signs(Q):
    """Flip signs so consecutive quaternions are in the same hemisphere."""
    Q = np.array(Q, float)
    for i in range(1, len(Q)):
        if np.dot(Q[i], Q[i - 1]) < 0:
            Q[i] = -Q[i]
    return Q


def slerp(q0, q1, u):
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    d = np.dot(q0, q1)
    if d < 0:
        q1, d = -q1, -d
    if d > 0.9995:
        q = q0 + u * (q1 - q0)
        return q / np.linalg.norm(q)
    th = np.arccos(np.clip(d, -1, 1))
    return (np.sin((1 - u) * th) * q0 + np.sin(u * th) * q1) / np.sin(th)


def mean_rotation(Rs):
    """Chordal L2 mean of rotation matrices."""
    M = np.sum(Rs, axis=0)
    U, _, Vt = np.linalg.svd(M)
    D = np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))])
    return U @ D @ Vt


def angle_deg(Ra, Rb):
    c = (np.trace(Ra.T @ Rb) - 1) / 2
    return float(np.degrees(np.arccos(np.clip(c, -1, 1))))


# ---------- TM Euler (extrinsic xyz: R = Rz @ Ry @ Rx) ----------
def euler_xyz_to_R(rx, ry, rz):
    cx, sx, cy, sy, cz, sz = np.cos(rx), np.sin(rx), np.cos(ry), np.sin(ry), np.cos(rz), np.sin(rz)
    Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def R_to_euler_xyz(Rm):
    """Inverse of euler_xyz_to_R; returns (rx, ry, rz) in rad."""
    ry = np.arcsin(np.clip(-Rm[2, 0], -1.0, 1.0))
    if abs(np.cos(ry)) < 1e-6:  # gimbal lock: put everything into rz
        rx = 0.0
        rz = np.arctan2(-Rm[0, 1], Rm[1, 1])
    else:
        rx = np.arctan2(Rm[2, 1], Rm[2, 2])
        rz = np.arctan2(Rm[1, 0], Rm[0, 0])
    return np.array([rx, ry, rz])


def tm_pose_to_T(pose6):
    """TM tool_pose / SetPositions vector (m, rad) -> 4x4."""
    p = [float(v) for v in pose6[:6]]
    return make_T(euler_xyz_to_R(*p[3:6]), p[:3])


def T_to_tm_pose(T):
    """4x4 -> TM [x, y, z, rx, ry, rz] (m, rad)."""
    return np.concatenate([T[:3, 3], R_to_euler_xyz(T[:3, :3])])
