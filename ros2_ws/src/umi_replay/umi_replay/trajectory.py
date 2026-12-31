"""Load a UMI tag-frame trajectory, move it into the robot base frame and
turn it into a time-scaled PVT stream for stream_control.

No ROS imports here, so the maths can be checked offline.
"""
import csv
import math
from dataclasses import dataclass
from typing import List

import numpy as np

from . import se3

REQUIRED_COLS = ('timestamp_ns', 'timestamp_sec', 'x_m', 'y_m', 'z_m', 'qx', 'qy', 'qz', 'qw')


@dataclass
class TagTrajectory:
    t_s: np.ndarray      # (N,) seconds, relative to the first sample
    T: np.ndarray        # (N,4,4) T_TAG_X(t), X = EE or COLOR depending on the file
    t0_abs_s: float      # absolute timestamp_sec of the first sample


def load_csv(path) -> TagTrajectory:
    with open(path, newline='') as f:
        rows = list(csv.DictReader(f))
    if not rows:
        raise ValueError(f'{path}: no rows')
    missing = [c for c in REQUIRED_COLS if c not in rows[0]]
    if missing:
        raise ValueError(f'{path}: missing columns {missing}')
    # timestamp_ns is the exact value; timestamp_sec is the same thing as text.
    ts_ns = np.array([int(r['timestamp_ns']) for r in rows], dtype=np.int64)
    order = np.argsort(ts_ns)
    rows = [rows[i] for i in order]
    ts_ns = ts_ns[order]
    P = np.array([[float(r[k]) for k in ('x_m', 'y_m', 'z_m')] for r in rows])
    Q = np.array([[float(r[k]) for k in ('qx', 'qy', 'qz', 'qw')] for r in rows])
    ok = np.isfinite(P).all(1) & np.isfinite(Q).all(1)
    P, Q, ts_ns = P[ok], Q[ok], ts_ns[ok]
    if len(P) < 2:
        raise ValueError(f'{path}: fewer than 2 valid poses')
    T = np.stack([se3.make_T(se3.quat_to_R(q), p) for p, q in zip(P, Q)])
    t_s = (ts_ns - ts_ns[0]).astype(np.float64) * 1e-9
    return TagTrajectory(t_s=t_s, T=T, t0_abs_s=float(rows[0]['timestamp_sec']))


def smooth(traj: TagTrajectory, window: int) -> TagTrajectory:
    """Centred moving average (positions; sign-aligned quaternions, renormalised)."""
    if window is None or window <= 1:
        return traj
    w = int(window) | 1  # odd
    h = w // 2
    P = traj.T[:, :3, 3]
    Q = se3.align_quat_signs([se3.R_to_quat(T[:3, :3]) for T in traj.T])
    Pp = np.pad(P, ((h, h), (0, 0)), mode='edge')
    Qp = np.pad(Q, ((h, h), (0, 0)), mode='edge')
    k = np.ones(w) / w
    Ps = np.stack([np.convolve(Pp[:, i], k, mode='valid') for i in range(3)], 1)
    Qs = np.stack([np.convolve(Qp[:, i], k, mode='valid') for i in range(4)], 1)
    Qs /= np.linalg.norm(Qs, axis=1, keepdims=True)
    T = np.stack([se3.make_T(se3.quat_to_R(q), p) for p, q in zip(Ps, Qs)])
    return TagTrajectory(t_s=traj.t_s, T=T, t0_abs_s=traj.t0_abs_s)


def to_base(traj: TagTrajectory, T_base_tag, T_right) -> np.ndarray:
    """T_BASE_TCP(t) = T_BASE_TAG @ T_TAG_X(t) @ T_right, with T_right = T_X_TCP."""
    return np.stack([T_base_tag @ T @ T_right for T in traj.T])


def tm_poses_deg(T_stack, ref_rad=None) -> np.ndarray:
    """(N,4,4) -> (N,6) [x,y,z (m), rx,ry,rz (deg)], angles unwrapped in time.

    If ref_rad is given, the first angle triple is put on the 2*pi branch closest
    to it; the replay passes zeros, i.e. the first pose is wrapped into +-180 deg
    and the rest keeps one constant offset per axis (continuous, no 360 jumps).
    """
    out = np.array([se3.T_to_tm_pose(T) for T in T_stack])
    ang = np.unwrap(out[:, 3:], axis=0)
    if ref_rad is not None:
        shift = np.round((np.asarray(ref_rad) - ang[0]) / (2 * math.pi)) * 2 * math.pi
        ang = ang + shift
    out[:, 3:] = np.degrees(ang)
    return out


def angle_range_violations(pose_deg, limit_deg=180.0, max_report=3):
    """Points whose rx/ry/rz leave [-limit, limit] deg: list of messages (empty = OK)."""
    ang = np.asarray(pose_deg, float)[:, 3:6]
    msgs = []
    for j, n in enumerate(('rx', 'ry', 'rz')):
        idx = np.nonzero(np.abs(ang[:, j]) > limit_deg + 1e-9)[0]
        if len(idx):
            i = int(idx[np.argmax(np.abs(ang[idx, j]))])
            msgs.append(f'{n}: {len(idx)} points, worst point {i} = {ang[i, j]:.3f} deg '
                        f'(first at point {int(idx[0])})')
    return msgs[:max_report * 3]


def drop_non_increasing(traj: TagTrajectory) -> TagTrajectory:
    """Keep only samples whose timestamp is strictly after the previous kept one."""
    keep = [0]
    for i in range(1, len(traj.t_s)):
        if traj.t_s[i] > traj.t_s[keep[-1]]:
            keep.append(i)
    keep = np.array(keep)
    return TagTrajectory(t_s=traj.t_s[keep], T=traj.T[keep], t0_abs_s=traj.t0_abs_s)


def segment_steps(pose_deg):
    """Per-axis change between consecutive CSV poses, shape (N-1, 6): m and deg.

    These are exactly the deltas stream_control checks against
    translation_step_limit_m / rotation_step_limit_deg (per PVTCommand call,
    see stream_control_node.py _clamp_step / _clamp_step_angular). They do
    NOT depend on time_scale: slowing down does not make a step smaller.
    Works on CSV knots or on sub-points.
    """
    return np.abs(np.diff(pose_deg, axis=0))


def _step_ok(pose_deg, lim, margin):
    st = segment_steps(pose_deg)
    return (st[:, :3].max(1) <= margin * lim['translation_step_limit_m'] + 1e-12) & \
           (st[:, 3:].max(1) <= margin * lim['rotation_step_limit_deg'] + 1e-12)


def subdivide(T_base, knot_deg, lim, margin, ref_rad=None, max_iter=6):
    """Split each CSV segment into k_i equal sub-steps so every consecutive
    point fits stream_control's per-call step limits (x margin).

    CSV samples stay exact knots. k_i starts at
      ceil(max(|dpos_axis| / (margin*step_m), |drot_axis| / (margin*step_deg))), >= 1
    (per axis, in m and TM deg, the same check stream_control does). Sub-points
    are interpolated linearly in position and by slerp in rotation, then all
    points are converted to TM deg together (one continuous unwrap). Because
    Euler angles are not linear in the slerp parameter, a segment whose
    sub-steps still exceed the limit is split further (up to max_iter rounds).

    Returns (sub_deg (M,6), seg_idx (M,) CSV segment of each point, 0 for the
    first knot, k (N-1,) sub-steps per segment).
    """
    st = segment_steps(knot_deg)
    k = np.maximum(1, np.ceil(np.maximum(
        st[:, :3].max(1) / (margin * lim['translation_step_limit_m']),
        st[:, 3:].max(1) / (margin * lim['rotation_step_limit_deg'])))).astype(int)
    Q = se3.align_quat_signs([se3.R_to_quat(T[:3, :3]) for T in T_base])
    P = T_base[:, :3, 3]
    for _ in range(max_iter):
        Ts, seg = [T_base[0]], [0]
        for i in range(1, len(T_base)):
            for j in range(1, k[i - 1] + 1):
                u = j / k[i - 1]
                Ts.append(se3.make_T(se3.quat_to_R(se3.slerp(Q[i - 1], Q[i], u)),
                                    P[i - 1] + u * (P[i] - P[i - 1])))
                seg.append(i)
        sub_deg = tm_poses_deg(np.stack(Ts), ref_rad=ref_rad)
        seg = np.array(seg)
        ok = _step_ok(sub_deg, lim, margin)          # ok[m] is step into point m+1
        bad_segs = np.unique(seg[1:][~ok])
        if len(bad_segs) == 0:
            return sub_deg, seg, k
        k[bad_segs - 1] *= 2
    raise RuntimeError(f'could not split {len(bad_segs)} segment(s) under the step limits '
                       '(Euler angles change too fast, e.g. near ry = +-90 deg)')


def required_time_scale(knot_deg, t_s, k, lim, margin, min_subpoint_dt_s):
    """Smallest uniform slow-down of the CSV timing (PVT only) such that
      - every segment velocity  step_i / (dt_i * s)  <= margin * speed limits (per axis)
      - every sub-point duration  dt_i * s / k_i     >= min_subpoint_dt_s
    Returns (scale, scale_speed, scale_subdt, v_max m/s, w_max deg/s) at scale 1.
    """
    dt = np.diff(t_s)
    rate = segment_steps(knot_deg) / dt[:, None]
    v_max = float(rate[:, :3].max())
    w_max = float(rate[:, 3:].max())
    s_speed = max(v_max / (margin * lim['translation_speed_limit_mps']),
                  w_max / (margin * lim['rotation_speed_limit_dps']))
    s_subdt = float((min_subpoint_dt_s * k / dt).max())
    return max(1.0, s_speed, s_subdt), s_speed, s_subdt, v_max, w_max


def pvt_points(knot_deg, t_s, sub_deg, seg_idx, k, time_scale, lead_in_s):
    """Durations and velocities for every sub-point.

    Point 0 = first CSV pose, duration lead_in_s, zero velocity (absorbs the
    P2P arrival error). A sub-point of segment i lasts (t_i - t_{i-1}) *
    time_scale / k_i and carries the segment's constant velocity
    (knot_i - knot_{i-1}) / ((t_i - t_{i-1}) * time_scale). Last point: v = 0.
    """
    seg_dur = np.diff(t_s) * time_scale                       # (N-1,)
    seg_vel = np.diff(knot_deg, axis=0) / seg_dur[:, None]    # (N-1, 6)
    dur = np.empty(len(sub_deg))
    vel = np.zeros_like(sub_deg)
    dur[0] = lead_in_s
    i = seg_idx[1:] - 1
    dur[1:] = seg_dur[i] / k[i]
    vel[1:] = seg_vel[i]
    vel[-1] = 0.0
    return dur, vel


def max_point_steps(pose_deg):
    st = segment_steps(pose_deg)
    return float(st[:, :3].max()), float(st[:, 3:].max())


def bounds_violations(pose_deg, bounds) -> List[str]:
    out = []
    for i, ax in enumerate('xyz'):
        lo, hi = bounds[ax]
        vmin, vmax = pose_deg[:, i].min(), pose_deg[:, i].max()
        if vmin < lo or vmax > hi:
            out.append(f'{ax} in [{vmin:.3f}, {vmax:.3f}] m, allowed [{lo}, {hi}]')
    return out


PVT_COMPONENTS = (('x', 'm'), ('y', 'm'), ('z', 'm'),
                  ('rx', 'deg'), ('ry', 'deg'), ('rz', 'deg'))


def pvt_stream_report(pose_deg, vel, point_time_s, measured_pose_deg=None):
    """Statistics of exactly what will be sent as PVTCommands (no ROS).

    pose_deg (M,6) [m, deg], vel (M,6) [m/s, deg/s], point_time_s (M,) [s]
    (already x pvt_point_time_ratio). measured_pose_deg: the arm's measured
    tool_pose [m, deg] before streaming; its step to point 0 is included.
    Returns (text, stats): stats has 'min', 'max' (dicts per component),
    'max_step' {component: (value, i)} for the largest |point i-1 -> point i|
    in the stream, and 'max_step_from_measured' {component: value} for
    measured -> point 0 (shortest angle). Values in m / deg (text shows mm).
    """
    pose_deg = np.asarray(pose_deg, float)
    vel = np.asarray(vel, float)
    pt = np.asarray(point_time_s, float)
    cols = [(f'{n}', u, pose_deg[:, i]) for i, (n, u) in enumerate(PVT_COMPONENTS)]
    cols += [(f'v{n}', f'{u}/s', vel[:, i]) for i, (n, u) in enumerate(PVT_COMPONENTS)]
    cols += [('point_time', 's', pt)]
    stats = dict(n=len(pt), total_s=float(pt.sum()), min={}, max={}, max_step={})
    lines = [f'PVT stream: {len(pt)} points, sum(point_time_s) = {pt.sum():.2f} s',
             f'  {"component":<12}{"unit":<8}{"min":>14}{"max":>14}']
    for name, unit, v in cols:
        stats['min'][name], stats['max'][name] = float(v.min()), float(v.max())
        lines.append(f'  {name:<12}{unit:<8}{v.min():>14.6f}{v.max():>14.6f}')

    steps = np.abs(np.diff(pose_deg, axis=0))           # row j = point j -> j+1
    first = None
    if measured_pose_deg is not None:
        d = pose_deg[0] - np.asarray(measured_pose_deg, float)
        d[3:] = (d[3:] + 180.0) % 360.0 - 180.0          # shortest angle, as stream_control
        first = np.abs(d)
    lines.append('  max |step| (mm / deg)')
    lines.append(f'  {"component":<12}{"unit":<8}{"in stream":>12}  {"where":<22}'
                 + (f'{"measured->pt 0":>16}' if first is not None else ''))
    for i, (n, u) in enumerate(PVT_COMPONENTS):
        j = int(np.argmax(steps[:, i]))
        val, idx = float(steps[j, i]), j + 1
        stats['max_step'][n] = (val, idx)
        k = 1000.0 if u == 'm' else 1.0
        su = 'mm' if u == 'm' else 'deg'
        row = f'  {n:<12}{su:<8}{val * k:>12.4f}  {f"point {idx - 1} -> {idx}":<22}'
        if first is not None:
            stats['max_step_from_measured'] = stats.get('max_step_from_measured', {})
            stats['max_step_from_measured'][n] = float(first[i])
            row += f'{first[i] * k:>16.4f}'
        lines.append(row)
    return '\n'.join(lines), stats
