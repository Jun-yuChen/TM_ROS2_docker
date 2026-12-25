"""UMI gripper opening -> Robotiq command schedule (ROS-free, testable offline).

gripper.csv (umi_dataset_tools process_rgbd_bags.py):
  timestamp_ns, timestamp_sec, opening_m, opening_percent
  opening_m        distance between the two finger ArUco marker centres
  opening_percent  (opening_m - d0) / (d100 - d0) * 100 with the UMI calibration
                   (aruco_calibration.yaml: zero_percent d0 = 30.8 mm,
                   hundred_percent d100 = 119.1 mm) -> 0 % = closed, 100 % = fully open
  Same timestamps as trajectory_tag_ee.csv.

Two ways the TM_docker code drives the Robotiq 2F-85:
  (default backend: robotiq_cmd, user 2026-12-24)
  tm_io        (what arm_cmd_simple / tag_navigator / arm_goto_* use)
               TM controller /set_io, module 1, digital, pin 0: 0.0 = open, 1.0 = close.
               Binary only -> opening_percent is thresholded with hysteresis.
  robotiq_cmd  (older arm.py / arm_script.py) robotiq_85_msgs/GripperCmd on /gripper/cmd,
               position = finger gap in m, 0.0 closed .. 0.085 open, speed, force.
               Continuous, but needs the robotiq_85 driver + msgs (not built in
               TM_docker/ros2_ws/install today).
"""
import csv
from dataclasses import dataclass

import numpy as np

ROBOTIQ_MAX_GAP_M = 0.085


@dataclass
class GripperTrack:
    t_abs_s: np.ndarray       # (N,) absolute timestamp_sec
    opening_m: np.ndarray     # (N,)
    opening_percent: np.ndarray  # (N,)


def load_gripper_csv(path) -> GripperTrack:
    with open(path, newline='') as f:
        rows = list(csv.DictReader(f))
    if not rows:
        raise ValueError(f'{path}: no rows')
    for c in ('timestamp_ns', 'opening_m', 'opening_percent'):
        if c not in rows[0]:
            raise ValueError(f'{path}: missing column {c}')
    ns = np.array([int(r['timestamp_ns']) for r in rows], dtype=np.int64)
    o = np.argsort(ns)
    m = np.array([float(rows[i]['opening_m']) for i in o])
    p = np.array([float(rows[i]['opening_percent']) for i in o])
    ns = ns[o]
    ok = np.isfinite(m) & np.isfinite(p)
    if ok.sum() < 1:
        raise ValueError(f'{path}: no valid rows')
    return GripperTrack(t_abs_s=ns[ok] * 1e-9, opening_m=m[ok], opening_percent=p[ok])


def percent_to_command(pct, g):
    """Map UMI opening_percent to the command value of backend g['backend'].

    robotiq_cmd: gap_m = clip(offset_m + scale * pct / 100 * 0.085, 0, 0.085)
                 (invert: use 100 - pct first)
    tm_io:       1.0 (close) / 0.0 (open), decided in schedule() with hysteresis
    """
    pct = float(pct)
    if g.get('invert', False):
        pct = 100.0 - pct
    if g['backend'] == 'robotiq_cmd':
        gap = float(g.get('offset_m', 0.0)) + float(g.get('scale', 1.0)) * pct / 100.0 * ROBOTIQ_MAX_GAP_M
        return float(np.clip(gap, 0.0, ROBOTIQ_MAX_GAP_M))
    raise ValueError(f"percent_to_command: backend {g['backend']}")


def _io_state(pct, prev_state, g):
    pct = 100.0 - pct if g.get('invert', False) else pct
    close_below = float(g.get('io_close_below_percent', 30.0))
    open_above = float(g.get('io_open_above_percent', 40.0))
    if prev_state is None:
        return 1.0 if pct < close_below else 0.0
    if prev_state == 0.0 and pct < close_below:
        return 1.0
    if prev_state == 1.0 and pct > open_above:
        return 0.0
    return prev_state


def schedule(track: GripperTrack, traj_t0_abs_s, traj_t_end_s, time_scale, lead_in_s, g):
    """Gripper commands on the same (scaled) clock as the PVT stream.

    Replay time of a CSV instant t:  lead_in_s + time_scale * (t - traj_t0_abs_s)
    (PVT point 0 = first CSV pose is reached at lead_in_s; see trajectory.pvt_points).
    Samples outside the trajectory's time span are dropped.

    Returns (initial, cmds):
      initial  dict(value, percent)   opening at the first trajectory pose, to set
                                      before streaming
      cmds     list of dict(t_s, value, percent), sorted, excluding the initial one.
               Sent only when the opening changed by more than deadband_percent
               (robotiq_cmd) / the io state flips (tm_io), and at least
               min_command_interval_s apart; a suppressed final change is sent
               as soon as the interval allows.
    """
    rel = track.t_abs_s - float(traj_t0_abs_s)
    pct_all = track.opening_percent
    pct0 = float(np.interp(0.0, rel, pct_all))
    keep = (rel > 0.0) & (rel <= float(traj_t_end_s) + 1e-9)
    t_rep = float(lead_in_s) + float(time_scale) * rel[keep]
    pct = pct_all[keep]
    g = dict(g); g.setdefault('backend', 'robotiq_cmd')
    io = g['backend'] == 'tm_io'
    if g['backend'] not in ('tm_io', 'robotiq_cmd'):
        raise ValueError(f"gripper.backend must be tm_io or robotiq_cmd, got {g['backend']}")
    dead = float(g.get('deadband_percent', 2.0))
    min_dt = float(g.get('min_command_interval_s', 0.2))

    if io:
        state = _io_state(pct0, None, g)
        initial = dict(value=state, percent=pct0)
    else:
        initial = dict(value=percent_to_command(pct0, g), percent=pct0)
    last_t, last_pct, last_val = -np.inf, pct0, initial['value']
    cmds, pending = [], None
    for t, p in zip(t_rep, pct):
        if io:
            state = _io_state(p, state, g)
            changed = state != last_val
            val = state
        else:
            changed = abs(p - last_pct) > dead
            val = percent_to_command(p, g)
        if not changed:
            continue
        if t - last_t >= min_dt:
            cmds.append(dict(t_s=float(t), value=val, percent=float(p)))
            last_t, last_pct, last_val, pending = t, p, val, None
        else:
            pending = (p, val)
    if pending is not None:
        p, val = pending
        cmds.append(dict(t_s=float(last_t + min_dt), value=val, percent=float(p)))
    return initial, cmds


def gripper_report(track, initial, cmds, g):
    g = dict(g); g.setdefault('backend', 'robotiq_cmd')
    pc = track.opening_percent
    unit = 'state (0 open, 1 close)' if g['backend'] == 'tm_io' else 'gap m (0 closed, 0.085 open)'
    vals = [initial['value']] + [c['value'] for c in cmds]
    lines = [f'  gripper ({g["backend"]}, value = {unit})',
             f'    UMI opening_percent  min {pc.min():.2f}  max {pc.max():.2f}  mean {pc.mean():.2f}',
             f'    UMI opening_m        min {track.opening_m.min():.4f}  max {track.opening_m.max():.4f}',
             f'    first (set before stream): {initial["percent"]:.2f} % -> value {initial["value"]:.4f}',
             f'    stream commands: {len(cmds)}; value min {min(vals):.4f}  max {max(vals):.4f}']
    if cmds:
        lines.append(f'    first at {cmds[0]["t_s"]:.2f} s, last at {cmds[-1]["t_s"]:.2f} s')
    return '\n'.join(lines)
