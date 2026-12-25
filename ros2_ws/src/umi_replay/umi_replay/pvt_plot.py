"""Plot / dump every PVTCommand component for the manual check before streaming (no ROS).

One figure, one subplot per component; x axis = replay time each point is sent
(s from stream start, on the time_scale'd clock). Values are exactly what goes
into each PVTCommand.
"""
import csv
import os
import time

import numpy as np

_POS = (('x', 'm'), ('y', 'm'), ('z', 'm'), ('rx', 'deg'), ('ry', 'deg'), ('rz', 'deg'))


def knot_indices(k):
    """Index of each CSV knot in the PVT stream: knot 0 at 0, knot i+1 after k_i sub-steps."""
    return np.concatenate([[0], np.cumsum(np.asarray(k, int))])


def first_point_text(pose_deg, measured_pose_deg=None):
    """First PVT point next to the measured arm pose (m / deg) and their difference."""
    p = np.asarray(pose_deg, float)[0]
    lines = ['  first PVT point (k=0) vs measured arm pose:',
             f'    {"":<10}{"x":>10}{"y":>10}{"z":>10}  m   {"rx":>9}{"ry":>9}{"rz":>9}  deg',
             f'    {"PVT[0]":<10}' + ''.join(f'{v:>10.4f}' for v in p[:3]) + '     '
             + ''.join(f'{v:>9.3f}' for v in p[3:])]
    if measured_pose_deg is not None:
        m = np.asarray(measured_pose_deg, float)
        d = p - m
        d[3:] = (d[3:] + 180.0) % 360.0 - 180.0
        lines.append(f'    {"measured":<10}' + ''.join(f'{v:>10.4f}' for v in m[:3]) + '     '
                     + ''.join(f'{v:>9.3f}' for v in m[3:]))
        lines.append(f'    {"diff":<10}' + ''.join(f'{v * 1000:>8.2f}mm' for v in d[:3]) + '     '
                     + ''.join(f'{v:>9.3f}' for v in d[3:])
                     + f'   |dp| {np.linalg.norm(d[:3]) * 1000:.2f} mm')
    lines.append(f'    PVT[0] in mm: x={p[0] * 1000:.1f}  y={p[1] * 1000:.1f}  z={p[2] * 1000:.1f}')
    return '\n'.join(lines)


def save_pvt_csv(path, pose_deg, vel, dur_s, point_time_s, gripper_value=None):
    t = np.concatenate([[0.0], np.cumsum(dur_s)[:-1]])
    with open(path, 'w', newline='') as f:
        w = csv.writer(f)
        hdr = ['k', 'send_time_s', 'x_m', 'y_m', 'z_m', 'rx_deg', 'ry_deg', 'rz_deg',
               'vx_mps', 'vy_mps', 'vz_mps', 'wx_dps', 'wy_dps', 'wz_dps', 'dur_s', 'point_time_s']
        if gripper_value is not None:
            hdr.append('gripper_gap_m')
        w.writerow(hdr)
        for k in range(len(t)):
            row = [k, f'{t[k]:.6f}'] + [f'{v:.6f}' for v in pose_deg[k]] + \
                  [f'{v:.6f}' for v in vel[k]] + [f'{dur_s[k]:.6f}', f'{point_time_s[k]:.6f}']
            if gripper_value is not None:
                row.append(f'{gripper_value[k]:.6f}')
            w.writerow(row)


def _gripper_per_point(t, gripper):
    gt, gv, g0 = gripper
    out = np.full(len(t), float(g0))
    for ti, vi in zip(gt, gv):
        out[t >= ti] = vi
    return out


def plot_pvt_stream(pose_deg, vel, dur_s, point_time_s, out_dir, knot_idx=None,
                    measured_pose_deg=None, speed_limits=None, gripper=None, title=''):
    """Save <out_dir>/pvt_check_<stamp>.png and .csv; return (png_path, csv_path).

    pose_deg (M,6) m/deg, vel (M,6) m/s, deg/s, dur_s (M,) PVT durations (send
    spacing), point_time_s (M,) as sent. knot_idx: indices of the CSV samples.
    measured_pose_deg (6,): marker at t=0 on the position subplots.
    speed_limits (v_mps, w_dps): dashed lines on the velocity subplots.
    gripper: (t_s list, gap list, initial gap) -> extra subplot (step plot).
    """
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    pose_deg = np.asarray(pose_deg, float)
    vel = np.asarray(vel, float)
    dur_s = np.asarray(dur_s, float)
    pt = np.asarray(point_time_s, float)
    t = np.concatenate([[0.0], np.cumsum(dur_s)[:-1]])   # send time of each point
    g_pts = _gripper_per_point(t, gripper) if gripper is not None else None

    panels = [(f'{n} [{u}]', pose_deg[:, i], 'pos', i) for i, (n, u) in enumerate(_POS)]
    panels += [(f'v{n} [{u}/s]', vel[:, i], 'vel', i) for i, (n, u) in enumerate(_POS)]
    panels += [('point_time_s [s]', pt, 'pt', None)]
    if g_pts is not None:
        panels += [('gripper gap [m] (0 closed, 0.085 open)', g_pts, 'grip', None)]

    ncol = 3
    nrow = int(np.ceil(len(panels) / ncol))
    fig, axes = plt.subplots(nrow, ncol, figsize=(16, 2.7 * nrow), sharex=True)
    axes = axes.ravel()
    kn = np.asarray(knot_idx, int) if knot_idx is not None else None
    for ax, (name, y, kind, i) in zip(axes, panels):
        if kind == 'grip':
            ax.step(t, y, where='post', lw=1.0, color='tab:green')
            ax.set_ylim(-0.005, 0.09)
        else:
            ax.plot(t, y, lw=0.8, color='tab:blue', label='PVT points')
            if kn is not None and kind in ('pos', 'vel'):
                ax.plot(t[kn], y[kn], '.', ms=2, color='k', label='CSV knots')
        ax.plot(t[0], y[0], 'o', ms=5, color='tab:orange', label='point 0')
        if kind == 'pos' and measured_pose_deg is not None:
            ax.plot(0.0, float(measured_pose_deg[i]), 'x', ms=7, mew=2, color='tab:red',
                    label='measured (t=0)')
        if kind == 'vel' and speed_limits is not None:
            lim = speed_limits[0] if i < 3 else speed_limits[1]
            for s in (lim, -lim):
                ax.axhline(s, ls='--', lw=0.8, color='tab:red')
        ax.set_title(f'{name}   min {y.min():.5g}  max {y.max():.5g}', fontsize=9)
        ax.grid(alpha=0.3)
        ax.tick_params(labelsize=8)
    for ax in axes[len(panels):]:
        ax.axis('off')
    for ax in axes[max(0, len(panels) - ncol):len(panels)]:
        ax.set_xlabel('replay time [s] (time_scale applied)', fontsize=8)
    axes[0].legend(fontsize=7, loc='best')
    fig.suptitle(title or f'PVT stream check: {len(t)} points, {dur_s.sum():.1f} s', fontsize=11)
    fig.tight_layout()
    os.makedirs(out_dir, exist_ok=True)
    stamp = time.strftime('%Y%m%d_%H%M%S')
    png = os.path.join(out_dir, f'pvt_check_{stamp}.png')
    fig.savefig(png, dpi=110)
    plt.close(fig)
    csv_path = os.path.join(out_dir, f'pvt_check_{stamp}.csv')
    save_pvt_csv(csv_path, pose_deg, vel, dur_s, pt, g_pts)
    return png, csv_path
