#!/usr/bin/env python3
"""Replay a UMI AprilTag-frame trajectory on the TM arm.

1. Detect the AprilTag with the arm camera at the current pose and compute
   T_BASE_TAG = T_BASE_TCP(now) * inv(T_FLANGE_TCP) * T_FLANGE_CAM * T_CAM_TAG.
2. Move the whole trajectory into the base frame (see config/replay.yaml).
3. Print the resolved start pose, wait for Enter, then move there
   point-to-point with py_gripper's ArmCmdSimple (set_positions LINE_T).
4. Stream every CSV sample as one PVTCommand to stream_control_node (the
   service trajectory_generator_node uses). Segment duration = difference of
   the CSV timestamps x time_scale; no resampling. time_scale applies ONLY here.

Inputs (all paths in config/replay.yaml):
  trajectory_dir     UMI dataset folder holding the alignment, trajectory and gripper files
  calibration_file   robot calibration REAL_ROBOT_Config.yaml (T_F_C, T_GRIPPER_F, optional T_flange_tcp)
  umi_alignment_file UMI dataset alignment.json (tag family/id/size/yaw)
  trajectory.csv     UMI trajectory_tag_ee.csv (or trajectory_tag_color.csv)

Run (stream_control_node must be up, see launch/umi_replay_launch.py):
  ros2 run umi_replay umi_replay --ros-args -p config_file:=/path/replay.yaml
"""
import json
import os
import sys
import time

import numpy as np
import yaml

import rclpy
from sensor_msgs.msg import CameraInfo, Image

from custom_interface.srv import PVTCommand
from py_gripper.arm_cmd_simple import ArmCmdSimple

from . import se3
from . import gripper as gr
from . import pvt_plot
from . import trajectory as tr
from .tag_detector import TagDetector, average_poses

try:
    from ament_index_python.packages import get_package_share_directory
    _SHARE = get_package_share_directory('umi_replay')
except Exception:  # running from source
    _SHARE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def _resolve(path):
    if path is None:
        return None
    path = os.path.expanduser(str(path))
    return path if os.path.isabs(path) else os.path.join(_SHARE, path)


def compute_T_base_tag(tool_pose_rad, T_flange_tcp, T_flange_cam, T_cam_tag):
    """T_BASE_TAG = T_BASE_TCP(tool_pose) * inv(T_FLANGE_TCP) * T_FLANGE_CAM * T_CAM_TAG.
    Shared by replay_node (measure_T_base_tag) and tag_pose."""
    return se3.tm_pose_to_T(np.asarray(tool_pose_rad, float)) @ se3.inv(T_flange_tcp) \
        @ T_flange_cam @ T_cam_tag


def load_T_flange_tcp(cal):
    """Optional T_flange_tcp from the calibration file; absent = identity (TCP at the flange)."""
    if 'T_flange_tcp' in cal:
        return se3.as_T(cal['T_flange_tcp'], 'calibration T_flange_tcp')
    return np.eye(4)


def _resolve_data(cfg, name):
    """Path of a dataset file: `name` inside cfg['trajectory_dir'] (absolute names are kept)."""
    d = _resolve(cfg.get('trajectory_dir'))
    if d is None:
        raise RuntimeError('trajectory_dir is not set in replay.yaml')
    if not os.path.isdir(d):
        raise RuntimeError(f'trajectory_dir does not exist: {d}')
    return os.path.join(d, os.path.expanduser(str(name)))


def _fmt_T(T):
    return np.array2string(np.asarray(T), precision=5, suppress_small=True, separator=', ')


def _image_to_gray(msg: Image):
    enc = msg.encoding.lower()
    buf = np.frombuffer(msg.data, dtype=np.uint8)
    if enc in ('mono8', '8uc1'):
        return buf.reshape(msg.height, msg.step)[:, :msg.width].copy()
    if enc in ('bgr8', 'rgb8', '8uc3'):
        img = buf.reshape(msg.height, msg.step)[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        import cv2
        code = cv2.COLOR_RGB2GRAY if enc == 'rgb8' else cv2.COLOR_BGR2GRAY
        return cv2.cvtColor(img, code)
    if enc in ('bgra8', 'rgba8'):
        img = buf.reshape(msg.height, msg.step)[:, :msg.width * 4].reshape(msg.height, msg.width, 4)
        import cv2
        code = cv2.COLOR_RGBA2GRAY if enc == 'rgba8' else cv2.COLOR_BGRA2GRAY
        return cv2.cvtColor(img, code)
    raise ValueError(f'unsupported image encoding {msg.encoding}')


class UmiReplay(ArmCmdSimple):
    """Reuses ArmCmdSimple for set_positions / wait_until_arrived / STOP event."""

    def __init__(self):
        super().__init__('umi_replay')
        self.declare_parameter('config_file', os.path.join(_SHARE, 'config', 'replay.yaml'))
        cfg_path = _resolve(self.get_parameter('config_file').value)
        with open(cfg_path) as f:
            self.cfg = yaml.safe_load(f)
        self.get_logger().info(f'config: {cfg_path}')
        self.get_logger().info(f"trajectory_dir: {self.cfg.get('trajectory_dir')}")

        c = self.cfg
        self._load_umi_alignment()
        self._load_calibration()
        tg = self.tag
        self.detector = TagDetector(tg['family'], tg['id'], tg['size_m'], tg.get('yaw_deg', 0.0))
        self.get_logger().info(f"tag: family {tg['family']}, id {tg['id']}, size {tg['size_m']} m, "
                               f"yaw {tg.get('yaw_deg', 0.0)} deg (from {self.umi_alignment_path})")
        self.K = self.D = None
        self.gray = None
        self.gray_stamp = 0.0
        self.have_pose = False
        self.create_subscription(CameraInfo, c['camera']['info_topic'], self._info_cb, 10)
        self.create_subscription(Image, c['camera']['image_topic'], self._img_cb, 10)

        s = c['stream']
        self.pvt_cli = self.create_client(PVTCommand, s['command_service'])
        self._init_gripper()

    # ---------------- gripper ----------------
    def _init_gripper(self):
        g = self.cfg.get('gripper', {}) or {}
        self.gcfg = g
        self.gripper_on = bool(g.get('enabled', True))
        self.gripper_track = None
        self.gripper_pub = None
        if not self.gripper_on:
            self.get_logger().warn('gripper.enabled is false: gripper is not commanded')
            return
        g.setdefault('backend', 'robotiq_cmd')
        self.gripper_track = gr.load_gripper_csv(_resolve_data(self.cfg, g['csv']))
        if g['backend'] == 'robotiq_cmd':
            # Only imported when used: robotiq_85_msgs is not built in this workspace today.
            try:
                from robotiq_85_msgs.msg import GripperCmd, GripperStat  # noqa: PLC0415
            except ImportError as e:
                raise RuntimeError(
                    'gripper.backend robotiq_cmd needs robotiq_85_msgs, which cannot be imported '
                    f'({e}). Build/source the robotiq_85 packages, or set gripper.backend: tm_io '
                    'or gripper.enabled: false in replay.yaml. Nothing has moved.') from None
            self._GripperCmd = GripperCmd
            self.gripper_pub = self.create_publisher(GripperCmd, g.get('topic', '/gripper/cmd'), 10)
            # robotiq_85_driver publishes GripperStat at 100 Hz once it talks to the gripper
            self.gripper_stat = None
            self.create_subscription(GripperStat, g.get('stat_topic', '/gripper/stat'),
                                     lambda m: setattr(self, 'gripper_stat', m), 10)
        elif g['backend'] != 'tm_io':
            raise RuntimeError(f"gripper.backend must be tm_io or robotiq_cmd, got {g['backend']}")
        self.get_logger().info(f"gripper: backend {g['backend']}, csv {g['csv']}")

    def check_gripper_ready(self, timeout_s=None):
        """Before any arm motion (robotiq_cmd): the robotiq_85_driver must subscribe to the
        command topic AND report, on the stat topic, an activated gripper without fault.
        (The driver creates its /gripper/cmd subscription before it has contacted the
        gripper, so a subscriber alone does not prove the gripper answers.)"""
        if not self.gripper_on or self.gcfg['backend'] != 'robotiq_cmd':
            return
        if timeout_s is None:
            timeout_s = float(self.gcfg.get('ready_timeout_s', 10.0))
        topic = self.gcfg.get('topic', '/gripper/cmd')
        stat_topic = self.gcfg.get('stat_topic', '/gripper/stat')
        hint = ('Start it with: ros2 launch robotiq_85_driver gripper_driver.launch.py '
                'comport:=/dev/ttyUSB0, or set gripper.backend: tm_io / gripper.enabled: false. '
                'Nothing has moved.')
        t_end = time.time() + float(timeout_s)
        while time.time() < t_end:
            st = self.gripper_stat
            if (self.gripper_pub.get_subscription_count() > 0 and st is not None
                    and st.is_ready and st.fault_status == 0):
                self.get_logger().info(f'gripper: driver ready on {topic} (position {st.position:.4f} m)')
                return
            rclpy.spin_once(self, timeout_sec=0.1)
        st = self.gripper_stat
        if self.gripper_pub.get_subscription_count() == 0:
            why = f'nothing subscribes to {topic}'
        elif st is None:
            why = f'no message on {stat_topic} (driver could not contact the gripper?)'
        else:
            why = f'gripper not ready (is_ready {st.is_ready}, fault_status {st.fault_status})'
        raise RuntimeError(f'gripper: {why} after {timeout_s:.0f} s. {hint}')

    def send_gripper_value(self, value):
        """Non-blocking: tm_io -> /set_io call_async; robotiq_cmd -> publish."""
        if not self.gripper_on:
            return
        if self.gcfg['backend'] == 'tm_io':
            self.set_io(state=float(value))   # ArmCmdSimple: module 1, digital, pin 0
        else:
            m = self._GripperCmd()
            m.emergency_release = False
            m.emergency_release_dir = 0
            m.stop = False
            m.position = float(value)
            m.speed = float(self.gcfg.get('speed', 0.1))
            m.force = float(self.gcfg.get('force', 1.0))
            self.gripper_pub.publish(m)

    # ---------------- callbacks ----------------
    def pos_callback(self, msg):  # override to know when the first pose arrived
        super().pos_callback(msg)
        self.have_pose = True

    def _info_cb(self, msg):
        self.K = np.array(msg.k, float).reshape(3, 3)
        d = np.array(msg.d, float) if self.cfg['camera'].get('use_distortion', True) else np.zeros(5)
        self.D = d if d.size else np.zeros(5)

    def _img_cb(self, msg):
        try:
            self.gray = _image_to_gray(msg)
            self.gray_stamp = time.time()
        except ValueError as e:
            self.get_logger().error(str(e), throttle_duration_sec=5.0)

    # ---------------- input files ----------------
    def _load_umi_alignment(self):
        """UMI side: the tag used during recording (family, id, size_m, yaw_deg)."""
        self.umi_alignment_path = _resolve_data(self.cfg, self.cfg['umi_alignment_file'])
        with open(self.umi_alignment_path) as f:
            a = json.load(f)
        self.tag = dict(a['tag'])
        if self.tag['family'].startswith('tag'):
            self.tag['family'] = self.tag['family'][3:]

    def _load_calibration(self):
        """Robot side, read directly from the user's REAL_ROBOT_Config.yaml.

        T_F_C        arm (wrist L515) camera pose in the flange: p_F = T_F_C p_C    (required)
        T_GRIPPER_F  flange pose in the Robotiq tip frame (z -0.174 m)            (required)
                     -> T_FLANGE_TIP = inv(T_GRIPPER_F), tip 0.174 m along flange z
        T_flange_tcp TCP active in TMflow (optional; the file states TCP = flange -> identity)
        The UMI hand-held camera->tip offset (alignment.json T_COLOR_EE) is NOT used:
        the robot has its own gripper.
        """
        path = _resolve(self.cfg['calibration_file'])
        with open(path) as f:
            cal = yaml.safe_load(f)
        log = self.get_logger()
        log.info(f'calibration: {path}')
        self.T_flange_cam = se3.as_T(cal['T_F_C'], 'calibration T_F_C')
        self.T_flange_ee = se3.inv(se3.as_T(cal['T_GRIPPER_F'], 'calibration T_GRIPPER_F'))
        if 'T_flange_tcp' in cal:
            self.T_flange_tcp = se3.as_T(cal['T_flange_tcp'], 'calibration T_flange_tcp')
        else:
            self.T_flange_tcp = np.eye(4)
            log.info('calibration has no T_flange_tcp: TMflow TCP at the flange (tool_pose = flange)')
        # UMI yam_ee axes expressed in the robot (Robotiq) tip frame. Identity = same axes.
        Rm = np.asarray(self.cfg['transforms'].get('R_robottip_umiee', np.eye(3)), float)
        if Rm.shape == (3, 3):
            Rm = se3.make_T(Rm, np.zeros(3))
        self.T_tip_umiee = se3.as_T(Rm, 'transforms.R_robottip_umiee')
        log.info(f'T_FLANGE_CAM (T_F_C) =\n{_fmt_T(self.T_flange_cam)}')
        log.info(f'T_FLANGE_TIP (inv T_GRIPPER_F) =\n{_fmt_T(self.T_flange_ee)}')
        log.info(f'T_FLANGE_TCP =\n{_fmt_T(self.T_flange_tcp)}')
        log.info(f'R_robottip_umiee =\n{_fmt_T(self.T_tip_umiee)}')

    # ---------------- step 1: tag ----------------
    def _wait_inputs(self, timeout_s):
        t0 = time.time()
        while rclpy.ok() and (self.K is None or self.gray is None or not self.have_pose):
            rclpy.spin_once(self, timeout_sec=0.05)
            if time.time() - t0 > timeout_s:
                missing = [n for n, ok in (('camera_info', self.K is not None),
                                           ('image', self.gray is not None),
                                           ('feedback_states', self.have_pose)) if not ok]
                raise RuntimeError(f'no data on: {missing}')

    def measure_T_base_tag(self):
        cc = self.cfg['camera']
        self._wait_inputs(cc['timeout_s'])
        tool0 = np.array(self.current_positions[:6], float)
        Ts, errs, ratios = [], [], []
        last_stamp = 0.0
        t0 = time.time()
        while len(Ts) < cc['samples'] and time.time() - t0 < cc['timeout_s']:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.gray_stamp == last_stamp:
                continue
            last_stamp = self.gray_stamp
            r = self.detector.detect(self.gray, self.K, self.D)
            if r is None:
                continue
            Ts.append(r['T_cam_tag'])
            errs.append(r['reproj_px'])
            ratios.append(r['ambiguity_ratio'])
        tool1 = np.array(self.current_positions[:6], float)
        if np.linalg.norm(tool1[:3] - tool0[:3]) > 0.002:
            raise RuntimeError('arm moved during tag measurement; keep it still')
        if len(Ts) < cc['min_samples']:
            raise RuntimeError(f'tag id {self.detector.tag_id} seen in only {len(Ts)} frames')
        T_cam_tag, spread_mm, spread_deg = average_poses(Ts)
        log = self.get_logger()
        log.info(f'tag: {len(Ts)} frames, reproj median {np.median(errs):.2f} px, '
                 f'spread {spread_mm:.1f} mm / {spread_deg:.2f} deg, '
                 f'IPPE ratio min {min(ratios):.1f}, distance {np.linalg.norm(T_cam_tag[:3, 3]):.3f} m')
        if spread_mm > cc['max_spread_mm'] or spread_deg > cc['max_spread_deg']:
            raise RuntimeError('tag detections are inconsistent (see spread above)')
        if np.median(ratios) < cc['min_ambiguity_ratio']:
            raise RuntimeError('tag pose flip ambiguity not resolved; view the tag more obliquely/closer')
        T_base_tag = compute_T_base_tag(tool1, self.T_flange_tcp, self.T_flange_cam, T_cam_tag)
        log.info(f'tool_pose (m, rad) = {np.round(tool1, 4).tolist()}')
        log.info(f'T_CAM_TAG =\n{_fmt_T(T_cam_tag)}')
        log.info(f'T_BASE_TAG =\n{_fmt_T(T_base_tag)}')
        return T_base_tag, tool1

    # ---------------- step 2: plan ----------------
    def plan(self, T_base_tag, tool_now):
        """Map the CSV into robot base-frame poses and decide the PVT timing.

        tool_now: current tool_pose (m, rad); no longer used for the angle branch.
        Angles: the first pose is wrapped into (-180, 180] deg and the rest follow it
        continuously (one constant 360 deg offset per axis, no per-sample wrapping, so
        there are no 360 deg jumps between PVT points). If any streamed point leaves
        +-180 deg the plan is refused before any motion.
        Returns dict:
          umi_traj_deg         (N,6) [x,y,z m, rx,ry,rz deg], one row per CSV sample (knots)
          traj_start_pose_rad  (6,)  umi_traj_deg[0] in [m, rad]: P2P target, passed
                                     as-is to ArmCmdSimple.set_position
          pvt_pose_deg         (M,6) points actually streamed: the CSV knots plus the
                                     sub-points inserted so each step fits stream_control
          pvt_dur_s            (M,)  PVT duration of each point ([0] = lead_in_s)
          pvt_vel              (M,6) PVT velocity of each point (m/s, deg/s)
          time_scale           uniform slow-down of the CSV timing (PVT only)
        """
        c = self.cfg
        s = c['stream']
        log = self.get_logger()
        traj = tr.load_csv(_resolve_data(c, c['trajectory']['csv']))
        traj = tr.drop_non_increasing(traj)
        traj = tr.smooth(traj, c['trajectory'].get('smoothing_window', 1))
        frame = c['trajectory'].get('frame', 'ee')
        if frame == 'ee':
            # UMI tip pose -> robot tip pose -> flange -> TCP
            T_right = se3.inv(self.T_tip_umiee) @ se3.inv(self.T_flange_ee) @ self.T_flange_tcp
        elif frame == 'camera':
            T_right = se3.inv(self.T_flange_cam) @ self.T_flange_tcp
        else:
            raise RuntimeError(f'trajectory.frame must be ee or camera, got {frame}')
        T_base = tr.to_base(traj, T_base_tag, T_right)
        umi_traj_deg = tr.tm_poses_deg(T_base, ref_rad=np.zeros(3))   # first pose in +-180 deg

        bad = tr.bounds_violations(umi_traj_deg, c['safety']['bounds'])
        if bad:
            raise RuntimeError('trajectory leaves the safety box: ' + '; '.join(bad))

        lim = {k: float(s[k]) for k in ('translation_speed_limit_mps', 'rotation_speed_limit_dps',
                                         'translation_step_limit_m', 'rotation_step_limit_deg')}
        margin = float(s['limit_margin'])
        # stream_control's step limits are per PVTCommand call, so each CSV
        # segment is split into k_i sub-steps (CSV samples stay exact knots).
        knot_t, knot_r = tr.max_point_steps(umi_traj_deg)
        pvt_pose, seg_idx, k = tr.subdivide(T_base, umi_traj_deg, lim, margin, ref_rad=np.zeros(3))
        bad = tr.bounds_violations(pvt_pose, c['safety']['bounds'])
        if bad:
            raise RuntimeError('sub-points leave the safety box: ' + '; '.join(bad))
        out = tr.angle_range_violations(pvt_pose)
        if out:
            raise RuntimeError('PVT angles leave +-180 deg (stream kept continuous, start wrapped '
                               'into +-180): ' + '; '.join(out) + '. Nothing has moved.')

        need, s_speed, s_subdt, v_max, w_max = tr.required_time_scale(
            umi_traj_deg, traj.t_s, k, lim, margin, float(s['min_subpoint_dt_s']))
        ts_cfg = str(s['time_scale']).lower()
        time_scale = need if ts_cfg == 'auto' else float(s['time_scale'])
        if time_scale < need - 1e-9:
            raise RuntimeError(f'time_scale {time_scale:.2f} < {need:.2f} needed '
                               f'(speed limits {s_speed:.2f}, min_subpoint_dt_s {s_subdt:.2f})')
        if time_scale > float(s['max_time_scale']):
            raise RuntimeError(f'time scale {time_scale:.1f} > max_time_scale')
        pvt_dur, pvt_vel = tr.pvt_points(umi_traj_deg, traj.t_s, pvt_pose, seg_idx, k,
                                         time_scale, float(s['lead_in_s']))

        # Final guards on exactly what will be sent.
        t_step, r_step = tr.max_point_steps(pvt_pose)
        if (t_step > margin * lim['translation_step_limit_m'] + 1e-12
                or r_step > margin * lim['rotation_step_limit_deg'] + 1e-12):
            raise RuntimeError(f'internal: streamed step {t_step * 1000:.3f} mm / {r_step:.4f} deg '
                               'exceeds the step limits')
        if (np.abs(pvt_vel[:, :3]).max() > lim['translation_speed_limit_mps']
                or np.abs(pvt_vel[:, 3:]).max() > lim['rotation_speed_limit_dps']):
            raise RuntimeError('internal: streamed velocity exceeds the speed limits')
        # stream_control's watchdog aborts if no PVTCommand arrives for
        # stall_timeout_s; each point is sent at the start of its own duration.
        if float(pvt_dur.max()) >= float(s['stall_timeout_s']):
            raise RuntimeError(f'longest PVT point {pvt_dur.max():.3f} s >= stall_timeout_s '
                               f'{s["stall_timeout_s"]} s: stream_control would abort mid-stream')
        log.info(f'trajectory: {len(traj.t_s)} CSV poses, recorded {traj.t_s[-1]:.2f} s, '
                 f'largest CSV step {knot_t * 1000:.2f} mm / {knot_r:.3f} deg, '
                 f'peak axis speed {v_max:.3f} m/s, {w_max:.1f} deg/s (after smoothing)')
        log.info(f'split into {len(pvt_pose)} PVT points (k per segment {k.min()}..{k.max()}); '
                 f'largest streamed step {t_step * 1000:.3f} mm / {r_step:.4f} deg')
        log.info(f'time_scale {time_scale:.2f} (speed limits need {s_speed:.2f}, '
                 f'min_subpoint_dt_s needs {s_subdt:.2f}); point dt '
                 f'{pvt_dur[1:].min() * 1000:.1f}..{pvt_dur[1:].max() * 1000:.1f} ms; '
                 f'replay {pvt_dur.sum():.1f} s incl. {pvt_dur[0]:.2f} s lead-in')
        traj_start_pose_rad = np.concatenate([umi_traj_deg[0, :3], np.radians(umi_traj_deg[0, 3:])])
        g_init, g_cmds = None, []
        if self.gripper_on:
            # same clock as the PVT points: lead_in_s + time_scale * (t - t_first_pose)
            g_init, g_cmds = gr.schedule(self.gripper_track, traj.t0_abs_s, traj.t_s[-1],
                                         time_scale, float(s['lead_in_s']), self.gcfg)
            log.info(f'gripper: initial {g_init["percent"]:.1f} % -> {g_init["value"]:.4f}, '
                     f'{len(g_cmds)} commands during the stream')
        return dict(umi_traj_deg=umi_traj_deg, traj_start_pose_rad=traj_start_pose_rad,
                    pvt_pose_deg=pvt_pose, pvt_dur_s=pvt_dur, pvt_vel=pvt_vel,
                    time_scale=time_scale, gripper_initial=g_init, gripper_cmds=g_cmds,
                    knot_idx=pvt_plot.knot_indices(k))

    # ---------------- step 3: point to point ----------------
    def move_to_start(self, traj_start_pose_rad):
        """P2P move exactly like arm_cmd_simple: no time_scale involved.

        traj_start_pose_rad is [x,y,z m, rx,ry,rz rad], the unit
        ArmCmdSimple.set_position (set_positions LINE_T) and wait_until_arrived use.
        """
        p = self.cfg['point_to_point']
        target_rad = np.asarray(traj_start_pose_rad, float)
        cur = np.array(self.current_positions[:6], float)
        dist = float(np.linalg.norm(target_rad[:3] - cur[:3]))
        if dist > float(p['max_start_distance_m']):
            raise RuntimeError(f'start is {dist:.3f} m away (> max_start_distance_m)')
        # Same request as ArmCmdSimple.main(): set_position + wait_until_arrived.
        self.set_position([float(v) for v in target_rad], velocity=float(p['velocity']),
                          acc_time=float(p['acc_time']), blend_percentage=int(p['blend_percentage']),
                          fine_goal=bool(p['fine_goal']))
        if not self.wait_until_arrived(error=float(p['arrive_tol_m']), timeout=float(p['timeout_s'])):
            raise RuntimeError('timeout for reach target')
        t_end = time.time() + float(p['settle_s'])
        while time.time() < t_end:
            rclpy.spin_once(self, timeout_sec=0.02)
        now = np.array(self.current_positions[:6], float)
        dpos = np.linalg.norm(now[:3] - target_rad[:3]) * 1000
        drot = se3.angle_deg(se3.tm_pose_to_T(now)[:3, :3], se3.tm_pose_to_T(target_rad)[:3, :3])
        self.get_logger().info(f'arrived: {dpos:.1f} mm / {drot:.2f} deg from start target')
        return now

    # ---------------- step 4: PVT stream ----------------
    def stream(self, plan):
        """One PVTCommand per point of plan['pvt_pose_deg'] (CSV knots + sub-points),
        each sent at the start of its own duration."""
        s = self.cfg['stream']
        pts = plan['pvt_pose_deg']
        dur = plan['pvt_dur_s']
        vel = plan['pvt_vel']
        if not self.pvt_cli.wait_for_service(timeout_sec=5.0):
            raise RuntimeError(f"PVTCommand service '{s['command_service']}' not available "
                               '(is stream_control_node running?)')
        log = self.get_logger()
        n = len(pts)
        log.info(f'=== UMI REPLAY STREAM START: {n} points, {dur.sum():.1f} s ===')
        state = dict(abort=None)

        def _done(fut, k):
            try:
                r = fut.result()
            except Exception as e:  # noqa: BLE001
                state['abort'] = f'[{k}] service call failed: {e}'
                return
            if r.result != PVTCommand.Response.ROBOT_OK:
                state['abort'] = f'[{k}] result={r.result}: {r.message}'

        send_at = np.concatenate([[0.0], np.cumsum(dur)[:-1]])  # start of each segment
        g_cmds = plan.get('gripper_cmds') or []
        g_next = 0

        def _gripper_due(now_rel):
            # gripper commands share the PVT clock; sending never blocks this loop
            nonlocal g_next
            while g_next < len(g_cmds) and g_cmds[g_next]['t_s'] <= now_rel:
                gc = g_cmds[g_next]
                self.send_gripper_value(gc['value'])
                log.info(f'gripper {gc["percent"]:.1f} % -> {gc["value"]:.4f} at {gc["t_s"]:.2f} s')
                g_next += 1

        t0 = time.monotonic()
        for k in range(n):
            while True:
                rem = t0 + send_at[k] - time.monotonic()
                _gripper_due(time.monotonic() - t0)
                if rem <= 0:
                    break
                rclpy.spin_once(self, timeout_sec=min(rem, 0.002))
            if state['abort']:
                break
            q = PVTCommand.Request()
            q.header.stamp = self.get_clock().now().to_msg()
            q.client_id = str(s['client_id'])
            q.tick = k
            q.is_last = (k == n - 1)
            q.x_m, q.y_m, q.z_m = (float(v) for v in pts[k, :3])
            q.rx_deg, q.ry_deg, q.rz_deg = (float(v) for v in pts[k, 3:])
            q.vx_mps, q.vy_mps, q.vz_mps = (float(v) for v in vel[k, :3])
            q.wx_dps, q.wy_dps, q.wz_dps = (float(v) for v in vel[k, 3:])
            q.point_time_s = float(dur[k]) * float(s['pvt_point_time_ratio'])
            self.pvt_cli.call_async(q).add_done_callback(lambda f, k=k: _done(f, k))
            if k % 50 == 0:
                log.info(f'[{k}/{n}] x={q.x_m:.4f} y={q.y_m:.4f} z={q.z_m:.4f} dt={q.point_time_s:.3f}')
        t_end = time.time() + 1.0
        while time.time() < t_end:
            if not state['abort']:
                _gripper_due(time.monotonic() - t0)
            rclpy.spin_once(self, timeout_sec=0.02)
        if state['abort']:
            log.error(f'stream aborted: {state["abort"]}; sending STOP')
            self.send_event()
            return False
        log.info('=== UMI REPLAY STREAM END (stream_control_node logs/plots the tracking) ===')
        return True


def _ask(prompt):
    try:
        return input(prompt)
    except EOFError:
        print('\nno stdin (run with `ros2 run`, not inside a launch file); aborting')
        sys.exit(1)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = UmiReplay()
        node.check_gripper_ready()   # fails here, before any arm motion
        _ask('\nPoint the arm camera at the tag, keep the arm still, press Enter to measure... ')
        T_base_tag, tool_now = node.measure_T_base_tag()
        plan = node.plan(T_base_tag, tool_now)
        sp = plan['traj_start_pose_rad']          # m, rad
        sp_deg = np.degrees(sp[3:])
        print('\n========== RESOLVED START TARGET (base frame, TM tool_pose) ==========')
        print(f'  x={sp[0]:.4f}  y={sp[1]:.4f}  z={sp[2]:.4f} m')
        print(f'  rx={sp[3]:.4f}  ry={sp[4]:.4f}  rz={sp[5]:.4f} rad  '
              f'({sp_deg[0]:.2f}, {sp_deg[1]:.2f}, {sp_deg[2]:.2f} deg)')
        print(f'  arm_cmd_simple input (m, rad): {" ".join(f"{v:.4f}" for v in sp)}')
        cur = np.array(node.current_positions[:6], float)
        print(f'  current tool_pose (m, rad):    {" ".join(f"{v:.4f}" for v in cur)}')
        print(f'  distance: {np.linalg.norm(sp[:3] - cur[:3]):.3f} m')
        if _ask('Press Enter to MOVE to the start pose (type anything else to quit): ').strip():
            return
        now = node.move_to_start(sp)
        if node.gripper_on:
            gi = plan['gripper_initial']
            print(f'  setting gripper to the first UMI opening: {gi["percent"]:.1f} % -> {gi["value"]:.4f}')
            node.send_gripper_value(gi['value'])
            t_g = time.time() + float(node.gcfg.get('initial_settle_s', 1.5))
            while time.time() < t_g:
                rclpy.spin_once(node, timeout_sec=0.05)

        # ---- manual checkpoint: arm is at the UMI start pose, nothing streamed yet ----
        ratio = float(node.cfg['stream']['pvt_point_time_ratio'])
        measured_deg = np.concatenate([now[:3], np.degrees(now[3:6])])
        report, _ = tr.pvt_stream_report(plan['pvt_pose_deg'], plan['pvt_vel'],
                                         plan['pvt_dur_s'] * ratio, measured_deg)
        print('\n========== PVT STREAM CHECK (values exactly as sent in PVTCommand) ==========')
        print(report)
        print(f'  replay duration {plan["pvt_dur_s"].sum():.1f} s, time_scale {plan["time_scale"]:.2f}')
        if node.gripper_on:
            print(gr.gripper_report(node.gripper_track, plan['gripper_initial'],
                                    plan['gripper_cmds'], node.gcfg))
        else:
            print('  gripper: disabled (gripper.enabled false)')
        print(pvt_plot.first_point_text(plan['pvt_pose_deg'], measured_deg))
        s_cfg = node.cfg['stream']
        try:
            g = None
            if node.gripper_on and node.gcfg['backend'] == 'robotiq_cmd':
                gc = plan['gripper_cmds']
                g = ([c['t_s'] for c in gc], [c['value'] for c in gc], plan['gripper_initial']['value'])
            png, csv_path = pvt_plot.plot_pvt_stream(
                plan['pvt_pose_deg'], plan['pvt_vel'], plan['pvt_dur_s'],
                plan['pvt_dur_s'] * ratio, node.cfg.get('output_dir', '/ros2_ws/src/umi_replay/output'),
                knot_idx=plan['knot_idx'], measured_pose_deg=measured_deg,
                speed_limits=(float(s_cfg['translation_speed_limit_mps']),
                              float(s_cfg['rotation_speed_limit_dps'])),
                gripper=g,
                title=f'UMI replay PVT check: {len(plan["pvt_dur_s"])} points, '
                      f'{plan["pvt_dur_s"].sum():.1f} s, time_scale {plan["time_scale"]:.2f}')
            print(f'  PVT plot saved: {png}\n  PVT data saved: {csv_path}')
        except Exception as e:  # noqa: BLE001  plotting must never block the replay
            print(f'  WARNING: PVT plot not saved ({type(e).__name__}: {e}); continuing')
        if _ask('Press Enter to STREAM the trajectory (anything else quits, no motion): ').strip():
            return
        node.stream(plan)
    except KeyboardInterrupt:
        if node is not None:
            node.get_logger().warn('Ctrl-C: sending STOP')
            node.send_event()
    except (RuntimeError, KeyError, ValueError, OSError) as e:
        if node is not None:
            node.get_logger().error(f'{type(e).__name__}: {e}')
        else:
            print(f'{type(e).__name__}: {e}')
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
