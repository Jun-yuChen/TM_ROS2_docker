#!/usr/bin/env python3
"""Test node: live flange and TCP pose in the AprilTag frame, from the L515 image only.

It NEVER moves the robot: no service client, no command publisher, and it does not
need the TM driver. Tag, camera topics and calibration are the ones replay_node uses
(config/replay.yaml), so it checks the same numbers the replay relies on:

  T_TAG_FLANGE = inv(T_F_C * T_CAM_TAG)
  T_TAG_TCP    = T_TAG_FLANGE * inv(T_GRIPPER_F)
  T_BASE_TAG   = tool_pose * inv(T_flange_tcp) * T_F_C * T_CAM_TAG   (same as replay_node;
                 tool_pose read from /feedback_states, subscribe only; needs the TM driver)

"TCP" here = the Robotiq fingertip of T_GRIPPER_F (174.0 mm, fingers CLOSED), not the
TCP set in TMflow (that one is at the flange).

Output:
  terminal                      both poses every print_period_s
  /umi_tag_pose/flange, /tcp    geometry_msgs/PoseStamped, frame_id 'apriltag',
                                one per frame in which the tag is accepted

Run (camera node must be up):
  ros2 run umi_replay tag_pose
  ros2 run umi_replay tag_pose --ros-args -p window:=1 -p print_period_s:=0.2
"""
import json
import os
from collections import deque

import numpy as np
import yaml

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from tm_msgs.msg import FeedbackState

from . import se3
from .replay_node import (_SHARE, _image_to_gray, _resolve, _resolve_data,
                          compute_T_base_tag, load_T_flange_tcp)
from .tag_detector import TagDetector, average_poses

TAG_FRAME = 'apriltag'


def poses_in_tag(T_cam_tag, T_flange_cam, T_flange_tip):
    """-> (T_TAG_FLANGE, T_TAG_TCP)"""
    T_tag_flange = se3.inv(T_flange_cam @ T_cam_tag)
    return T_tag_flange, T_tag_flange @ T_flange_tip


def fmt_pose(name, T):
    x, y, z = T[:3, 3] * 1000
    rx, ry, rz = np.degrees(se3.R_to_euler_xyz(T[:3, :3]))
    q = se3.R_to_quat(T[:3, :3])
    return (f'  {name:<6} xyz [{x:8.1f} {y:8.1f} {z:8.1f}] mm   '
            f'rxyz [{rx:7.2f} {ry:7.2f} {rz:7.2f}] deg   '
            f'quat xyzw [{q[0]:7.4f} {q[1]:7.4f} {q[2]:7.4f} {q[3]:7.4f}]')


class TagPose(Node):
    def __init__(self):
        super().__init__('umi_tag_pose')
        self.declare_parameter('config_file', os.path.join(_SHARE, 'config', 'replay.yaml'))
        self.declare_parameter('print_period_s', 0.5)
        self.declare_parameter('window', 15)   # frames averaged for the terminal; 1 = no averaging

        with open(_resolve(self.get_parameter('config_file').value)) as f:
            cfg = yaml.safe_load(f)
        self.cc = cfg['camera']
        with open(_resolve_data(cfg, cfg['umi_alignment_file'])) as f:
            tag = json.load(f)['tag']
        with open(_resolve(cfg['calibration_file'])) as f:
            cal = yaml.safe_load(f)
        self.T_flange_cam = se3.as_T(cal['T_F_C'], 'calibration T_F_C')
        self.T_flange_tip = se3.inv(se3.as_T(cal['T_GRIPPER_F'], 'calibration T_GRIPPER_F'))
        self.T_flange_tcp = load_T_flange_tcp(cal)
        self.tool_pose = None      # latest /feedback_states tool_pose (m, rad); read only
        self.tool_hist = deque(maxlen=max(1, int(self.get_parameter('window').value)))
        self.detector = TagDetector(tag['family'].removeprefix('tag'), tag['id'], tag['size_m'],
                                    tag.get('yaw_deg', 0.0))

        self.K = self.D = None
        self.frames = 0          # images since the last print
        self.window = deque(maxlen=max(1, int(self.get_parameter('window').value)))

        self.pub_flange = self.create_publisher(PoseStamped, '/umi_tag_pose/flange', 10)
        self.pub_tcp = self.create_publisher(PoseStamped, '/umi_tag_pose/tcp', 10)
        self.create_subscription(CameraInfo, self.cc['info_topic'], self._info_cb, 1)
        self.create_subscription(Image, self.cc['image_topic'], self._img_cb, 1)
        self.create_subscription(FeedbackState, 'feedback_states', self._fb_cb, 10)
        self.create_timer(float(self.get_parameter('print_period_s').value), self._print)

        self.get_logger().info(
            f"tag {tag['family']} id {tag['id']}, size {tag['size_m']} m; image {self.cc['image_topic']}; "
            f'TCP = fingertip {np.linalg.norm(self.T_flange_tip[:3, 3]) * 1000:.1f} mm from the flange. '
            'This node does not command the robot.')

    def _fb_cb(self, msg):
        self.tool_pose = np.array(msg.tool_pose[:6], float)

    def _info_cb(self, msg):
        self.K = np.array(msg.k, float).reshape(3, 3)
        d = np.array(msg.d, float) if self.cc.get('use_distortion', True) else np.zeros(5)
        self.D = d if d.size else np.zeros(5)

    def _img_cb(self, msg):
        if self.K is None:
            return
        try:
            gray = _image_to_gray(msg)
        except ValueError as e:
            self.get_logger().error(str(e), throttle_duration_sec=5.0)
            return
        self.frames += 1
        r = self.detector.detect(gray, self.K, self.D)
        if r is None:
            self.window.clear()   # never average across a gap
            self.tool_hist.clear()
            return
        self.window.append(r)
        if self.tool_pose is not None:
            self.tool_hist.append(self.tool_pose.copy())
        if r['ambiguity_ratio'] < self.cc['min_ambiguity_ratio']:
            return                # flip not resolved: shown as a warning, not published
        T_flange, T_tcp = poses_in_tag(r['T_cam_tag'], self.T_flange_cam, self.T_flange_tip)
        self._publish(self.pub_flange, T_flange, msg.header.stamp)
        self._publish(self.pub_tcp, T_tcp, msg.header.stamp)

    @staticmethod
    def _publish(pub, T, stamp):
        m = PoseStamped()
        m.header.stamp = stamp
        m.header.frame_id = TAG_FRAME
        m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, T[:3, 3])
        q = se3.R_to_quat(T[:3, :3])
        (m.pose.orientation.x, m.pose.orientation.y,
         m.pose.orientation.z, m.pose.orientation.w) = map(float, q)
        pub.publish(m)

    def _print(self):
        log = self.get_logger()
        frames, self.frames = self.frames, 0
        if self.K is None:
            log.warn(f"no camera_info on {self.cc['info_topic']}")
            return
        if frames == 0:
            self.window.clear()
            log.warn(f"no image on {self.cc['image_topic']}")
            return
        if not self.window:
            log.warn(f'tag id {self.detector.tag_id} not visible')
            return
        w = list(self.window)
        T_cam_tag, spread_mm, spread_deg = average_poses([r['T_cam_tag'] for r in w])
        ratio = float(np.median([r['ambiguity_ratio'] for r in w]))
        T_flange, T_tcp = poses_in_tag(T_cam_tag, self.T_flange_cam, self.T_flange_tip)
        lines = [f'in the AprilTag frame, mean of {len(w)} frames '
                 f'(tag {np.linalg.norm(T_cam_tag[:3, 3]) * 1000:.0f} mm from camera, '
                 f"reproj {np.median([r['reproj_px'] for r in w]):.2f} px, "
                 f'spread {spread_mm:.1f} mm / {spread_deg:.2f} deg)',
                 fmt_pose('flange', T_flange), fmt_pose('TCP', T_tcp)]
        warn = []
        if self.tool_pose is None:
            lines.append('  T_BASE_TAG: no /feedback_states yet (TM driver running?)')
        else:
            tp = np.mean(np.array(self.tool_hist), axis=0) if self.tool_hist else self.tool_pose
            T_bt = compute_T_base_tag(tp, self.T_flange_tcp, self.T_flange_cam, T_cam_tag)
            lines.append('in the TM base frame (tool_pose m, rad: '
                         + ' '.join(f'{v:.4f}' for v in tp) + ')')
            lines.append(fmt_pose('tag', T_bt))
            lines.append('  T_BASE_TAG [m] =')
            lines += ['    [' + '  '.join(f'{v:10.6f}' for v in row) + ']' for row in T_bt]
            if len(self.tool_hist) > 1:
                th = np.array(self.tool_hist)
                moved = np.linalg.norm(th[:, :3].max(0) - th[:, :3].min(0)) * 1000
                if moved > 2.0:
                    warn.append(f'arm moved {moved:.1f} mm during the averaging window: T_BASE_TAG unreliable')
        if spread_mm > self.cc['max_spread_mm'] or spread_deg > self.cc['max_spread_deg']:
            warn.append('large spread: camera moving, or unstable detection')
        if ratio < self.cc['min_ambiguity_ratio']:
            warn.append(f'flip ambiguity not resolved (ratio {ratio:.1f}): orientation may be wrong, '
                        'view the tag closer or more obliquely')
        if warn:
            log.warn('\n'.join(lines + ['  WARNING ' + s for s in warn]))
        else:
            log.info('\n'.join(lines))


def main(args=None):
    rclpy.init(args=args)
    node = TagPose()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
