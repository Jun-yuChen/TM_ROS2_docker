# umi_replay

Replays a UMI hand-held demonstration (expressed in an AprilTag frame) on the TM arm.

1. The arm camera sees the same AprilTag; the node computes `T_BASE_TAG`.
2. Every CSV pose is moved into the robot base frame (`umi_traj_deg`, m + deg).
3. The start pose (`traj_start_pose_rad`, m + rad) is printed; after **Enter** the arm moves there
   point-to-point with `py_gripper.arm_cmd_simple.ArmCmdSimple` (`set_positions`, `LINE_T`).
   `time_scale` is not used here.
   Right after arriving, the gripper is set to the first UMI opening (`gripper.enabled`).
4. **Checkpoint at the start pose** (`main()` after `move_to_start`): the node prints, for the
   PVT commands exactly as they will be sent, the min and max of x, y, z (m), rx, ry, rz (deg),
   vx..vz (m/s), vrx..vrz (deg/s) and `point_time_s` (s), plus the largest |step| between
   consecutive points per component (mm / deg) and where it occurs, including the step from
   the measured arm pose to point 0 (`trajectory.pvt_stream_report`, ROS-free). This replaces
   the old `confirm_before_stream` prompt; the setting is gone and the check is always asked.
   It also prints the gripper: UMI opening_percent / opening_m min/max/mean, the first value
   and the min/max/number of gripper commands (`gripper.gripper_report`).
   Then the first PVT point next to the measured arm pose and their difference (m, mm, deg),
   and a plot of every component saved to `output_dir` (default `/ros2_ws/src/umi_replay/output`,
   created if missing) as `pvt_check_<YYYYmmdd_HHMMSS>.png`, plus the raw stream as `.csv` next to it
   (`umi_replay/pvt_plot.py`, ROS-free, matplotlib Agg). One subplot each for x, y, z, rx, ry, rz,
   vx..vz, vrx..vrz, point_time_s and the Robotiq gap; x axis = replay send time (time_scale applied);
   CSV knots, point 0, the measured pose at t=0 and the speed limits are marked. A plotting error
   only prints a warning; the Enter prompt still follows.
5. After **Enter** at that checkpoint, the trajectory is streamed to `stream_control_node` as `PVTCommand`s.
   CSV samples are exact knots at (t_i − t_0) × `time_scale`; each CSV segment is split into
   k_i equal sub-steps (position linear, rotation slerp) so every streamed step fits
   0.8 × stream_control's per-call step limits (2 mm / 0.4°).
   Sub-point duration = (t_i − t_{i−1}) × `time_scale` / k_i, velocity = the segment's
   constant velocity, `point_time_s` = duration × `pvt_point_time_ratio` (0.9, same as `trajectory_generator_node`). Each point is sent
   at the start of its own duration. `time_scale` (auto) is the larger of what the speed
   limits need and what keeps every sub-point ≥ `min_subpoint_dt_s` (10 ms).
   The gripper follows UMI `gripper.csv` on the same clock — see **Robotiq 2F-85 gripper** below.

## Run

```bash
# inside the TM container, TM driver already running (feedback_states, set_positions, send_script)
# and the wrist L515 publishing the topics set in replay.yaml camera.* (default /camera/camera/color/{image_raw,camera_info})
cd /ros2_ws && colcon build --packages-select umi_replay && source install/setup.bash
ros2 launch umi_replay umi_replay_launch.py          # terminal 1: stream_control_node
ros2 run umi_replay umi_replay                       # terminal 2: interactive replay
ros2 run umi_replay umi_replay --ros-args -p config_file:=/abs/path/replay.yaml
```

### Choosing the trajectory

Each dataset has its own folder in `data/`. In `config/replay.yaml` set `trajectory_dir`, then restart the node:

```yaml
trajectory_dir: /ros2_ws/src/umi_replay/data/RedButton_1231_02   # or another folder in data/
calibration_file: /ros2_ws/src/py_gripper/calibration/REAL_ROBOT_Config.yaml
```

`alignment.json`, `trajectory_tag_ee.csv` and `gripper.csv` are all taken from that folder. The data is
read from the source tree and not installed; with `colcon build --symlink-install` no rebuild is needed.

Ctrl-C during the replay sends a TM `STOP` event (`ArmCmdSimple.send_event`).

## Test node: flange and TCP pose in the AprilTag frame

```bash
ros2 run umi_replay tag_pose        # only the L515 node must be running; Ctrl-C to stop
```

`umi_replay/tag_pose_node.py` never commands the robot. The TM driver is optional: when `/feedback_states` is
published, the node also prints `T_BASE_TAG` (tag in the robot base frame). It uses the
same `replay.yaml`, tag and calibration as the replay: `T_TAG_FLANGE = inv(T_F_C · T_CAM_TAG)`,
`T_TAG_TCP = T_TAG_FLANGE · inv(T_GRIPPER_F)`. TCP = Robotiq fingertip, 174.0 mm (closed fingers),
not the TMflow TCP (which is at the flange). It prints both poses (mean of the last `window` = 15
frames, every `print_period_s` = 0.5 s; mm, TM Euler deg, quaternion xyzw) and publishes the
unaveraged per-frame poses as `PoseStamped` on `/umi_tag_pose/flange` and `/umi_tag_pose/tcp`
(m, frame_id `apriltag`).

## Robotiq 2F-85 gripper

The replay drives the gripper from UMI `gripper.csv` in `trajectory_dir` (`opening_percent`, 0 % closed ..
100 % open) through the Robotiq ROS 2 driver in `src/robotiq_driver` (do not modify it).
Default `gripper.backend: robotiq_cmd`; `tm_io` (TM `/set_io` module 1 pin 0, open/close only)
and `gripper.enabled: false` remain available in `replay.yaml` as fallbacks (`tm_io`: close below
`io_close_below_percent` 30 %, open above `io_open_above_percent` 40 %, as `arm_cmd_simple.set_gripper`).
Source unmodified.

**Driver** (`src/robotiq_driver`, ROS 2 / Humble, Stanley Innovation robotiq_85 port)

| package | type | content |
|---|---|---|
| `robotiq_85_msgs` | ament_cmake | `GripperCmd`, `GripperStat` |
| `robotiq_85_driver` | ament_python | node `robotiq_85_driver`, test scripts, `launch/gripper_driver.launch.py` |
| `robotiq_85_description` | ament_cmake | URDF / meshes, `view_gripper.launch.py` (RViz only) |
| `robotiq_85_gripper` | ament_cmake | metapackage |

* Connection: **Modbus RTU over a USB-RS485 adapter to the PC** (not via the TM tool flange).
  Launch args `comport` (default `/dev/ttyUSB0`), `baud` (115200), `sim_mode` (false),
  `num_grippers` (1). The container mounts the host `/dev`; pyserial is installed.
* Topics: subscribes `/gripper/cmd` (`GripperCmd`), publishes `/gripper/stat` (`GripperStat`)
  and `/joint_states` at 100 Hz. Also `single_robotiq_85_action_server`
  (`control_msgs/GripperCommand`), not used here.
* `GripperCmd`: `emergency_release`, `emergency_release_dir`, `stop`, `position`, `speed`, `force`.
  `position` = finger gap in m, **0.0 closed .. 0.085 open** (clamped); `speed` clamped to
  0.013..0.1 m/s; `force` clamped to 5..220 (values below 5, e.g. `force: 1.0`, = weakest grip).
* `GripperStat`: `is_ready`, `is_reset`, `is_moving`, `obj_detected`, `fault_status`, `position`,
  `requested_position`, `current`.
* On start-up the driver deactivates and re-activates the gripper: **the fingers move by
  themselves for a second or two**. Keep hands clear.

**Build and start** (in the TM container)

```bash
cd /ros2_ws && colcon build --packages-select robotiq_85_msgs robotiq_85_driver robotiq_85_description robotiq_85_gripper umi_replay
source install/setup.bash
ros2 launch robotiq_85_driver gripper_driver.launch.py comport:=/dev/ttyUSB0   # real gripper
ros2 launch robotiq_85_driver gripper_driver.launch.py sim_mode:=true          # fake gripper, no hardware
ros2 topic echo /gripper/stat --once                                            # is_ready true, fault_status 0
```

**Open / close test** (second terminal, driver running)

```bash
ros2 run robotiq_85_driver robotiq_85_test_close                                          # open (default)
ros2 run robotiq_85_driver robotiq_85_test_close --ros-args -p open:=false -p close:=true  # close
```

`robotiq_85_test_close` re-sends its command every second until Ctrl-C (0.02 m/s, weakest force);
`open` defaults to true, so closing needs `open:=false`. Both test scripts can hang if the
gripper is not ready when they start. `robotiq_85_test` (closed -> 1/3 -> 1/2 -> open) only ever
sends "close" as written; don't use it. Single commands instead:

```bash
ros2 topic pub --once /gripper/cmd robotiq_85_msgs/msg/GripperCmd "{position: 0.085, speed: 0.05, force: 5.0}"   # open
ros2 topic pub --once /gripper/cmd robotiq_85_msgs/msg/GripperCmd "{position: 0.0, speed: 0.05, force: 5.0}"     # close
ros2 topic pub --once /gripper/cmd robotiq_85_msgs/msg/GripperCmd "{position: 0.0754, speed: 0.05, force: 5.0}"  # UMI clip, 88.65 %
```

**What umi_replay does with it** (`umi_replay/gripper.py`, `replay_node.py`, `replay.yaml` `gripper:`)

* Mapping: `position = clip(offset_m + scale × opening_percent / 100 × 0.085, 0, 0.085)`
  (`scale` 1.0, `offset_m` 0, `invert` false -> UMI 100 % = 0.085 m open). `speed` 0.1, `force` 1.0.
* Before any arm motion (right after start-up) the node requires a `/gripper/cmd` subscriber
  **and** a `/gripper/stat` with `is_ready` true and `fault_status` 0 within
  `ready_timeout_s` (10 s); otherwise it stops with the reason ("Nothing has moved").
  A subscriber alone is not enough: the driver subscribes before it has contacted the gripper.
* After the point-to-point move to the start pose: gripper set to the first UMI opening, then
  `initial_settle_s` (1.5 s). The checkpoint prints gripper min/max/first value and command count.
* During the stream: commands on the PVT clock `lead_in_s + time_scale × (t − t_0)`, sent from the
  PVT loop without blocking it, only on a change > `deadband_percent` (2 %) and at least
  `min_command_interval_s` (0.2 s) apart.
* data1221_01: opening 87.4–90.0 % (mean 88.5 %) for the whole clip = no grasp; first command
  88.65 % -> 0.0754 m, no commands during the stream. With the fingers open the tip is ~160–162 mm
  from the flange, not the 174.0 mm (closed) in `T_GRIPPER_F` (~12–14 mm along the approach axis).

## Files

| file | what |
|---|---|
| `config/replay.yaml` | behaviour only: file paths, topics, limits, time scaling, safety box |
| *calibration_file* (default `/ros2_ws/src/py_gripper/calibration/REAL_ROBOT_Config.yaml`) | robot transforms, read directly: `T_F_C` (wrist camera in flange), `T_GRIPPER_F` (flange in Robotiq tip frame), optional `T_flange_tcp`. |
| `alignment.json` in `trajectory_dir` (`umi_alignment_file`) | UMI side: tag family/id/size/yaw |
| `umi_replay/replay_node.py` | node: tag measurement, `plan()`, `move_to_start()`, `stream()` |
| `umi_replay/tag_pose_node.py` | test node: flange / TCP pose in the tag frame, no robot motion |
| `umi_replay/trajectory.py` | CSV loading, smoothing, base transform, segment subdivision, time scaling, PVT points (no ROS) |
| `umi_replay/tag_detector.py` | AprilTag PnP identical to UMI `tag_postprocess.py` |
| `umi_replay/se3.py` | numpy SE(3) / quaternion / TM Euler helpers |
| `launch/umi_replay_launch.py` | `stream_control_node` with the replay limits |

## stream_control behaviour this relies on (`stream_control/stream_control_node.py`)

* `point_time_s` is passed straight into `PVTPoint(..., t)` (3 decimals), so variable segment
  times are accepted. Otherwise it is only used for the "ack slower than the period" overload flag.
* Step limits `translation_step_limit_m` / `rotation_step_limit_deg` are **per call**
  (|pose_k − pose_{k−1}| per axis), not per second. Slowing down does not make a step smaller.
  A violating point is truncated **and answered `ROBOT_ERROR`**, which makes this node stop and send STOP.
* Speed limits clamp the velocity fields per axis (m/s, deg/s); `time_scale` is chosen for these.
* Watchdog: no request for `stall_timeout_s` (0.5 s) aborts the stream, so every segment
  (including the lead-in point) must be shorter than that; `plan()` checks it.
* No fixed 10 ms cadence is assumed by stream_control itself (only its default when `point_time_s <= 0`).

## Frame conventions found

* Naming: `T_A_B` = pose of B in A, `p_A = T_A_B p_B`; metres; quaternions `xyzw`.
* **TAG** (UMI `tag_postprocess.py`): origin = tag centre, x = corner0→corner1,
  y = corner3→corner0, z out of the tag face. Detector: OpenCV aruco
  `DICT_APRILTAG_36h11`, `SOLVEPNP_IPPE` with object corners `[-s,s],[s,s],[s,-s],[-s,-s]`.
  `tag_detector.py` uses exactly this, so no axis conversion is needed.
  (`dt_apriltags`/`pupil_apriltags`, used by other py_gripper scripts, give y down / z into
  the tag, i.e. a 180° rotation about x from this frame, so they are NOT used here.)
* Tag for data1221_01: family 36h11, **id 4**, size 0.05 m, yaw 0 (`alignment.json`).
* `trajectory_tag_ee.csv` = fused `T_TAG_EE(t)`; `EE` = **`yam_ee`** (UMI gripper TCP;
  `camera_calibration.yaml: ee_frame: yam_ee, includes_umi_to_yam_local_z_180_deg: true`).
  `T_TAG_EE = T_TAG_COLOR * T_COLOR_EE`, `T_COLOR_EE` in `alignment.json`
  (camera ≈ 0.15 m behind the EE along its optical axis, tilted ~10°).
* `trajectory_tag_color.csv` = fused `T_TAG_COLOR(t)` (`camera_color_optical_frame`).
* Timing: 516 poses, ~60 Hz, 8.6 s, from `timestamp_ns` (relative time used).
* TM: `tool_pose` = `[x,y,z,rx,ry,rz]` in m/rad, `R = Rz·Ry·Rx` (scipy extrinsic `'xyz'`,
  established by `verify_euler_convention.py`). `set_positions` uses m/rad,
  `PVTCommand` uses m and **degrees**.
* Robot calibration (`REAL_ROBOT_Config.yaml`, wrist L515, 2026-12-14): `T_F_C` = camera in
  flange; `T_GRIPPER_F` = flange in the Robotiq 2F-85 tip frame, tip 174.0 mm (closed) along
  flange z; the hand-eye assumes the TMflow TCP is at the flange (0 offset).
* UMI `yam_ee` (UMI `aruco_calibration.yaml`): origin = ArUco ID 3 centre on the UMI gripper,
  +z = tool/approach direction (= handle +X), +x = handle +Y, +y = handle +Z (up). The
  UMI→YAM 180° z flip is already inside the CSV. The origin is a marker, not a fingertip, so it
  does not depend on finger opening. The finger-closing axis is not written down anywhere.

## Chain

```
T_BASE_TAG   = T_BASE_TCP(now) · inv(T_flange_tcp) · T_F_C · T_CAM_TAG(now)
frame: ee     T_BASE_TCP(t) = T_BASE_TAG · T_TAG_UMIEE(t) · inv(R_robottip_umiee) · T_GRIPPER_F · T_flange_tcp
frame: camera T_BASE_TCP(t) = T_BASE_TAG · T_TAG_COLOR(t) · inv(T_F_C) · T_flange_tcp
```

## Assumptions / items to confirm

1. **Tag size.** UMI post-processing reported `tag_scale_ratio = 1.55` (it suggested the tag
   may be ≈0.032 m, not 0.05 m). Tag parameters are read from the dataset's `alignment.json`; if the size
   is wrong the dataset must be re-post-processed.
2. **TCP — confirmed 2026-12-24:** the TMflow TCP is at the flange, so `T_flange_tcp` = identity
   (no key in the calibration file) and the arm is commanded with flange poses. If TMflow is ever
   switched to the 174 mm gripper TCP, add `T_flange_tcp` = inv(`T_GRIPPER_F`) to the calibration file.
3. **Camera topics** must be the wrist L515's colour stream (the frame `T_F_C` was calibrated for).
4. **Tip length** 174.0 mm (closed fingers) from `T_GRIPPER_F`; 160.1 mm when fully open.
5. **`R_robottip_umiee`** (replay.yaml) = **Rz(180°)** since 2026-12-26 (identity before). The UMI
   camera is on +y of yam_ee (+68.7 mm), the wrist L515 on −y of the robot tip (−108.2 mm), and the
   user confirmed the L515 axes match the flange (so `T_F_C` is right). With identity the replay
   rolled the wrist ~180° about the approach axis to reach the start pose (RedBottom_1225_01 178.9°,
   RedBottom_1226_02 179.6°); with Rz(180°) it is 9.0° / 11.2°. Assumes the 2F-85 fingers close along
   flange x like the UMI fingers along UMI x (else ±90° about z).
6. TM Euler `R = Rz·Ry·Rx` for `tool_pose` and `PVTPoint`.
   **Angle range (2026-12-26):** the first trajectory pose is wrapped into ±180° (start target and
   PVT point 0); the rest keeps one constant 360° offset per axis, so consecutive PVT points never
   jump by 360°. `plan()` refuses (before any motion) if any streamed rx/ry/rz leaves ±180°
   (`trajectory.angle_range_violations`). Previously the angles were shifted onto the arm's current
   360° branch, which could give e.g. rz = −267°.
7. **Step limits:** at 60 Hz the smoothed data moves up to ~12 mm / 0.9° per sample, so CSV
   segments are subdivided to fit the per-call limits, now 2 mm / 0.4° (0.7 mm / 0.1° before). The speed
   limits are 0.20 m/s and 40°/s. `replay.yaml` and `umi_replay_launch.py` must hold the same values.
8. `pvt_point_time_ratio` is 0.9, same as `trajectory_generator_node`.
9. stream_control's own launch files misspell `rotation_speed_limit_dps` (as `..._dp`), so they run at 2°/s.
10. Safety box is a placeholder.
11. The calibration file has only `T_F_C` and `T_GRIPPER_F` (`T_NET_GRASP` was removed 2026-12-24).
