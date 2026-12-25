# AprilTag-frame dataset

Units: metres, quaternions xyzw. TAG origin = tag centre, z out of the tag face.

- `trajectory_tag_ee.csv` / `_tum.txt`: fused T_TAG_EE (use this)
- `trajectory_tag_color.csv`: fused T_TAG_COLOR
- `trajectory_tag_ee_image_only.csv`: PnP only, detected frames only
- `frames.csv`: image path and per-frame quality
- `alignment.json`: transforms, parameters, statistics
