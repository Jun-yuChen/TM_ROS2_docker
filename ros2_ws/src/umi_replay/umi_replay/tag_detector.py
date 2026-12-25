"""AprilTag pose with the SAME detector and tag-frame convention as the UMI
post-processing (UMI_ORBSLAM3/postprocessing/tag_postprocess.py, detect()):

  OpenCV aruco DICT_APRILTAG_<family>, CORNER_REFINE_SUBPIX,
  object corners [-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0] (aruco corner order),
  optional yaw about tag z, solvePnPGeneric(SOLVEPNP_IPPE).
  => TAG origin = tag centre, x = corner0->corner1, y = corner3->corner0,
     z out of the tag face (towards the camera).

Using the same code path means T_CAM_TAG here is in the same TAG frame as
trajectory_tag_*.csv, with no axis flip to guess. (dt_apriltags / pupil_apriltags,
used elsewhere in py_gripper, return a tag frame with y down and z INTO the tag,
which differs from this by a 180 deg rotation about x.)
"""
import cv2
import numpy as np

from . import se3


class TagDetector:
    def __init__(self, family='36h11', tag_id=4, tag_size_m=0.05, tag_yaw_deg=0.0):
        self.tag_id = int(tag_id)
        fam = getattr(cv2.aruco, f'DICT_APRILTAG_{family}')
        dictionary = cv2.aruco.getPredefinedDictionary(fam)
        if hasattr(cv2.aruco, 'DetectorParameters'):
            prm = cv2.aruco.DetectorParameters()
        else:  # OpenCV < 4.7
            prm = cv2.aruco.DetectorParameters_create()
        prm.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        if hasattr(cv2.aruco, 'ArucoDetector'):
            det = cv2.aruco.ArucoDetector(dictionary, prm)
            self._detect = det.detectMarkers
        else:
            self._detect = lambda img: cv2.aruco.detectMarkers(img, dictionary, parameters=prm)
        s = tag_size_m / 2.0
        obj = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], float)
        yaw = np.radians(tag_yaw_deg)
        Rz = np.array([[np.cos(yaw), -np.sin(yaw), 0], [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1]])
        self.obj = obj @ Rz.T

    def detect(self, gray, K, D):
        """Return dict(T_cam_tag, reproj_px, ambiguity_ratio, corners, ids) or None.

        ambiguity_ratio = err(2nd IPPE solution) / err(best); < 2 means the planar
        flip ambiguity is not clearly resolved (tag seen nearly face-on / small).
        """
        corners, ids, _ = self._detect(gray)
        if ids is None:
            return None
        ids = ids.ravel()
        hit = np.flatnonzero(ids == self.tag_id)
        if len(hit) != 1:
            return None
        c = corners[hit[0]].reshape(4, 2).astype(float)
        ok, rvecs, tvecs, err = cv2.solvePnPGeneric(self.obj, c, K, D, flags=cv2.SOLVEPNP_IPPE)
        if not ok or len(rvecs) == 0:
            return None
        err = np.ravel(err) if err is not None else np.zeros(len(rvecs))
        best = int(np.argmin(err))
        Rm, _ = cv2.Rodrigues(rvecs[best])
        T = se3.make_T(Rm, np.ravel(tvecs[best]))
        ratio = float('inf')
        if len(err) > 1:
            other = float(np.sort(err)[1])
            ratio = other / max(float(err[best]), 1e-9)
        return dict(T_cam_tag=T, reproj_px=float(err[best]), ambiguity_ratio=ratio,
                    corners=c, ids=ids)


def average_poses(Ts):
    """Robust-ish average of a list of 4x4: median translation, chordal mean rotation."""
    Ts = np.asarray(Ts)
    t = np.median(Ts[:, :3, 3], axis=0)
    Rm = se3.mean_rotation(Ts[:, :3, :3])
    T = se3.make_T(Rm, t)
    spread_mm = float(np.max(np.linalg.norm(Ts[:, :3, 3] - t, axis=1)) * 1000)
    spread_deg = float(max(se3.angle_deg(Rm, R) for R in Ts[:, :3, :3]))
    return T, spread_mm, spread_deg
