"""World azimuth and elevation at fixed optical centers, in radians."""
from pathlib import Path
import sys

import numpy as np

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "act_map_exp/colmap_scripts"))
from my_render_ue import standardTwcToUEPose


def forward(raw):
    if raw.shape != (100, 17) or not np.isfinite(raw).all() or np.any(np.diff(raw[:, 0]) <= 0):
        raise ValueError("Expected 100 finite, time-ordered camera transforms")
    delta = np.diff(raw[:, [4, 8]], axis=0)
    yaw = np.arctan2(delta[:, 1], delta[:, 0])
    for i in np.flatnonzero(np.linalg.norm(delta, axis=1) < 1e-6):
        yaw[i] = yaw[i-1] if i else 0.
    return np.column_stack((np.unwrap(np.r_[yaw, yaw[-1]]), np.zeros(len(raw))))


def rotations(angles):
    yaw, pitch = angles.T
    cy, sy = np.cos(yaw), np.sin(yaw)
    cp, sp = np.cos(pitch), np.sin(pitch)
    right = np.column_stack((sy, -cy, np.zeros_like(yaw)))
    view = np.column_stack((cy*cp, sy*cp, sp))
    return np.stack((right, np.cross(view, right), view), axis=2)


def extract(raw):
    rotation = raw[:, 1:].reshape(-1, 4, 4)[:, :3, :3]
    x, y, z = rotation[:, :, 2].T
    # At a pole the view does not encode yaw. Read it from the level right axis.
    yaw = np.where(np.hypot(x, y) == 0, np.arctan2(rotation[:, 0, 0], -rotation[:, 1, 0]),
                   np.arctan2(y, x))
    angles = np.column_stack((np.unwrap(yaw), np.arctan2(z, np.hypot(x, y))))
    np.testing.assert_allclose(rotation, rotations(angles), rtol=0, atol=2e-6)
    return angles


def save(folder, raw, angles, *, allow_vertical=False):
    pitch = np.max(np.abs(angles[:, 1]))
    if not np.isfinite(angles).all() or pitch > np.pi/2 or (pitch == np.pi/2 and not allow_vertical):
        raise ValueError("Invalid camera angles")
    folder.mkdir(parents=True, exist_ok=True)
    poses = np.tile(np.eye(4), (len(raw), 1, 1))
    poses[:, :3, :3] = rotations(angles)
    poses[:, :3, 3] = raw[:, [4, 8, 12]]
    ue = np.array([standardTwcToUEPose(pose) for pose in poses])
    np.savetxt(folder / "stamped_Twc.txt", np.c_[raw[:, 0], poses.reshape(len(raw), 16)], fmt="%.17g")
    np.savetxt(folder / "stamped_Twc_ue.txt", np.c_[np.arange(len(raw)), ue], fmt="%.17g")
    np.savetxt(folder / "yaw_pitch.csv", np.c_[raw[:, [0, 4, 8, 12]], angles], delimiter=",",
               fmt="%.17g", header="time_s,x_m,y_m,z_m,yaw_rad,pitch_rad", comments="")
