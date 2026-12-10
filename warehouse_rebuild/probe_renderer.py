#!/usr/bin/env python3
"""Capture two reference viewpoints and verify UnrealCV pose and image transfer."""
import argparse
import os
import sys
import time
from io import BytesIO
from pathlib import Path

import numpy as np
import unrealcv
from PIL import Image


def select_reference_views(images):
    ranked = sorted(images.values(), key=lambda view: (view.point3D_ids >= 0).sum(),
                    reverse=True)
    first = ranked[0]
    for candidate in ranked[1:]:
        if ((candidate.point3D_ids >= 0).sum() >= 20
                and np.linalg.norm(first.twc() - candidate.twc()) > 0.5):
            return first, candidate
    raise RuntimeError("Could not find two well-observed views with distinct positions")


def request(client, command):
    response = client.request(command)
    if response is None or (isinstance(response, str) and response.lower().startswith("error")):
        raise RuntimeError("{}: {!r}".format(command, response))
    return response


def to_ue_pose(view, renderer):
    pose = renderer.standardTwcToUEPose(view.Twc())
    qt = renderer.ue_to_colmap_pose(pose[:3], pose[3:])
    np.testing.assert_allclose(qt[4:], view.tvec, rtol=0, atol=1e-6)
    np.testing.assert_allclose(abs(np.dot(qt[:4], view.qvec)), 1, rtol=0, atol=1e-6)
    return pose


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("repo", type=Path)
    parser.add_argument("run", type=Path, help="run prepared by prepare_run.py")
    args = parser.parse_args()
    sys.path.insert(0, str(args.repo / "act_map_exp/colmap_scripts"))
    import my_render_ue as renderer
    from utils.colmap_read_model import read_images_binary

    settings = dict(line.split("=", 1) for line in (args.run / "camera.env").read_text().splitlines())
    size = int(settings["FIF_WIDTH"]), int(settings["FIF_HEIGHT"])
    hfov = float(settings["FIF_HFOV"])
    views = select_reference_views(read_images_binary(
        str(args.run / "reference/sparse/0/images.bin")))
    output = args.run / "renderer_probe"
    output.mkdir(exist_ok=False)
    endpoint = os.environ.get("UNREALCV_HOST", "localhost"), int(os.environ.get("UNREALCV_PORT", "9000"))
    client = unrealcv.Client(endpoint)
    client.connect()
    if not client.isconnected():
        raise ConnectionError("UnrealCV connection failed at {}:{}".format(*endpoint))
    try:
        status = request(client, "vget /unrealcv/status")
        (output / "status.txt").write_text(str(status) + "\n")
        print("UnrealCV {}:{} status: {}".format(endpoint[0], endpoint[1], status))
        actual_fov = float(request(client, "vget /camera/0/horizontal_fieldofview"))
        np.testing.assert_allclose(actual_fov, hfov, rtol=0, atol=0.01)
        print("Server horizontal FOV: {:.6f} deg".format(actual_fov))
        poses, frames = [], []
        for index, view in enumerate(views):
            pose = to_ue_pose(view, renderer)
            pose_cm = np.r_[pose[:3] * 100, pose[3:]]
            response = request(client, "vset /camera/0/pose " + " ".join("{:.6f}".format(value) for value in pose_cm))
            if response not in ("ok", b"ok"):
                raise RuntimeError("UnrealCV pose rejected: {!r}".format(response))
            time.sleep(0.5)
            actual = np.array(request(client, "vget /camera/0/pose").split(), dtype=float)
            np.testing.assert_allclose(actual[:3], pose_cm[:3], rtol=0, atol=0.1)
            angle_delta = (actual[3:] - pose_cm[3:] + 180) % 360 - 180
            np.testing.assert_allclose(angle_delta, 0, rtol=0, atol=0.1)
            rgb = request(client, "vget /camera/0/lit png")
            with Image.open(BytesIO(rgb)) as frame:
                if frame.size != size:
                    raise ValueError("Expected RGB size {}, got {}".format(size, frame.size))
                frames.append(frame.convert("RGB").tobytes())
            depth = request(client, "vget /camera/0/depth npy")
            array = np.load(BytesIO(depth), allow_pickle=False).squeeze()
            if array.shape != size[::-1]:
                raise ValueError("Unexpected depth shape: {}".format(array.shape))
            valid = array[np.isfinite(array) & (array > 0)]
            if not valid.size:
                raise ValueError("No finite positive scene depth")
            (output / "{:05d}.png".format(index)).write_bytes(rgb)
            (output / "{:05d}.npy".format(index)).write_bytes(depth)
            poses.append(np.r_[index, pose])
            print("{} reference={} observations={} depth_valid={}/{} raw_median={:.6g}".format(
                index, view.name, (view.point3D_ids >= 0).sum(), valid.size,
                array.size, np.median(valid)))
        if frames[0] == frames[1]:
            raise ValueError("Identical decoded RGB at two distinct camera poses")
        np.savetxt(str(output / "stamped_Twc_ue.txt"), poses, fmt="%.10f",
                   header="time x_m y_m z_m pitch_deg yaw_deg roll_deg")
    finally:
        client.disconnect()


if __name__ == "__main__":
    main()
