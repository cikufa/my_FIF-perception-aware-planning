"""Build the viewer-only orthographic layer from the packaged Unreal warehouse."""

from io import BytesIO
from pathlib import Path
import argparse
import time

import numpy as np
from PIL import Image

# Edges in the same right-handed world frame as stamped_Twc.
LEFT, TOP, WIDTH, HEIGHT = -28, 66, 34, 55
PPM = 32
Z = 8.4
HERE = Path(__file__).resolve().parent


def tiles(folder):
    for y in range(10, 65, 6):
        for x in range(-28, 9, 6):
            yield x, y, folder / ("tile_%d_%d" % (x, y))


def capture(folder, port):
    import unrealcv

    folder.mkdir(parents=True, exist_ok=True)
    client = unrealcv.Client(("127.0.0.1", port))
    client.connect()
    try:
        fov = float(client.request("vget /camera/0/horizontal_fieldofview"))
        np.testing.assert_allclose(fov, 90)
        for x, y, path in tiles(folder):
            target = [100 * x, -100 * y, 100 * Z, -90, -90, 0]
            if path.with_suffix(".npy").exists() and path.with_suffix(".png").exists():
                continue
            for attempt in range(3):
                client.request("vset /camera/0/pose " + " ".join(map(str, target)))
                time.sleep(1.1 + attempt)
                actual = np.array(client.request("vget /camera/0/pose").split(), float)
                np.testing.assert_allclose(actual[:3], target[:3], atol=0.1)
                np.testing.assert_allclose(actual[3:], [270.1, 270, 0], atol=0.01)
                rgb = client.request("vget /camera/0/lit png")
                depth = np.load(BytesIO(client.request("vget /camera/0/depth npy")))
                if np.asarray(Image.open(BytesIO(rgb)).convert("RGB")).std() > 5:
                    break
            else:
                raise RuntimeError("Uniform RGB at " + str(path))
            path.with_suffix(".png").write_bytes(rgb)
            np.save(str(path), depth)
    finally:
        client.disconnect()


def rays():
    # UnrealCV reports radial distance. The camera clamps pitch at -89.9 degrees.
    v, u = np.indices((480, 640), dtype=float)
    u = (u + 0.5 - 320) / 320
    v = (v + 0.5 - 240) / 320
    angle = np.deg2rad(0.1)
    s, c = np.sin(angle), np.cos(angle)
    return np.array([u, s - c * v, -c - s * v]) / np.sqrt(1 + u*u + v*v)


def build(folder, output):
    from scipy.ndimage import distance_transform_edt

    shape = (HEIGHT * PPM, WIDTH * PPM)
    height = np.full(shape, -np.inf)
    color = np.zeros((*shape, 3), np.uint8)
    floor_rgb = np.zeros((*shape, 3), np.float32)
    floor_weight = np.zeros(shape, np.float32)
    directions = rays()
    for x, y, path in tiles(folder):
        depth = np.load(path.with_suffix(".npy"))
        rgb = np.asarray(Image.open(path.with_suffix(".png")).convert("RGB"))
        assert depth.shape == rgb.shape[:2] == (480, 640)
        dx, dy, dz = directions * depth
        i = np.floor((TOP - y - dy) * PPM).astype(int)
        j = np.floor((x + dx - LEFT) * PPM).astype(int)
        z = Z + dz
        ok = (i >= 0) & (i < shape[0]) & (j >= 0) & (j < shape[1]) & (z >= -0.2) & (z < 5.2)
        # Blend overlapping floor views to soften tile boundaries. Discard ceiling lights.
        floor = ok & (z < 0.04)
        weight = np.exp(-0.095 * (dx[floor]**2 + dy[floor]**2))
        np.add.at(floor_weight, (i[floor], j[floor]), weight)
        np.add.at(floor_rgb, (i[floor], j[floor]), weight[:, None] * rgb[floor])
        # Prefer the highest observed surface. Favor near-vertical rays on flat floors.
        score = z - 0.004 * (dx*dx + dy*dy)
        np.maximum.at(height, (i[ok], j[ok]), score[ok])
        keep = np.zeros_like(ok)
        keep[ok] = height[i[ok], j[ok]] == score[ok]
        color[i[keep], j[keep]] = rgb[keep]
    floor = (height < 0.04) & (floor_weight > 0)
    color[floor] = floor_rgb[floor] / floor_weight[floor, None]
    gaps, (i, j) = distance_transform_edt(~np.isfinite(height), return_indices=True)
    color = color[i, j]
    color[gaps > 5] = (39, 51, 64)
    Image.fromarray(color).save(output, quality=92)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--capture", type=int, metavar="UNREALCV_PORT")
    args = parser.parse_args()
    if args.capture:
        capture(args.folder, args.capture)
    else:
        build(args.folder, HERE / "warehouse.webp")
