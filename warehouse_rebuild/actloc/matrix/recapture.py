"""UnrealCV client in the warehouse environment. Only image quality controls retries."""

from io import BytesIO
import json
import os
from pathlib import Path
import sys
import time

import numpy as np
from PIL import Image
import unrealcv


def move(client, pose, separate=False):
    requested = np.r_[pose[:3] * 100.0, [round(float(v), 2) for v in pose[3:]]]
    # A second pass can also replay the two commands used by my_render_ue.
    commands = (
        [("location", requested[:3]), ("rotation", requested[3:])] if separate else [("pose", requested)]
    )
    for field, values in commands:
        text = " ".join("%.6f" % v for v in values)
        if client.request("vset /camera/0/" + field + " " + text) not in ("ok", b"ok"):
            raise RuntimeError("Camera command rejected")
    time.sleep(2.0)
    actual = np.array(client.request("vget /camera/0/pose").split(), dtype=float)
    np.testing.assert_allclose(actual[:3], requested[:3], atol=0.1, rtol=0)
    np.testing.assert_allclose((actual[3:] - requested[3:] + 180) % 360 - 180, 0, atol=0.01, rtol=0)
    return actual


def main(dest, meta):
    client = unrealcv.Client(("127.0.0.1", int(os.environ["UNREALCV_PORT"])))
    client.connect()
    if not client.isconnected():
        raise RuntimeError("UnrealCV unavailable")
    try:
        np.testing.assert_allclose(
            float(client.request("vget /camera/0/horizontal_fieldofview")), 90.0, atol=0.01, rtol=0
        )
        poses = np.loadtxt(str(dest / "stamped_Twc_ue.txt"))
        ids = json.loads(meta.read_text())["uniform"]
        # Finish an entire pass before revisiting misses. Camera motion between
        # failed captures is often enough to restore the RGB buffer.
        pending = [i for i in ids if not (dest / "pending/images" / ("%05d.png" % i)).exists()]
        for attempt in range(3):
            if not pending:
                return
            if attempt:
                move(client, np.array([-9.81652, -52.99706, 3.89975, -2.795, -1.079, 0.0]))
                client.request("vget /camera/0/lit png")
                client.request("vget /camera/0/depth npy")
            retry = []
            order = np.random.RandomState(42 + attempt).permutation(pending)
            for i in order:
                name = "%05d.png" % i
                target = dest / "pending/images" / name
                actual = move(client, poses[i, 1:], separate=attempt > 0)
                png = client.request("vget /camera/0/lit png")
                with Image.open(BytesIO(png)) as image:
                    if image.size != (640, 480):
                        raise ValueError("Invalid size")
                    bad = all(lo == hi for lo, hi in image.convert("RGB").getextrema())
                print(
                    time.ctime(),
                    name,
                    "attempt",
                    attempt + 1,
                    "uniform",
                    bad,
                    "pose",
                    actual,
                    flush=True,
                )
                if not bad:
                    tmp = target.with_suffix(".tmp")
                    with tmp.open("wb") as stream:
                        stream.write(png)
                        stream.flush()
                        os.fsync(stream.fileno())
                    tmp.replace(target)
                else:
                    retry.append(i)
            pending = retry
        if pending:
            raise RuntimeError("Uniform after reset, restart renderer at %05d.png" % pending[0])
    finally:
        client.disconnect()


if __name__ == "__main__":
    main(Path(sys.argv[1]), Path(sys.argv[2]))
