"""Build portable 320 x 240 display copies. These never enter the localization pipeline."""

import argparse
import hashlib
from io import BytesIO
import os
from pathlib import Path
import time
import zipfile

from PIL import Image
import data as d


def encode(source):
    with Image.open(source) as image:
        if image.size != (640, 480):
            raise ValueError("Unexpected camera geometry")
        small = image.convert("RGB").resize((320, 240), Image.Resampling.LANCZOS)
        out = BytesIO()
        small.save(out, "WEBP", quality=55, method=4)
        return out.getvalue()


def add(bundle, key, content):
    entry = zipfile.ZipInfo(key)
    entry.external_attr = 0o644 << 16
    bundle.writestr(entry, content)


def build(views, path):
    target = path.with_suffix(".tmp")
    original_hash = None
    with zipfile.ZipFile(target, "w") as z:
        for v in views:
            changed = d.uniform_samples(v)
            if changed is None:
                raise ValueError("Missing original quality audit")
            for i in range(100):
                name = f"{i:05d}.png"
                add(z, f"{v.key}/{i:05d}.webp", encode(v.frames / name))
                if i in changed:
                    old = v.plan / "rendering/images" / name
                    digest = hashlib.sha256(old.read_bytes()).digest()
                    if original_hash is None:
                        add(z, "uniform.webp", encode(old))
                        original_hash = digest
                    elif digest != original_hash:
                        raise ValueError("Original uniform frames differ, store individual previews")
    target.replace(path)


def main(output, watch):
    if not d.ROOT.is_dir() or not d.has_recovery():
        raise ValueError("Select a live matrix with image quality results")
    output.mkdir(parents=True, exist_ok=True)
    pending = d.ROUTES.copy()
    while pending:
        views = [
            v
            for v in d.discover(True)
            if v.source == "Matrix" or (v.source == "GP-D" and v.front == "sift")
        ]
        for route in list(pending):
            group = [v for v in views if v.route == route]
            if len(group) < 16 or not all(v.frames.is_dir() for v in group):
                if not watch:
                    raise ValueError("Missing captures on " + route)
                continue
            path = output / (route + ".zip")
            build(group, path)
            print(route, len(group) * 100, "previews", path.stat().st_size, "bytes", flush=True)
            pending.remove(route)
        if pending:
            time.sleep(45)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--watch", action="store_true")
    args = parser.parse_args()
    main(args.output, args.watch)
