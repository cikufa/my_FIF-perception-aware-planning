"""Synthetic regression test for the compiled native PIVOT pose exporter."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "warehouse_rebuild/pointing"))
import angles


class NativeExportTests(unittest.TestCase):
    @unittest.skipUnless((REPO / ".actloc/bin/pivot_pointing").exists(), "Build pointing/build.sh first")
    def test_rolled_endpoints_and_pole(self):
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory)
            output = source / "planned"
            output.mkdir()
            poses = np.tile(np.eye(4), (5, 1, 1))
            poses[:, 0, 3] = np.arange(5) / 3
            poses[:, :3, :3] = angles.rotations(np.array([
                [1.0, .52], [1.2, .7], [1.3, .9], [1.5, 1.1], [1.5, np.pi/2]]))
            poses[-1, :3, 2] = [0, 0, 1]
            poses[:, :3, :3] = poses[:, :3, :3] @ np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]])
            raw = np.c_[np.arange(5) * .1, poses.reshape(5, 16)]
            np.savetxt(source / "stamped_Twc.txt", raw, fmt="%.17g")
            points = source / "points3D.txt"
            points.write_text("# test\n1 2 3 4 0 0 0 0.1 1 0\n")
            env = {k: v for k, v in os.environ.items() if not k.startswith("FOV_OPT_")}
            env.update(FOV_OPT_MAX_ITERATION="1", FOV_OPT_OCCLUSION_BACKEND="none")
            subprocess.run([REPO / ".actloc/bin/pivot_pointing", source, output, "0", points],
                           cwd=source, env=env, check=True, capture_output=True, timeout=30)
            planned = np.loadtxt(output / "stamped_Twc.txt")
            ue = np.loadtxt(output / "stamped_Twc_ue.txt")
            cmd = angles.extract(planned)
            np.testing.assert_allclose(planned[[0, -1]][:, [3, 7, 11]],
                                       raw[[0, -1]][:, [3, 7, 11]], rtol=0, atol=2e-6)
            np.testing.assert_allclose(cmd[-1], [cmd[-2, 0], np.pi/2], atol=2e-6)
            np.testing.assert_array_equal(ue[:, 6], 0)
            np.testing.assert_allclose(ue[:, 4], np.rad2deg(cmd[:, 1]), atol=1e-5)
            np.testing.assert_allclose(np.unwrap(np.deg2rad(-ue[:, 5])), cmd[:, 0], atol=1e-6)
            angles.save(output, raw, cmd, allow_vertical=True)
            saved = np.loadtxt(output / "stamped_Twc.txt")
            cols = [0, 4, 8, 12]
            np.testing.assert_array_equal(saved[:, cols], raw[:, cols])
            np.testing.assert_allclose(saved[:, [3, 7, 11]], planned[:, [3, 7, 11]], atol=2e-6)
            np.testing.assert_allclose(np.loadtxt(output / "stamped_Twc_ue.txt"), ue, atol=1e-5)
