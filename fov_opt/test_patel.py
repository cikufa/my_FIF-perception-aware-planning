"""Synthetic COLMAP, mask and queue fixtures. No warehouse planner or renderer."""
import csv
from contextlib import redirect_stderr
import io
import json
from pathlib import Path
import struct
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import numpy as np

import experiment as ex
import angles
import compare_baselines as report
from jobs import check_plan, jobs
import patel
from test_experiment import selection


def mapping(run):
    # Unsorted image and landmark IDs. Camera 8 has a 180-degree world-to-camera yaw.
    model = run / "reference/sparse/0"
    model.mkdir(parents=True)
    with (model / "images.bin").open("wb") as stream:
        stream.write(struct.pack("<Q", 3))
        for image, q, tx, ids in [(8, (0, 0, 0, 1), 1, [913, 16, -1]),
                                  (2, (1, 0, 0, 0), 1, [913, 41]),
                                  (5, (1, 0, 0, 0), -9, [22])]:
            stream.write(struct.pack("<i7di", image, *q, tx, 0, 0, 1))
            stream.write(f"{image}.png".encode() + b"\0")
            stream.write(struct.pack("<Q", len(ids)))
            for pid in ids:
                stream.write(struct.pack("<ddq", 0., 0., pid))
    (run / "pivot_landmarks").mkdir()
    (run / "pivot_landmarks/points3D.txt").write_text(
        "# Test tracks\n913 6 0 0 0 0 0 0 8 0 2 0\n41 0 2 2 0 0 0 0 2 1\n"
        "16 0 0 -9 0 0 0 0 8 1\n22 0 100 0 0 0 0 0 5 0\n")
    (run / "camera.env").touch()
    (run / "pivot_params.yaml").write_text("fixed_params: {fov_schedule: '30'}\n")


def fake_pivot(run, sources, backend, env, yaw_pitch_only):
    assert backend == "depthmap" and yaw_pitch_only
    for source in sources:
        dest = source / "optimized_depthmap"
        raw = np.loadtxt(source / "stamped_Twc.txt")
        angles.save(dest, raw, angles.forward(raw))
        (dest / "optimization_timing.csv").write_text(
            "prefilter_backend,occlusion_prefilter_ms,optimization_core_ms,total_measured_ms\n"
            "depthmap,1.25,2,3.25\n")
        (dest / "occlusion_visible_indices.txt").write_text(
            "# sample and rows\n" + "".join(f"{i} 0 1 3\n" for i in range(len(raw))))
        (dest / "trajectory_pointcloud.csv").write_text("6,0,0\n0,2,2\n0,0,-9\n0,100,0\n")


class PatelTests(unittest.TestCase):
    def test_neighborhood_centroid_and_mask(self):
        with TemporaryDirectory() as tmp:
            run = Path(tmp)
            mapping(run)
            scene = patel.load_scene(run)
            np.testing.assert_array_equal(scene.centers[:, 0], [-1, 9, 1])
            xyz = np.zeros((4, 3))
            xyz[2, 0] = .25
            initial = np.zeros((4, 2))
            mask = np.tile([True, True, False, True], (4, 1))
            cmd, records, _ = patel.point(scene, xyz, initial, 2, mask)
            self.assertEqual(records[1]["image_ids"], "2 8")
            self.assertEqual(records[2]["nearest_image"], 8)
            self.assertEqual((records[1]["unique"], records[1]["retained"]), (3, 2))
            # One vote for 913, one for 41. 16 is occluded, 22 is outside the neighborhood.
            rays = np.array([[3., 1., 1.], [2.75, 1., 1.]])
            np.testing.assert_allclose(angles.rotations(cmd)[1:3, :, 2],
                                       rays / np.linalg.norm(rays, axis=1)[:, None])
            np.testing.assert_array_equal(cmd[[0, -1]], initial[[0, -1]])
            _, nearest, _ = patel.point(scene, xyz, initial, 1, mask)
            self.assertEqual(nearest[2]["retained"], 1)
            _, native, _ = patel.point(scene, xyz, initial, 2)
            self.assertEqual(native[1]["retained"], 3)
            path = run / "pivot_landmarks/points3D.txt"
            path.write_text(path.read_text().replace("8 0", "8 1"))
            with self.assertRaisesRegex(ValueError, "association"):
                patel.load_scene(run)

    def test_holds_poles_and_distance(self):
        scene = patel.Scene(np.array([9]), np.zeros((1, 3)), [{0, 1, 2, 3}],
                            np.array([[0., 3, 0], [0, -3, 0], [0, 0, 1], [0, 0, 1e-7]]), 30.)
        mask = np.array([[0,0,0,0], [1,0,0,0], [0,0,0,1], [1,1,0,0], [0,0,1,0], [0,0,0,0]], bool)
        cmd, records, _ = patel.point(scene, np.zeros((6, 3)), np.zeros((6, 2)), 5, mask)
        self.assertEqual([r["action"] for r in records],
                         ["fixed_endpoint", "centroid", "hold_empty", "hold_coincident",
                          "pitch_clipped", "fixed_endpoint"])
        np.testing.assert_allclose(cmd[1:-1, 0], np.pi / 2)
        np.testing.assert_allclose(cmd[:, 1], [0, 0, 0, 0, patel.PITCH_LIMIT, 0])

    def test_bad_mask_fails_closed(self):
        with TemporaryDirectory() as tmp:
            pivot = Path(tmp)
            (pivot / "optimization_timing.csv").write_text(
                "prefilter_backend,occlusion_prefilter_ms\ndepthmap,1\n")
            (pivot / "trajectory_pointcloud.csv").write_text("0,1,2\n")
            for bad in ("0\n", "0\n0\n", "0 1\n1\n", "0 -1\n1\n", "0 0 0\n1\n"):
                (pivot / "occlusion_visible_indices.txt").write_text(bad)
                with self.assertRaises(ValueError):
                    patel.read_mask(pivot, [[0, 1, 2]], 2)
            (pivot / "occlusion_visible_indices.txt").write_text("0\n1 0\n")
            mask, _ = patel.read_mask(pivot, [[0, 1, 2]], 2)
            np.testing.assert_array_equal(mask, [[False], [True]])
            with self.assertRaises(AssertionError):
                patel.read_mask(pivot, [[0, 2, 1]], 2)

    def test_selector(self):
        cfg = selection("patel_centroid", "--features", "sift", "superpoint")
        self.assertEqual(cfg["baselines"], ["patel_centroid_occ"])
        self.assertEqual(cfg["coverage"]["patel_batches"], 36)
        self.assertEqual(len(set(ex.expected_jobs(cfg))), 72)
        self.assertEqual(cfg["patel"]["keyframes"], 5)
        for flags in (("--visibility", "none"), ("--patel-keyframes", "0"), ("--pivot", "native")):
            with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                selection("patel_centroid_occ", *flags)

    def test_synthetic_queue_and_report(self):
        with TemporaryDirectory() as tmp:
            matrix = Path(tmp) / "matrix"
            mapping(matrix / "superpoint_r1_a30")
            (matrix / "reference.h5").touch()
            raw = np.zeros((100, 17))
            raw[:, 0] = np.arange(100) / 10
            raw[:, 4] = raw[:, 0] / 100
            angles.save(matrix / "sift_r1_a30/traj_opt" / ex.route_path("mid"), raw, angles.forward(raw))
            root = Path(tmp) / "output"
            argv = ["experiment.py", str(root), "--matrix", str(matrix), "--features", "superpoint",
                    "--routes", "mid", "--datasets", "r1_a30", "--pivot", "yaw-pitch",
                    "--baselines", *ex.PATEL, "--patel-keyframes", "2"]
            with patch.object(sys, "argv", argv), patch("run.pivot", fake_pivot):
                args = ex.parse_args()
                config = ex.describe(args)
                queue = ex.plan(args, config)
            self.assertEqual(queue, ex.expected_jobs(config))
            (root / "jobs.json").write_text(json.dumps(queue))
            pivot, occ, native = jobs(root)
            check_plan(occ)
            check_plan(native)
            for folder in (pivot, occ, native):
                (folder / "pose_errors.txt").write_text("00000.png nan nan\n" + "".join(
                    f"{i:05d}.png 0.02 0.5\n" for i in range(1, 100)))
            with patch.object(sys, "argv", ["compare", str(root), "--output", str(root / "report")]):
                report.main()
            with (root / "report/metrics.csv").open() as stream:
                _, row, control = csv.DictReader(stream)
            self.assertEqual((row["registered"], row["failed"]), ("99", "1"))
            self.assertEqual(float(row["max_separation_m"]), 0)
            self.assertGreater(float(row["retrieval_ms"]), 0)
            self.assertGreaterEqual(float(row["optimization_ms"]),
                                    float(row["retrieval_ms"]) + float(row["submap_filter_ms"]))
            self.assertAlmostEqual(float(row["total_ms"]), 1.25 + float(row["optimization_ms"]))
            self.assertEqual(float(control["prefilter_ms"]), 0)


if __name__ == "__main__":
    unittest.main()
