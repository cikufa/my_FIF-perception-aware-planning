"""Run with .actloc/venv/bin/python warehouse_rebuild/actloc/test_baseline.py."""
import csv
import itertools
import json
import logging
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest

import numpy as np
from scipy.spatial.transform import Rotation
import torch

import compare
import cpu_attention
import plan


class ReleaseTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        repo = plan.ROOT / ".actloc/ActLoc"
        cls.checkpoint = plan.check_release(repo)
        sys.path.insert(0, str(repo))
        torch.set_num_threads(2)
        cls.backend = cpu_attention.import_cpu_model()
        logging.getLogger().setLevel(logging.ERROR)

    def test_attention_matches_explicit_softmax(self):
        generator = torch.Generator().manual_seed(42)
        for length in [3, 7]:
            q, k, v = [torch.randn(n, 8, 32, generator=generator) for n in [3, length, length]]
            weights = torch.einsum("ihd,jhd->hij", q, k) / np.sqrt(32)
            expected = torch.einsum("hij,jhd->ihd", weights.softmax(-1), v)
            torch.testing.assert_close(cpu_attention.attend(q, k, v), expected)
        with self.assertRaises(ValueError):
            cpu_attention.check_sequence(q, torch.tensor([0, 1, 3]))

    def test_released_helper_and_checkpoint(self):
        from utils.helpers import run_inference_for_one_waypoint
        from utils.read_write_model import Image

        device = torch.device("cpu")
        model = self.backend.load_model(str(self.checkpoint), device).float()
        points = np.array([[1, 1, 0], [2, 1, 2], [6, 2, 2]], dtype=np.float32)
        rgb = np.array([[10, 20, 30], [0, 255, 20], [255, 255, 255]], dtype=np.uint8)
        images = {1: Image(1, np.array([1, 0, 0, 0]), np.array([0., 0., 0.]), 1, "a", [], [])}
        centre = np.array([0.25, 0., 0.], dtype=np.float32)
        scene = points, rgb, images
        centres = np.stack([centre, [50, 20, 0]])
        maps, counts = plan.predict(centres, scene, model, self.backend, device, torch.float32, "hold")
        expected = run_inference_for_one_waypoint(centre, 0, *scene, model, device, False, False)
        np.testing.assert_allclose(maps[0], expected[1][0], rtol=1e-6)
        np.testing.assert_array_equal(counts, [2, 0])
        self.assertTrue(np.isnan(maps[1]).all())
        with self.assertRaisesRegex(ValueError, "sample 0"):
            plan.predict(centres[1:], scene, model, self.backend, device, torch.float32, "error")

    def test_all_cells_match_single_view_and_renderer(self):
        from actloc_core.processing import calculate_extrinsic_matrix
        from utils.read_write_model import qvec2rotmat

        cells = np.array(list(itertools.product(range(6), range(18))))
        centres = np.tile([-4., 16.3, 2.], (108, 1))
        twc, ue = plan.poses_for_cells(cells, centres)
        for pose, row, cell, centre in zip(twc, ue, cells, centres):
            tcw = calculate_extrinsic_matrix(centre, *((cell - [3, 9]) * 20))
            np.testing.assert_allclose(pose, np.linalg.inv(tcw), atol=1e-6)
            qt = compare.ue_to_colmap_pose(row[:3], row[3:])
            np.testing.assert_allclose(tcw[:3, :3], qvec2rotmat(qt[:4]), atol=1e-6)
            np.testing.assert_allclose(tcw[:3, 3], qt[4:], atol=1e-6)

    def test_forward_seed(self):
        scores = np.zeros((3, 6, 18))
        scores[:, 3, 0] = .8
        scores[:, 3, 9] = .9
        seed = (3, 17)
        counts = np.array([0, 1, 1])
        np.testing.assert_array_equal(plan.select(scores, counts, .02, seed), [[3, 17], [3, 0], [3, 0]])
        np.testing.assert_array_equal(plan.select(scores, counts, 0., seed), [[3, 17], [3, 9], [3, 9]])
        np.testing.assert_array_equal(plan.select(scores, counts+1, .02, seed)[0], [3, 0])

    def test_yaw_wrap_and_hold(self):
        maps = np.zeros((3, 6, 18))
        maps[0, 3, 17] = 1.
        maps[1] = np.nan
        maps[2, 3, 0] = .8
        maps[2, 3, 9] = .9
        counts = np.array([2, 0, 3])
        np.testing.assert_array_equal(plan.select(maps, counts, .02), [[3, 17], [3, 17], [3, 0]])
        np.testing.assert_array_equal(plan.select(maps, counts, 0)[-1], [3, 9])
        np.testing.assert_array_equal(plan.select(maps[1:], counts[1:], .02), [[3, 9], [3, 9]])
        with self.assertRaises(ValueError):
            plan.select(maps[1:2], counts[1:2], .02)


class ComparisonTests(unittest.TestCase):
    def test_saved_pilots(self):
        """Recompute errors from the archived poses without UnrealCV or COLMAP."""
        root = Path(__file__).parent / "validation"
        for name, n in [("r1_a30_mid", 100), ("r2_a20_smoke", 5)]:
            folder = root / name
            info = json.loads((folder / "actloc.json").read_text())
            with (root / (name + "_pairs.csv")).open() as stream:
                pairs = list(csv.DictReader(stream))
            with (root / (name + "_summary.csv")).open() as stream:
                summaries = {r["method"].lower(): r for r in csv.DictReader(stream)
                             if r["trajectory"] == "warehouse_mid" and r["subset"] == "all"}
            samples = compare.query_indices(info["samples"], n)
            np.testing.assert_array_equal([int(r["sample"]) for r in pairs], samples)
            with np.load(folder / "locmaps.npz") as grids:
                empty = grids["counts"] == 0
                np.testing.assert_array_equal(np.flatnonzero(empty), info["fallback_indices"])
                np.testing.assert_array_equal(empty[samples], [int(r["fallback"]) for r in pairs])
                self.assertTrue(np.isnan(grids["scores"][empty]).all())
                self.assertTrue(np.isfinite(grids["scores"][~empty]).all())
            centres = []
            for method in ("pivot", "actloc"):
                trace = np.loadtxt(folder / (method + "_Twc.txt"))
                centres.append(trace[:, [0, 4, 8, 12]])
                gt = compare.rows(folder / (method + "_ground_truth_Tcw.txt"))
                estimates = {r[0]: list(map(float, r[1:])) for r in
                             compare.rows(folder / (method + "_registered_ue.txt"))}
                self.assertEqual(len(gt), n)
                errors = np.full((n, 2), np.nan)
                for i, row in enumerate(gt):
                    self.assertEqual(row[0], f"{i:05d}.png")
                    if row[0] not in estimates:
                        continue
                    pose = estimates.pop(row[0])
                    truth = np.asarray(row[1:], dtype=float)
                    rot = Rotation.from_quat(truth[[1, 2, 3, 0]]).inv()
                    xyz = -rot.apply(truth[4:])
                    ue = np.eye(4)
                    ue[:3, 3] = pose[:3]
                    ue[:3, :3] = compare.eulerToRotmatUE(pose[5], pose[3], pose[4])
                    estimate = compare.ueTwcToStandard(ue)
                    delta = rot.inv() * Rotation.from_matrix(estimate[:3, :3])
                    errors[i] = np.linalg.norm(xyz - estimate[:3, 3]), np.degrees(delta.magnitude())
                self.assertFalse(estimates)
                recorded = [[float(r[method + "_m"]), float(r[method + "_deg"])] for r in pairs]
                np.testing.assert_allclose(errors, recorded, atol=1e-7, rtol=0)
                for key, value in compare.metrics(errors).items():
                    self.assertAlmostEqual(value, float(summaries[method][key]), places=7)
            np.testing.assert_allclose(*centres, atol=1e-5, rtol=0)

    def test_registration_sampling(self):
        np.testing.assert_array_equal(compare.query_indices(100, 5), [0, 24, 49, 74, 99])
        np.testing.assert_array_equal(compare.query_indices(100, 1), [0])
        for limit in (0, 5, 100):
            np.testing.assert_array_equal(compare.query_indices(5, limit), np.arange(5))

    def test_paired_metrics_include_misses_and_finite_outliers(self):
        errors = np.array([[.02, .1], [.1, 1.], [6., 11.], [np.nan, np.nan]])
        m = compare.metrics(errors)
        self.assertEqual(m["failure_rate"], .25)
        self.assertEqual(m["success_0.1m_1deg"], .25)
        self.assertEqual(m["success_5m_10deg"], .5)
        self.assertEqual(m["over_1m_rate"], .25)
        self.assertAlmostEqual(m["mean_translation_m"], 2.04)
        self.assertAlmostEqual(m["success_mean_translation_m"], .06)
        missed = compare.metrics(errors[-1:])
        self.assertEqual(missed["mean_translation_m"], "")
        self.assertEqual(missed["success_5m_10deg"], 0)

    def test_rejects_moved_camera_and_swapped_rotation(self):
        with TemporaryDirectory() as path:
            source = Path(path)
            folder = source / "actloc"
            folder.mkdir()
            raw = np.r_[0., np.eye(4).ravel()][None, :]
            np.savetxt(source / "stamped_Twc.txt", raw)
            np.savetxt(folder / "stamped_Twc.txt", raw)
            np.savetxt(folder / "stamped_Twc_ue.txt", [[0, 0, 0, 0, 0, 0, 0]])
            with self.assertRaises(AssertionError):
                compare.check_poses(source, folder)
            ue = compare.ueTwcToStandard(np.eye(4))
            raw[0, 1:] = ue.ravel()
            np.savetxt(source / "stamped_Twc.txt", raw)
            np.savetxt(folder / "stamped_Twc.txt", raw)
            compare.check_poses(source, folder)
            raw[0, 4] = 2.
            np.savetxt(folder / "stamped_Twc.txt", raw)
            np.savetxt(folder / "stamped_Twc_ue.txt", [[0, 2, 0, 0, 0, 0, 0]])
            with self.assertRaises(AssertionError):
                compare.check_poses(source, folder)


if __name__ == "__main__":
    unittest.main()
