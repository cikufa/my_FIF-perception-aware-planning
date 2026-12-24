"""Offline tests use the committed experiment, independent of the renderer and ROS."""

from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
from zipfile import ZipFile

import numpy as np
import pandas as pd
from PIL import Image

import data as d
import overhead


class ViewerTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name) / "no-live-data"
        patches = [patch.object(d, "ROOT", root), patch.dict("os.environ", {"PIVOT_EXTRA_RUNS": ""})]
        for p in patches:
            p.start()
            self.addCleanup(p.stop)
        self.views = d.discover(d.has_recovery())

    def test_overhead_scale_and_orientation(self):
        with Image.open(d.HERE / "warehouse.webp") as layer:
            self.assertEqual(layer.size, (overhead.WIDTH * overhead.PPM, overhead.HEIGHT * overhead.PPM))
        rays = overhead.rays()
        np.testing.assert_allclose(np.linalg.norm(rays, axis=0), 1.)
        self.assertGreater(rays[0, 240, 639], 0)
        self.assertGreater(rays[1, 0, 320], 0)
        self.assertLess(rays[2, 240, 320], -.999)
        for view in self.views:
            poses = d.trace(view)
            x, y = poses[:, 4], poses[:, 8]
            self.assertTrue(((overhead.LEFT <= x) & (x < overhead.LEFT + overhead.WIDTH)).all())
            self.assertTrue(((overhead.TOP - overhead.HEIGHT < y) & (y <= overhead.TOP)).all())

    def test_inspector_uses_saved_centers_and_optical_axes(self):
        for method in ("optimized_depthmap", "actloc", "fif_gp_det"):
            view = next(v for v in self.views if v.method == method)
            record = d.view_data(view, (5., 10.))
            self.assertIn(view.key, record["plan_source"])
            source = d.trace(view)[:, 1:].reshape(-1, 4, 4)
            np.testing.assert_allclose(record["pose"], source[:, :3], rtol=0, atol=1e-6)

    def test_strict_success_and_misses(self):
        values = np.array([[0.1, 0.1], [0.1, 1.0], [0.2, 0.3], [np.nan, np.nan], [0.09, 0.99]])
        self.assertEqual(
            list(d.outcomes(values, (0.1, 1.0))), ["Outside", "Outside", "Outside", "Miss", "Pass"]
        )
        self.assertEqual(list(d.sample_indices(100, 5)), [0, 24, 49, 74, 99])
        self.assertEqual(list(d.sample_indices(100, 1)), [0])
        self.assertEqual(list(d.sample_indices(100, 0)), [])

    def test_empty_marker_is_not_a_completed_batch(self):
        folder = d.ROOT / "experiment"
        folder.mkdir(parents=True)
        view = d.View("sift", "r1_a30", "warehouse_mid", "actloc", folder)
        (folder / "checked.json").touch()
        (folder / "pose_errors.txt").write_text("00000.png nan nan\n")
        self.assertFalse(view.ready)
        (folder / "checked.json").write_text('{"total": 1}')
        self.assertTrue(view.ready)
        (folder / "pose_errors.txt").write_bytes(b"")
        self.assertFalse(view.ready)

    def test_all_reported_rates_match(self):
        for version in [False, True] if d.has_recovery() else [False]:
            views = {v.key: v for v in d.discover(version)}
            self.assertEqual(len([v for v in views.values() if v.source == "Matrix"]), 112)
            for name in ("metrics.csv", "fif_metrics.csv"):
                file = d.result_dir(version) / name
                if not file.exists():
                    continue
                for _, row in pd.read_csv(file).iterrows():
                    v = views[f"{row.features}_{row.dataset}-{row.route}-{row.method}"]
                    self.assertTrue(v.ready)
                    idx, e = d.query_data(v)
                    self.assertEqual(len(idx), row.total)
                    self.assertEqual(np.isfinite(e).all(axis=1).sum(), row.registered)
                    for limit in d.THRESHOLDS.values():
                        ok = d.outcomes(e, limit) == "Pass"
                        column = "success_%gm_%gdeg" % limit
                        if column in row.index:
                            self.assertAlmostEqual(ok.mean(), row[column])
                        else:
                            expected = (e[:, 0] < limit[0]) & (e[:, 1] < limit[1])
                            np.testing.assert_array_equal(ok, expected)
                    est = d.estimates(v, 100, idx)
                    truth = d.trace(v)[:, [4, 8, 12]]
                    np.testing.assert_allclose(np.linalg.norm(est - truth, axis=1), e[:, 0], atol=1e-5)

    def test_paper_metrics_include_finite_outliers(self):
        errors = np.array([[0.2, 2.], [2., 3.], [0.3, 12.],
                           [1., 10.], [np.nan, np.nan]])
        metrics = d.paper_metrics(errors)
        self.assertEqual(metrics["registration_failure_rate"], .2)
        self.assertEqual(metrics["translation_overflow_rate"], .2)
        self.assertEqual(metrics["rotation_overflow_rate"], .2)
        self.assertAlmostEqual(metrics["mean_m"], .875)
        self.assertAlmostEqual(metrics["mean_deg"], 6.75)
        self.assertEqual(list(d.outcomes(errors, d.PAPER_LIMIT)),
                         ["Pass", "Outside", "Outside", "Outside", "Miss"])
        self.assertEqual(next(iter(d.THRESHOLDS.values())), d.PAPER_LIMIT)

    def test_paired_mid(self):
        a, b = self.views[0], self.views[2]
        self.assertEqual((a.method, b.method), ("optimized_depthmap", "actloc"))
        limit = (5.0, 10.0)
        pair = d.paired_samples(a, b, limit)
        self.assertEqual(len(pair), 100)
        self.assertLess(pair.separation_m.max(), 1e-5)
        self.assertEqual(sum(pair.outcome == "A only"), 28)
        raw = d.view_data(b, limit)
        self.assertEqual(len(raw["frames"]), 100 if b.preview else 0)
        self.assertEqual(np.shape(raw["grid"]), (100, 6, 18))
        self.assertEqual(np.shape(raw["support"]), (100, 3))
        self.assertEqual(len(d.map_points(a)), 5924)
        if d.has_recovery():
            fif = next(v for v in self.views if v.method == "fif_gp_det")
            comparison = d.paired_samples(a, fif, limit)
            self.assertEqual(len(comparison), 100)
            self.assertAlmostEqual(comparison.separation_m.max(), 3.44, places=2)
            self.assertTrue(comparison.original_uniform_b.any())

    def test_streamlit_pages(self):
        from streamlit.testing.v1 import AppTest

        with patch.dict("os.environ", {"PIVOT_MATRIX": str(d.ROOT)}):
            app = AppTest.from_file(str(d.HERE / "app.py"), default_timeout=45).run()
            self.assertFalse(app.exception)
            def choose(label, value):
                next(box for box in app.selectbox if box.label == label).set_value(value).run()

            choose("Feature pipeline", "both")
            self.assertFalse(app.exception)
            for name in app.radio[0].options:
                app.radio[0].set_value(name).run()
                self.assertFalse(app.exception, name)
            app.radio[0].set_value("Frame inspector").run()
            choose("Trajectory", "warehouse_side")
            choose("Map", "r2_a20")
            self.assertFalse(app.exception)

    def test_switch_runs_with_identical_batch_names(self):
        from streamlit.testing.v1 import AppTest

        with tempfile.TemporaryDirectory() as tmp:
            base = Path(tmp)
            for name in ("first", "second"):
                root = base / "runs" / name
                batch = root / "sift_r1_a30/traj_opt_xyz/warehouse_mid/warehouse_mid_none/pc_trace"
                batch.mkdir(parents=True)
                (batch / "stamped_Twc.txt").write_text("test")
                (root / "experiment.json").write_text('{"baselines":["pc_trace"]}')
                (root / "report").mkdir()
                (root / "report/metrics.csv").write_text("method,run\npc_trace," + name + "\n")
            with patch.object(d, "REPO", base / "checkout"):
                app = AppTest.from_file(str(d.HERE / "app.py"), default_timeout=45).run()
                for name in ("first", "second"):
                    app.sidebar.selectbox[0].select("runs / " + name).run()
                    self.assertFalse(app.exception)
                    self.assertEqual(app.dataframe[0].value["run"].iloc[0], name)
                    self.assertIn("pc_trace", app.selectbox[1].options[0])

    def test_preview_coverage_and_versions(self):
        if not d.has_recovery():
            self.skipTest("No recovery archive available")
        originals = {v.key: v for v in d.discover(False)}
        for route in d.ROUTES:
            views = [v for v in self.views if v.route == route]
            with ZipFile(views[0].preview_file) as bundle:
                self.assertIsNone(bundle.testzip())
                keys = set(bundle.namelist())
                for v in views:
                    prefix = v.key.replace("superpoint_", "sift_", 1) if v.source == "GP-D" else v.key
                    self.assertTrue(all(f"{prefix}/{i:05d}.webp" in keys for i in range(100)))
                    bad = d.uniform_samples(v)
                    if not bad:
                        continue
                    i = bad[0]
                    for source in [v, originals[v.key]]:
                        url = d.register_previews(source, [i])[i]
                        with Image.open(d.HERE / url.removeprefix("app/")) as preview:
                            self.assertEqual(preview.size, (320, 240))
                            # Compression can introduce one level of RGB noise on black.
                            low, high = preview.convert("L").getextrema()
                            self.assertEqual(high - low > 3, source.corrected)


if __name__ == "__main__":
    unittest.main()
