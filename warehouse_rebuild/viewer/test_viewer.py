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
                        self.assertAlmostEqual(ok.mean(), row["success_%gm_%gdeg" % limit])
                    est = d.estimates(v, 100, idx)
                    truth = d.trace(v)[:, [4, 8, 12]]
                    np.testing.assert_allclose(np.linalg.norm(est - truth, axis=1), e[:, 0], atol=1e-5)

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
            app.selectbox[2].set_value("both").run()
            self.assertFalse(app.exception)
            for name in app.radio[0].options:
                app.radio[0].set_value(name).run()
                self.assertFalse(app.exception, name)
            app.radio[0].set_value("Frame inspector").run()
            app.selectbox[0].set_value("warehouse_side").run()
            app.selectbox[1].set_value("r2_a20").run()
            self.assertFalse(app.exception)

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
