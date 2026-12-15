"""Offline contract tests with the pinned hloc checkout in PYTHONPATH."""
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np
import torch
from hloc.matchers.nearest_neighbor import NearestNeighbor

from jobs import HERE, jobs, key
from localize import mapped_matches
from maps import mutual


class MatrixTests(unittest.TestCase):
    def test_schedule(self):
        tasks = list(jobs(HERE))
        self.assertEqual(len(set(map(key, tasks))), 112)
        self.assertEqual(len(set(p.parent for p in tasks)), 28)

    def test_pointing_schedule(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "pointing.json").write_text('{"routes": ["mid"]}')
            tasks = list(jobs(root))
            self.assertEqual(len(set(map(key, tasks))), 20)
            self.assertEqual(sum(p.name == "fif_pointing" for p in tasks), 4)
            self.assertEqual({p.parents[1].name for p in tasks}, {"warehouse_mid"})

    def test_nn_parity(self):
        gen = torch.Generator().manual_seed(41)
        hloc = NearestNeighbor({"distance_threshold": .7, "do_mutual_check": True})
        for n, m in [(0, 8), (5, 0), (21, 16), (2, 15), (113, 139)]:
            a, b = [torch.nn.functional.normalize(torch.randn(256, k, generator=gen), dim=0)
                    for k in [n, m]]
            count = min(n, m) // 2
            b[:, :count] = a[:, :count]
            pred = hloc({"descriptors0": a[None], "descriptors1": b[None]})["matches0"][0]
            expected = [(i, int(v)) for i, v in enumerate(pred) if v >= 0]
            self.assertEqual(list(map(tuple, mutual(a, b))), expected)
            subset = torch.arange(0, m, 2)
            hits = mapped_matches(a, b, subset)
            self.assertEqual(sorted(map(tuple, hits)), [(i, j) for i, j in expected if j % 2 == 0])

    def test_unmapped_neighbor_competes(self):
        a = torch.tensor([[1.], [0.]])
        b = torch.tensor([[.8, 1.], [.6, 0.]])
        self.assertEqual(len(mapped_matches(a, b, torch.tensor([0]))), 0)

    def test_scoring_with_misses(self):
        from jobs import compare
        errors = np.array([[np.nan, np.nan], [0.02, 0.7], [10, 30], [0.1, 0.99]])
        self.assertEqual(compare.metrics(errors)["success_0.1m_1deg"], .25)
        self.assertEqual(compare.metrics(errors)["success_5m_10deg"], .5)


if __name__ == "__main__":
    unittest.main()
