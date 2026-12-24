"""Configuration checks only. No planning, field reads, capture or localization."""
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import experiment as ex
from fif_variants import JOINT, expand
from jobs import jobs


def selection(*flags):
    with patch.object(sys, "argv", ["experiment.py", "preview", "--dry-run", "--pivot", "yaw-pitch",
                                    "--baselines", *flags]):
        return ex.describe(ex.parse_args())


class CatalogueTests(unittest.TestCase):
    def test_full_fif_queue(self):
        config = selection("fif")
        self.assertEqual(config["datasets"], ["r1_a30", "r2_a20"])
        self.assertEqual(config["coverage"], dict(fif_batches=324, pivot_batches=18,
                                                  total_batches=342, total_queries=34200))
        expected = {"gp_det", "gp_trace", "quad_det", "quad_trace", "pc_det", "pc_trace"}
        for mode in ("fif_joint", "fif_pitch", "fif_decoupled"):
            self.assertEqual(set(ex.MODES[mode].values()), expected)
            for name in ex.MODES[mode]:
                self.assertEqual(name in JOINT, mode != "fif_decoupled")
                self.assertEqual(config["fif"][name]["mode"], mode)
        for file in ("warehouse_all.yaml", "warehouse_all_xyz_only.yaml"):
            names = ex.read_yaml(ex.CATALOGUE / file)["all"]["base"].values()
            self.assertEqual(set(names), {"warehouse_" + r for r in config["routes"]})
        for item in config["fif"].values():
            for path in item["layers"].values():
                self.assertTrue(Path(path).is_file(), path)
        self.assertEqual(len(set(ex.expected_jobs(config))), 342)

    def test_groups_and_subsets(self):
        fixed = selection("fif_decoupled_yaw_pitch")
        self.assertEqual(fixed["baselines"], expand(["fif_decoupled"]))
        self.assertEqual(fixed["coverage"]["fif_batches"], 108)
        for item in fixed["fif"].values():
            self.assertEqual(item["translation"], "shared_xyz")
            self.assertEqual(item["optimized_angles"], ["yaw", "pitch"])
        with self.assertRaises(ValueError):
            expand(["fif_decoupled", "fif_decoupled_yaw_pitch"])
        self.assertEqual(selection("all")["coverage"]["total_batches"], 396)
        self.assertEqual(selection("fif", "--features", "sift", "superpoint")["coverage"]["total_batches"], 684)
        self.assertEqual(expand(["fif_gp_det_pointing"]), ["fif_pointing"])
        with self.assertRaises(ValueError):
            expand(["fif_joint", "fif_pc_trace"])
        config = selection("fif_quad_trace_pitch", "fif_pc_trace_pointing", "pc_trace",
                           "--routes", "bigU", "--datasets", "r2_a20", "--xyz", "custom")
        self.assertEqual(config["generate_xyz"], [])
        self.assertEqual(config["ros_nodes"], ["quadratic_trace"])
        self.assertEqual(config["coverage"]["total_batches"], 4)
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "experiment.json").write_text(json.dumps(config))
            queue = ex.expected_jobs(config)
            (root / "jobs.json").write_text(json.dumps(queue))
            self.assertEqual(list(jobs(root)), [root / entry for entry in queue])
            self.assertEqual(list(jobs(root, ("superpoint",))), [])

    def test_independent_localizer_selection(self):
        config = selection("all-supported", "--features", "sift", "superpoint",
                           "--planning-feature", "sift")
        self.assertEqual(config["planning_feature"], "sift")
        self.assertEqual(config["features"], ["sift", "superpoint"])
        self.assertEqual(set(config["baselines"]), set(ex.BASELINES) |
                         {"actloc_single", "no_info", *ex.PATEL})
        queue = ex.expected_jobs(config)
        self.assertEqual(len(queue), config["coverage"]["total_batches"])
        sift = {Path(path).relative_to(Path(path).parts[0]) for path in queue if path.startswith("sift_r1")}
        superpoint = {Path(path).relative_to(Path(path).parts[0]) for path in queue
                      if path.startswith("superpoint_r1")}
        self.assertEqual(sift, superpoint)
        only_sp = selection("pc_trace", "--features", "superpoint", "--planning-feature", "sift")
        self.assertEqual(only_sp["features"], ["superpoint"])
        self.assertEqual(only_sp["planning_feature"], "sift")
        self.assertTrue(all(path.startswith("superpoint_") for path in ex.expected_jobs(only_sp)))

    def test_fixed_plan_is_copied_to_each_frontend(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp) / "run"
            argv = ["experiment.py", str(root), "--pivot", "multistart", "--baselines", "pc_trace",
                    "--features", "sift", "superpoint", "--planning-feature", "superpoint",
                    "--datasets", "r1_a30", "--routes", "mid"]
            with patch.object(sys, "argv", argv):
                args = ex.parse_args()
            config = ex.describe(args)
            route = ex.route_path("mid")
            calls = []

            def stage(root, matrix, xyz, routes, datasets, features, **kwargs):
                for feature in features:
                    (root / (feature + "_r1_a30") / "traj_opt_xyz" / route).mkdir(parents=True)
                (root / "pointing.json").write_text("{}")
                return [route]

            def plan(source, method, args):
                calls.append((source.parents[2].name, method))
                folder = source / method
                folder.mkdir()
                (folder / "stamped_Twc.txt").write_text(method)
                return b"shared mask"

            with patch.dict(sys.modules, {"run": SimpleNamespace(stage=stage),
                                          "pc": SimpleNamespace(plan=SimpleNamespace(plan=plan))}), \
                    patch.object(ex, "prepare_xyz", return_value={}), patch.object(ex, "check_plan"):
                queue = ex.plan(args, config)
            self.assertEqual(queue, ex.expected_jobs(config))
            self.assertEqual(calls, [("superpoint_r1_a30", "pivot"), ("superpoint_r1_a30", "pc_trace")])
            for method in ("pivot", "pc_trace"):
                paths = [root / (feature + "_r1_a30") / "traj_opt_xyz" / route / method / "stamped_Twc.txt"
                         for feature in ("sift", "superpoint")]
                self.assertEqual(paths[0].read_bytes(), paths[1].read_bytes())

    def test_joint_yaml(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            for mode in ("fif_joint", "fif_pitch"):
                pitch = mode == "fif_pitch"
                names = ["warehouse_" + route for route in ex.ROUTES]
                directory = root / mode
                directory.mkdir()
                ex.joint_selection(directory, ex.CATALOGUE, names, list(ex.NODES), pitch, force_joint=True)
                data = ex.read_yaml(directory / "plan_variants.yaml")["all"]
                self.assertEqual(len(data["base"]), 9)
                self.assertEqual(len(data["var"]), 6)
                for path in data["base"]:
                    base = ex.read_yaml(Path(path))
                    self.assertEqual(base["total_time"], 10)
                    self.assertEqual(base["ceres_opt_type"], "JointYawPitch" if pitch else "Joint")
                    costs = {key for item in base["ceres_cost"] for key in item}
                    self.assertTrue({"Info", "YawDynamic"} <= costs)
                    self.assertEqual("PitchDynamic" in costs, pitch)
                    self.assertTrue(all(len(w) == 4 + int(pitch) for w in base["waypoints"]))
                for path in data["var"]:
                    var = ex.read_yaml(Path(path))
                    obj = Path(path).stem
                    self.assertEqual(var["type"], obj)
                    self.assertEqual(var["node"], "quad_traj_opt_" + ex.NODES[obj])
                    self.assertEqual(var["info_metric_type"], obj.split("_")[1])
                    self.assertEqual(var.get("calculate_info_from_pc", False), obj.startswith("pc_"))

    def test_translation_sources(self):
        with TemporaryDirectory() as tmp:
            config = selection("fif_decoupled", "--matrix", tmp, "--routes", "smallU", "bigU")
            self.assertEqual(config["generate_xyz"], ["smallU", "bigU"])
            self.assertEqual(config["ros_nodes"], ["gp_info"])
            for route in config["generate_xyz"]:
                path = ex.CATALOGUE / ("warehouse_" + route + "_xyz_only.yaml")
                params = ex.read_yaml(path)
                self.assertEqual(params["ceres_opt_type"], "Position")
                self.assertEqual(params["info_metric_type"], "none")
                self.assertEqual(params["total_time"], 10)


if __name__ == "__main__":
    unittest.main()
