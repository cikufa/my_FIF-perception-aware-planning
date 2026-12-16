"""Fit two quintic splines using only angular gradients of a native warehouse FIF objective."""
import json
import subprocess
import sys
from time import perf_counter

import numpy as np
from scipy.interpolate import make_interp_spline
from scipy.optimize import minimize

from angles import REPO, extract, save

sys.path.insert(0, str(REPO / "warehouse_rebuild"))
from fif_variants import layer_path


class Field:
    def __init__(self, dataset, env, objective="gp_det"):
        self.objective = objective
        data = REPO / "act_map_exp/exp_data"
        self.layer = layer_path(data, dataset, objective)
        if not self.layer.is_file():
            raise FileNotFoundError(self.layer)
        self.process = subprocess.Popen(
            [REPO / ".actloc/bin/fif_field", REPO / "act_map/params/fov_approximator_gp/fov45_fs70_lm1000_k15",
             self.layer, objective, data], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, env=env)
        try:
            self.threshold = float(self.process.stdout.readline())
            if not np.isfinite(self.threshold) or self.threshold <= 0:
                raise ValueError("Invalid threshold for " + objective)
        except ValueError:
            self.close()
            raise

    def close(self):
        self.process.stdin.close()
        self.process.stdout.close()
        if self.process.wait():
            raise RuntimeError(f"{self.objective} field worker failed. Rebuild pointing/build.sh")

    def query(self, xyz, angles):
        stream = self.process.stdin
        stream.write(f"{len(xyz)}\n")
        np.savetxt(stream, np.c_[xyz, angles], fmt="%.17g")
        stream.flush()
        data = np.array([list(map(float, self.process.stdout.readline().split())) for _ in xyz])
        if data.shape != (len(xyz), 4) or not np.isfinite(data).all() or not data[:, 0].any():
            raise ValueError(f"Invalid {self.objective} response or no field coverage")
        return data


def plan(field, raw, folder):
    start = perf_counter()
    t = raw[:, 0]
    xyz = raw[:, [4, 8, 12]]
    initial = extract(raw)
    # Cardinal quintic basis gives exact forward initialization at every sample.
    # Four Gauss points integrate squared cubic acceleration exactly.
    basis = make_interp_spline(t, np.eye(len(t)), k=5)
    nodes, weights = np.polynomial.legendre.leggauss(4)
    half = np.diff(t) / 2
    times = t[:-1, None] + half[:, None] * (1 + nodes)
    acc = basis(times.ravel(), nu=2)
    curvature = acc.T @ ((half[:, None] * weights).reshape(-1, 1) * acc)
    # Precondition the interior degrees of freedom without moving the endpoints.
    transform = np.linalg.inv(np.linalg.cholesky(curvature[1:-1, 1:-1] + np.eye(len(t)-2)).T)
    lengths = np.linalg.norm(np.diff(xyz, axis=0), axis=1)
    ds = (np.r_[0., lengths] + np.r_[lengths, 0.]) / 2

    def unpack(params):
        angles = initial.copy()
        angles[1:-1] += transform @ params.reshape(-1, 2)
        return angles

    def objective(params):
        angles = unpack(params)
        response = field.query(xyz, angles)
        # Warehouse YawDynamic, PitchDynamic, and Info all have weight 2.
        cost = 2 * (np.sum(angles * (curvature @ angles)) + ds @ response[:, 1])
        gradient = 4 * curvature @ angles + 2 * ds[:, None] * response[:, 2:]
        return cost, (transform.T @ gradient[1:-1]).ravel()

    zero = np.zeros(2*(len(t)-2))
    initial_cost = objective(zero)[0]
    result = minimize(objective, zero, jac=True, method="L-BFGS-B",
                      options=dict(maxiter=100, ftol=1e-6))
    angles = unpack(result.x)
    cost = objective(result.x)[0]
    if not np.isfinite(cost) or cost > initial_cost + 1e-7:
        raise RuntimeError(f"Invalid FIF cost {initial_cost} -> {cost}")
    valid = field.query(xyz, angles)[:, 0].astype(bool)
    stats = dict(initial_cost=initial_cost, final_cost=cost, iterations=result.nit,
                 converged=bool(result.success), message=str(result.message),
                 missing_samples=np.flatnonzero(~valid).tolist(), threshold=field.threshold,
                 pointing_s=perf_counter()-start)
    stats.update(objective=field.objective, layer=str(field.layer))
    save(folder, raw, angles)
    spline = make_interp_spline(t, angles, k=5)
    np.savez(folder / "polynomial.npz", knots=spline.t, coefficients=spline.c, degree=spline.k)
    (folder / "fif.json").write_text(json.dumps(stats, indent=2) + "\n")
    print(folder, stats, flush=True)
