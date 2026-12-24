"""Warehouse FIF catalogue. Unprefixed pc_trace/pc_logdet are separate planners."""

# Native planner service suffix, also used to locate the matching SIFT layer.
NODES = {
    "gp_det": "gp_info", "gp_trace": "gp_trace",
    "quad_det": "quadratic_info", "quad_trace": "quadratic_trace",
    "pc_det": "gp_info", "pc_trace": "gp_info",
}
MODES = {
    "fif_joint": {f"fif_{obj}": obj for obj in NODES},
    "fif_pitch": {f"fif_{obj}_pitch": obj for obj in NODES},
    # Preserve the GP-D folder name in the original pointing archive.
    "fif_decoupled": {("fif_pointing" if obj == "gp_det" else f"fif_{obj}_pointing"): obj
                      for obj in NODES},
}
PINS = {
    "fif_joint": "3cb32d75bb7091a5e1effa165573a04fe39c2a26",
    "fif_pitch": "1c77fe36b8088e0e370e65ac11e0341d4b0b8543",
    "fif_decoupled": "0c317cf1f286bc1481fead36bc9e73df27e3e986",
}
MODE = {name: mode for mode, variants in MODES.items() for name in variants}
OBJECTIVE = {name: obj for variants in MODES.values() for name, obj in variants.items()}
JOINT = (*MODES["fif_joint"], *MODES["fif_pitch"], "no_info")
BASELINES = (*MODE, "actloc", "pc_trace", "pc_logdet")
# Keep the historical "all" queue stable. Patel and ActLoc Single are opt-in.
PATEL = ("patel_centroid_occ", "patel_centroid_native")
GROUPS = {**{mode: tuple(variants) for mode, variants in MODES.items()},
          "fif_decoupled_yaw_pitch": tuple(MODES["fif_decoupled"]),
          "fif": tuple(MODE), "all": BASELINES,
          "all-supported": (*BASELINES, "actloc_single", *PATEL, "no_info"), "fif_gp_det_pointing": ("fif_pointing",),
          "patel_centroid": ("patel_centroid_occ",)}


def expand(names):
    selected = [name for item in names for name in GROUPS.get(item, (item,))]
    if len(set(selected)) != len(selected):
        raise ValueError("Duplicate or overlapping baseline selections")
    return selected


def layer_path(data, dataset, objective):
    layer = NODES[objective].replace("quadratic", "quad")
    filename = "occ" if objective.startswith("pc_") else layer
    return data / "warehouse_FIF" / f"{layer}_{dataset}" / f"{filename}_layer.protobuf"
