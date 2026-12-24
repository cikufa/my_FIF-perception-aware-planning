"""Warehouse localization explorer. Start with run.sh."""

import base64
from html import escape
import json

import numpy as np
import pandas as pd
import plotly.graph_objects as go
import streamlit as st
import streamlit.components.v1 as components

import data as d
import overhead

st.set_page_config(
    page_title="PIVOT | Localization", page_icon="◈", layout="wide", initial_sidebar_state="expanded"
)
st.markdown(
    """<style>
[data-testid=stAppViewContainer]{background:#f4f7f9;color:#182d3d}
.stApp header{background:transparent;height:2rem}
[data-testid=stToolbar]{visibility:hidden}
[data-testid=stMainBlockContainer]{max-width:1760px;padding:1.65rem 2.1rem 2rem}
[data-testid=stSidebar]{background:#fff;border-right:1px solid #dce4e9;min-width:258px;max-width:282px}
[data-testid=stSidebarUserContent]{padding:.5rem 1.2rem}
[data-testid=stSidebar] [data-testid=stVerticalBlock]{gap:.75rem}
[data-testid=stMain] [data-testid=stVerticalBlock]{gap:.72rem}
[data-testid=stMetric]{background:white;border:1px solid #dce4e9;padding:12px 16px;border-radius:12px}
[data-testid=stMetricValue]{font-size:1.65rem}
h1,h2,h3{letter-spacing:-.03em;color:#172b3a}
h1{font-size:1.92rem!important;padding:0!important}
h2{font-size:1.28rem!important;margin:.4rem 0 0!important}h3{font-size:1.08rem!important}
.eyebrow{color:#15786f;font-size:.71rem;font-weight:700;letter-spacing:.13em;text-transform:uppercase}
.brand{font-size:1.38rem;font-weight:800;letter-spacing:.07em;display:flex;align-items:center;gap:9px;color:#11364a;margin-bottom:6px}
.brand svg{background:#086d65;border-radius:10px;padding:6px}
.mini{font-size:.8rem;color:#607586;line-height:1.5}
.head{display:flex;justify-content:space-between;align-items:center;border-bottom:1px solid #dbe3e9;padding-bottom:14px;gap:20px}
.stat{background:#e4efef;color:#0c625f;border:1px solid #cae2e0;border-radius:7px;padding:7px 11px;font-size:.79rem;font-weight:600;white-space:nowrap}
div[role=radiogroup]{padding:3px 0;gap:1rem}
[data-testid=stPlotlyChart]{background:white;border:1px solid #dce4e9;border-radius:12px;overflow:hidden}
[data-testid=stCaptionContainer] p,[data-testid=stCaptionContainer]{font-size:.81rem;color:#50687c!important}
[data-testid=stSidebar] label p{font-weight:600}
@media(max-width:850px){[data-testid=stMainBlockContainer]{padding:3.1rem 1rem 1rem}.stat{display:none}}
</style>""",
    unsafe_allow_html=True,
)

def saved_runs():
    """Keep acquisitions separate, including incomplete runs without a report."""
    runs = {}
    if d.ROOT.exists():
        runs[d.ROOT.name] = d.ROOT
    archive = d.REPO / "act_map_exp/trace_actloc"
    for parent in (d.REPO.parent / "runs", archive):
        if not parent.is_dir():
            continue
        for root in sorted(parent.iterdir(), reverse=True):
            if root in runs.values() or not root.is_dir():
                continue
            if any((root / f).is_file() for f in (
                    "experiment.json", "pointing.json", "jobs.json", "trajopt_pipeline.yaml",
                    "query_summary.csv", "report/planning.csv", "validation_summary.json")):
                runs[parent.name + " / " + root.name] = root
            if (root / "recovery/report").is_dir():
                runs[root.name + " · recaptured"] = root / "recovery"
    if (d.ROOT / "recovery/report").is_dir():
        runs[d.ROOT.name + " · recaptured"] = d.ROOT / "recovery"
    return runs


def saved_details(root):
    st.header(root.name if root.name != "recovery" else root.parent.name + " · recaptured")
    st.caption(str(root))
    manifest = root / "experiment.json"
    if d.nonempty(manifest):
        try:
            config = json.loads(manifest.read_text())
            st.write("PIVOT · " + config.get("pivot_mode", config.get("pivot", "unspecified"))
                     + "  /  " + ", ".join(config.get("baselines", [])))
            st.caption("Planning map · {}   /   Localization · {}   /   Routes · {}".format(
                config.get("planning_feature", "unspecified"), ", ".join(config.get("features", [])),
                ", ".join(config.get("routes", []))))
        except (ValueError, OSError):
            st.warning("The experiment manifest is incomplete.")
    st.caption("Saved files only. Missing scores can mean a partial run. Check the capture version before comparing.")
    reports = [root / f for f in ("report/metrics.csv", "report/queries.csv", "report/planning.csv",
                                    "query_summary.csv", "actloc_summary.csv")]
    for folder in (root / "report", root / "report/interim"):
        reports.extend(sorted(folder.glob("*.csv")))
    reports = [p for p in dict.fromkeys(reports) if d.nonempty(p)]
    if reports:
        path = st.selectbox("Report", reports, key=f"reports:{root}",
                            format_func=lambda p: str(p.relative_to(root)))
        try:
            frame = pd.read_csv(path)
            st.dataframe(frame, hide_index=True, use_container_width=True)
            st.download_button("Download " + path.name, path.read_bytes(), file_name=path.name)
        except (ValueError, OSError) as error:
            st.warning(str(error))
    else:
        st.info("No summary table saved for this run.")
    query_path = root / "report/queries.csv"
    if d.nonempty(query_path):
        query_table = pd.read_csv(query_path)
        group_columns = ["features", "dataset", "route", "method"]
        error_columns = ["translation_m", "rotation_deg"]
        if set(group_columns + error_columns).issubset(query_table.columns):
            rows = []
            for key, group in query_table.groupby(group_columns):
                e = group[error_columns].to_numpy(float)
                paper = d.paper_metrics(e)
                rows.append(dict(zip(group_columns, key), requested=len(e),
                                 **paper,
                                 joint_success_1m_10deg=(d.outcomes(e, d.PAPER_LIMIT) == "Pass").mean()))
            if rows:
                st.subheader("Paper metrics by route")
                paper_frame = pd.DataFrame(rows)
                st.caption("Rates use all reported queries in each completed batch. "
                           "Mean errors include every finite registered pose.")
                st.dataframe(paper_frame, hide_index=True, use_container_width=True,
                             column_config={name: st.column_config.NumberColumn(format="percent")
                                            for name in ("registration_failure_rate",
                                                         "translation_overflow_rate",
                                                         "rotation_overflow_rate",
                                                         "joint_success_1m_10deg")})
                download_data = paper_frame.to_csv(index=False).encode()
                st.download_button("Download paper metrics", download_data,
                                   file_name="paper_metrics.csv")
    folders = sorted({p.parent for pattern in (
        "*/traj_opt_xyz/warehouse_*/*_none/*/stamped_Twc.txt",
        "fif/*/traj_opt_xyz/warehouse_*/*_none/*/stamped_Twc.txt",
        "traj_opt/warehouse_*/*/stamped_Twc.txt", "traj_opt_xyz/warehouse_*/*/*/stamped_Twc.txt",
        "planned/*/*/stamped_Twc.txt",
    ) for p in root.glob(pattern)})
    scopes = [root, root / "report"]
    selected = root
    if folders:
        selected = st.selectbox("Batch", folders, key=f"batches:{root}", format_func=lambda p:
                                " / ".join(s for s in p.relative_to(root).parts
                                           if s != "traj_opt_xyz" and not s.endswith("_none")))
        scopes.extend([selected, selected.parents[3]] if len(selected.relative_to(root).parts) >= 5
                      else [selected])
    extensions = {".json", ".yaml", ".csv", ".txt"}
    files = {p for folder in scopes for p in folder.glob("*")
             if (p.suffix in extensions or p.name == "camera.env")
             and d.nonempty(p) and p.stat().st_size < 10_000_000}
    if files:
        ordered = sorted(files, key=lambda p: (p != manifest, p.name, str(p)))
        path = st.selectbox("Run settings, timing and batch files", ordered,
                            key=f"files:{selected}",
                            format_func=lambda p: str(p.relative_to(root)))
        try:
            if path.suffix == ".json":
                st.json(json.loads(path.read_text()), expanded=False)
            elif path.suffix == ".csv":
                st.dataframe(pd.read_csv(path), hide_index=True, use_container_width=True)
            else:
                st.code(path.read_text(), language="yaml" if path.suffix == ".yaml" else "text")
        except (ValueError, OSError) as error:
            st.warning(str(error))


runs = saved_runs()
interactive = "Frame inspector and comparisons"
default_details = d.nonempty(d.ROOT / "experiment.json")
choice = st.sidebar.selectbox("Saved results", [interactive, *runs], index=int(default_details))
if choice != interactive:
    saved_details(runs[choice])
    st.stop()

available = d.has_recovery()
corrected = False
if available:
    complete = not d.ROOT.exists() or d.nonempty(d.ROOT / "recovery/report/complete.json")
    # Place the capture selector after the other experiment controls.
    corrected = (
        st.session_state.get("capture_version", "Recaptured" if complete else "Original") == "Recaptured"
    )
views = d.discover(corrected)
if not views:
    st.error("No saved plans found. Set PIVOT_MATRIX to a prepared run.")
    st.stop()
main = [v for v in views if v.source == "Matrix"]
scored = [v for v in main if v.ready]
rendered = [v for v in main if v.frames.is_dir() or v.preview]

with st.sidebar:
    st.markdown(
        """<div class="brand"><svg viewBox="0 0 32 32" width="38" height="38" fill="none" stroke="white" stroke-width="2.25">
    <path d="M3 12V4h8M21 4h8v8M29 20v8h-8M11 28H3v-8"/><circle cx="16" cy="16" r="7"/><circle cx="16" cy="16" r="1.7" fill="white"/></svg>PIVOT</div>
    <div class="eyebrow">Warehouse localization</div>""",
        unsafe_allow_html=True,
    )
    st.divider()
    route = st.selectbox("Trajectory", d.ROUTES, format_func=lambda r: r[10:].title())
    dataset = st.selectbox(
        "Map",
        d.DATASETS,
        format_func=lambda ds: {"r1_a30": "R1 · 1 px / 30°", "r2_a20": "R2 · 2 px / 20°"}[ds],
    )
    front = st.selectbox(
        "Feature pipeline",
        ["superpoint", "sift", "both"],
        format_func=lambda k: {"superpoint": "SuperPoint", "sift": "SIFT", "both": "Compare both"}[k],
    )
    threshold = st.selectbox("Success threshold", list(d.THRESHOLDS))
    limit = d.THRESHOLDS[threshold]
    st.caption("Joint success requires both errors strictly below the selected limits. "
               "Paper overflow is measured separately above 1 m and 10°. All finite errors enter paper means.")
    if available:
        st.selectbox(
            "Capture version",
            ["Recaptured", "Original"],
            index=0 if complete else 1,
            key="capture_version",
        )
        st.caption(
            "Same poses, with uniform RGB frames captured again."
            if corrected
            else "Includes uniform RGB frames. These renderer failures count against success."
        )
    st.divider()
    st.markdown('<div class="eyebrow">Main experiment</div>', unsafe_allow_html=True)
    st.progress(len(scored) / max(1, len(main)), text=f"{len(scored)} / {len(main)} batches scored")
    st.caption(
        f"{len(rendered)} batches with frames on disk · 100 samples per route"
        if d.ROOT.exists()
        else "Archived results · 100 samples per route"
    )
    st.button("Refresh results", icon=":material/refresh:", use_container_width=True)
    with st.expander("Reading the data"):
        st.caption(
            "All five policies share camera centers and a forward initialization. PIVOT and FIF use continuous yaw and pitch. ActLoc selects from 108 directions."
            if d.POINTING else "PIVOT and ActLoc share the xyz path. FIF GP-D optimizes its own path. FIF views are available for the mid route on R1. Additional native FIF runs can be loaded at launch."
        )
        st.caption(
            "Outside limits means a returned pose reaches or exceeds at least one selected joint threshold. Miss means no pose was registered. Pending frames are never counted as failures."
        )

all_fronts = d.FRONTS if front == "both" else [front]
group = [v for v in views if v.route == route and v.dataset == dataset and v.front in all_fronts]
if not group:
    st.warning("No plans match the active filters.")
    st.stop()
front_label = {"sift": "SIFT", "superpoint": "SuperPoint", "both": "SIFT + SuperPoint"}[front]
st.markdown(
    f"""<div class="head"><div><div class="eyebrow">Warehouse &nbsp; / &nbsp; {dataset.split("_")[0].upper()} &nbsp; / &nbsp; {front_label}</div>
<h1>{route[10:].title()} trajectory</h1></div><div class="stat">{sum(v.ready for v in group)} of {len(group)} views scored &nbsp; · &nbsp; {threshold}</div></div>""",
    unsafe_allow_html=True,
)
page = st.radio(
    "View",
    ["Frame inspector", "Head-to-head", "Benchmarks", "3D trajectories", "Run status"],
    horizontal=True,
    label_visibility="collapsed",
)


def download(df, title, key):
    st.download_button(
        title,
        df.to_csv(index=False).encode("utf8"),
        key + ".csv",
        "text/csv",
        key=key,
        icon=":material/download:",
    )


def layout(fig, height=340):
    fig.update_layout(
        template="plotly_white",
        height=height,
        margin=dict(l=22, r=24, t=36, b=22),
        font=dict(family="Inter,Arial", size=12, color="#364b5c"),
        legend=dict(orientation="h", y=1.04, yanchor="bottom", x=0),
        hovermode="closest",
    )
    st.plotly_chart(fig, use_container_width=True, config={"displaylogo": False, "scrollZoom": False})


def frame_page():
    raw = [d.view_data(v, limit) for v in group]
    if any(v.preview for v in group):
        st.caption(
            "Showing 320 × 240 archive previews. All scores use the original 640 × 480 resolution."
        )
    if not any(v["frames"] for v in raw):
        st.info(
            "This archive includes pose data and scores. Set PIVOT_MATRIX to the run directory for full-resolution frames."
            if not d.ROOT.exists()
            else "Captures pending. Plans and available scores are shown."
        )
    payload = dict(
        views=raw,
        overhead=dict(
            image="data:image/webp;base64," + base64.b64encode((d.HERE / "warehouse.webp").read_bytes()).decode(),
            left=overhead.LEFT, top=overhead.TOP, width=overhead.WIDTH, height=overhead.HEIGHT,
        ),
        limit=limit,
        route=route,
        dataset=dataset,
        both=front == "both",
        points={
            f: d.clean(d.map_points(next(v for v in group if v.front == f)), 4)
            for f in all_fronts
            if any(v.front == f for v in group)
        },
    )
    content = (d.HERE / "inspector.html").read_text()
    content = content.replace(
        "__PAYLOAD__",
        json.dumps(payload, allow_nan=False, separators=(",", ":")).replace("<", r"\u003c"),
    )
    components.html(content, height=1340, scrolling=True)
    with st.expander("Frame measurements and CSV"):
        qs = []
        for v in group:
            if not v.ready:
                continue
            idx, e = d.query_data(v)
            bad = d.uniform_samples(v)
            qs.append(
                pd.DataFrame(
                    dict(
                        feature=v.front,
                        method=v.label,
                        sample=idx,
                        time_s=d.trace(v)[idx, 0],
                        original_uniform=np.isin(idx, bad) if bad is not None else None,
                        recaptured=np.isin(idx, bad) if v.corrected and bad is not None else False,
                        translation_m=e[:, 0],
                        rotation_deg=e[:, 1],
                        status=d.outcomes(e, limit),
                    )
                )
            )
        if qs:
            frame = pd.concat(qs, ignore_index=True)
            download(frame, "Download selected route", f"{route}_{dataset}_{front}")
            st.dataframe(frame, hide_index=True, use_container_width=True)


def compare_pair():
    st.subheader("Head-to-head comparison")
    st.caption("Use Compare both in the sidebar to compare feature pipelines on the selected map.")
    options = {f"{v.label} / {v.front}": v for v in group if v.ready}
    if len(options) < 2:
        st.info("Two completed views are needed on this route.")
        return
    left, right = st.columns(2)
    a = options[left.selectbox("Method A", list(options))]
    other = [k for k in options if options[k] != a]
    default = next((i for i, k in enumerate(other) if options[k].method == "actloc"), 0)
    b = options[right.selectbox("Method B", other, index=default)]
    left, middle, right = st.columns(3)
    together = left.checkbox("All shared routes", help="Pool completed routes on the selected map.")
    exclude_holds = middle.checkbox(
        "Exclude ActLoc holds", disabled=not any(v.method.startswith("actloc") for v in [a, b])
    )
    registered = right.checkbox(
        "Both registered only", help="This excludes misses from the denominator."
    )

    def routes_for(v):
        return {
            w.route: w
            for w in views
            if w.ready and (w.front, w.dataset, w.label) == (v.front, v.dataset, v.label)
        }

    first, second = routes_for(a), routes_for(b)
    routes = [r for r in d.ROUTES if r in first and r in second] if together else [route]
    pairs = pd.concat([d.paired_samples(first[r], second[r], limit) for r in routes], ignore_index=True)
    original = len(pairs)
    quality = pairs[["original_uniform_a", "original_uniform_b"]]
    if not quality.isna().any().any():
        affected = quality.any(axis=1)
        if affected.any():
            skip = st.checkbox(
                f"Exclude {affected.sum()} shared timestamps with a uniform image in either original capture"
            )
            if skip:
                pairs = pairs[~affected]
    if exclude_holds:
        pairs = pairs[~(pairs.held_a | pairs.held_b)]
    if registered:
        pairs = pairs[(pairs.status_a != "Miss") & (pairs.status_b != "Miss")]
    if pairs.empty:
        st.info("No common timestamps under these filters.")
        return
    gap = pairs.separation_m
    if max(gap) > 1e-5 or any(v.source != "Matrix" for v in (a, b)):
        st.warning(
            f"These runs follow independent paths. Centers differ by {gap.mean():.2f} m on average and up to {max(gap):.2f} m. Compare outcomes at the same time, with position and orientation both free to vary."
        )
    else:
        st.caption("The camera centers agree to within 0.01 mm at every included timestamp.")
    ca, cb, cc, cd = st.columns(4)
    rate_a, rate_b = (pairs.status_a == "Pass").mean(), (pairs.status_b == "Pass").mean()
    ca.metric("Shared samples", f"{len(pairs)} / {original}")
    cb.metric("A success", f"{rate_a:.1%}")
    cc.metric("B success", f"{rate_b:.1%}")
    cd.metric("A minus B", f"{100 * (rate_a - rate_b):+.1f} pp")
    st.caption(
        "Success uses both limits. The difference is in percentage points. Adjacent frames on a route are correlated."
    )
    categories = {"Both": "#5a778b", "A only": "#07847a", "B only": "#7856bf", "Neither": "#dda168"}
    buckets = pd.crosstab(pairs.route, pairs.outcome).reindex(
        index=routes, columns=categories, fill_value=0
    )
    fig = go.Figure()
    for name, color in categories.items():
        values = buckets[name]
        fig.add_trace(
            go.Bar(
                name=name,
                y=[r[10:].title() for r in routes],
                x=values,
                orientation="h",
                marker_color=color,
                text=[str(x) if x else "" for x in values],
                textposition="inside",
                hovertemplate="%{y} · %{x} queries<extra>" + name + "</extra>",
            )
        )
    fig.update_layout(barmode="stack", xaxis_title="Samples", yaxis_autorange="reversed")
    layout(fig, max(205, 110 + 50 * len(routes)))
    st.subheader("Error distributions")
    st.caption(
        "Each curve shows the fraction of included queries below one error limit. Misses never enter the numerator. The vertical line marks the sidebar limit."
    )
    for col, key, label, cutoff in zip(
        st.columns(2), ["translation_m", "rotation_deg"], ["Translation (m)", "Rotation (°)"], limit
    ):
        curve = go.Figure()
        for side, color in (("a", categories["A only"]), ("b", categories["B only"])):
            values = pairs[key + "_" + side].dropna().sort_values()
            if len(values):
                curve.add_trace(
                    go.Scatter(
                        name=side.upper(),
                        x=values.clip(lower=1e-6),
                        y=np.arange(1, len(values) + 1) / len(pairs),
                        mode="lines+markers",
                        marker_size=3,
                        line=dict(color=color, shape="hv", width=2.3),
                        hovertemplate="%{x:.4g} · %{y:.1%}<extra>" + side.upper() + "</extra>",
                    )
                )
        curve.add_vline(x=cutoff, line_color="#936528", line_dash="dash")
        curve.update_xaxes(type="log", title=label)
        curve.update_yaxes(tickformat=".0%", range=[0, 1.02])
        with col:
            layout(curve, 305)
    st.subheader("Shared timestamps")
    only = st.checkbox("Only where one method passes")
    shown = pairs[pairs.outcome.isin(["A only", "B only"])] if only else pairs
    st.dataframe(
        shown[
            [
                "route",
                "sample_a",
                "sample_b",
                "time_s",
                "outcome",
                "status_a",
                "status_b",
                "translation_m_a",
                "translation_m_b",
                "rotation_deg_a",
                "rotation_deg_b",
                "separation_m",
            ]
        ],
        hide_index=True,
        use_container_width=True,
    )
    download(shown, "Download comparison", "comparison_" + dataset)


def benchmark():
    st.subheader("Results by route")
    st.caption(
        "The highlight marks the route selected in the sidebar. Every cell uses its own requested sample count."
    )
    multiple = st.toggle("Include both maps", value=True)
    candidates = [v for v in views if v.front in all_fronts and (multiple or v.dataset == dataset)]
    ready = [v for v in candidates if v.ready]
    if not ready:
        st.info("No validated estimates in this selection.")
        return
    stats = pd.DataFrame([d.summary(v, limit) for v in ready])
    names = list(dict.fromkeys(v.label for v in candidates))
    methods = st.multiselect("Show methods", names, default=names)
    ready = [v for v in ready if v.label in methods]
    stats = stats[stats.method.isin(methods)]
    if stats.empty:
        st.info("Select a method with evaluated results.")
        return
    stats["series"] = (
        stats.front.map({"sift": "SIFT", "superpoint": "SP"})
        + " / "
        + stats["map"].str[:2].str.upper()
        + " / "
        + stats.method
    )
    metric = st.selectbox(
        "Heatmap metric",
        [
            "registration_failure_rate",
            "translation_overflow_rate",
            "rotation_overflow_rate",
            "mean_m",
            "mean_deg",
            "success",
            "missed",
            "original_uniform",
            "outside",
            "pass_m",
            "pass_deg",
            "median_m",
            "median_deg",
            "mean_step",
            "max_step",
        ],
        format_func=lambda x: {
            "registration_failure_rate": "Registration failure rate (paper Table I)",
            "translation_overflow_rate": "Finite translation > 1 m (paper Fig. 7)",
            "rotation_overflow_rate": "Finite rotation > 10° (paper Fig. 7)",
            "mean_m": "Mean registered translation (m)",
            "mean_deg": "Mean registered rotation (°)",
            "success": "Joint localization success rate",
            "missed": "Unregistered queries",
            "original_uniform": "Original uniform frames",
            "outside": "Poses outside limits",
            "pass_m": "Mean translation on successes (m)",
            "pass_deg": "Mean rotation on successes (°)",
            "median_m": "Median translation over estimates (m)",
            "median_deg": "Median rotation over estimates (°)",
            "mean_step": "Mean pointing step (°)",
            "max_step": "Maximum pointing step (°)",
        }[x],
    )
    is_rate = metric == "success" or metric.endswith("_rate")
    h = stats.pivot(index="series", columns="route", values=metric).reindex(columns=d.ROUTES)
    titles = [r[10:].title() for r in h.columns]
    heat = go.Figure(
        go.Heatmap(
            x=titles,
            y=h.index,
            z=h.values,
            zmin=0,
            zmax=1 if is_rate else None,
            colorscale=["#f2f6fa", "#9fdad0", "#137e78"]
            if metric == "success"
            else ["#f4f6fa", "#ffcc9b", "#be4557"],
            texttemplate="%{z:.1%}" if is_rate else "%{z:.3g}",
            xgap=4,
            ygap=4,
            showscale=False,
            hoverongaps=False,
            hovertemplate="%{y} · %{x}<br>%{z:.4g}<extra></extra>",
        )
    )
    heat.update_yaxes(autorange="reversed", automargin=True)
    heat.update_xaxes(side="top")
    i = d.ROUTES.index(route)
    heat.add_vrect(
        x0=i - 0.49, x1=i + 0.49, fillcolor="rgba(0,0,0,0)", line_color="#2e455a", line_width=1.4
    )
    layout(heat, max(235, 62 + 34 * len(h)))
    st.caption(
        "SP means SuperPoint. Both pipelines evaluate the same fixed-center FIF plan from the SIFT field."
        if d.POINTING else "SP means SuperPoint. Blank cells have no eligible measurements. FIF was planned on the SIFT field and has separate camera positions."
    )
    # Keep the seven-route pointing experiment visible when the user also selects FIF.
    primary = [m for m in methods if m in {d.NAMES[k] for k in d.PRIMARY}]
    if primary and len(primary) < len(methods):
        totals(stats, ready, primary, "Fixed camera centers", "fixed_centers")
    totals(stats, ready, methods, "Routes shared by all selected methods", "matched_totals")
    per_route(stats)


def totals(stats, ready, methods, title, file):
    st.subheader(title)
    st.caption(
        "The five pointing policies share the same camera centers. Totals use routes completed by all selected methods."
        if d.POINTING else "PIVOT and ActLoc share the same camera positions. These totals include every completed route shared by the selected pointing policies."
        if file == "fixed_centers"
        else "Each map and feature pipeline uses the intersection of completed routes. Including FIF limits this comparison to shared routes and allows the camera centers to differ."
    )
    aggregates = []
    for (f, ds), chunk in stats.groupby(["front", "map"]):
        shared = set.intersection(*(set(chunk[chunk.method == k].route) for k in methods))
        if not shared:
            continue
        for name in methods:
            matches = [
                v
                for v in ready
                if v.dataset == ds and v.front == f and v.route in shared and v.label == name
            ]
            e = np.vstack([d.query_data(v)[1] for v in matches])
            outcome = d.outcomes(e, limit)
            passed = e[outcome == "Pass"]
            paper = d.paper_metrics(e)
            aggregates.append(
                dict(
                    Features=f,
                    Map=ds,
                    Method=name,
                    Routes=len(shared),
                    Queries=len(e),
                    Pass=len(passed),
                    Outside=int((outcome == "Outside").sum()),
                    Miss=int((outcome == "Miss").sum()),
                    Success=round(100 * len(passed) / len(e), 2),
                    **{
                        "Registration failure (%)": 100 * paper["registration_failure_rate"],
                        "Translation > 1 m (%)": 100 * paper["translation_overflow_rate"],
                        "Rotation > 10° (%)": 100 * paper["rotation_overflow_rate"],
                        "Mean registered (m)": paper["mean_m"],
                        "Mean registered (°)": paper["mean_deg"],
                        "Mean pass (m)": np.mean(passed[:, 0]) if len(passed) else None,
                        "Mean pass (°)": np.mean(passed[:, 1]) if len(passed) else None,
                    },
                )
            )
    if aggregates:
        a = pd.DataFrame(aggregates)
        st.dataframe(
            a,
            hide_index=True,
            use_container_width=True,
            column_config={
                "Success": st.column_config.ProgressColumn(
                    "Success %", min_value=0, max_value=100, format="%.1f%%"
                )
            },
        )
        download(a, "Download " + title.lower(), file)
    else:
        st.info("No common completed routes. Remove methods without results to expand coverage.")


def per_route(stats):
    st.subheader("Per-route measurements")
    st.caption(
        "Paper metrics use all requests for failure and separate overflow rates, and all finite registered poses for error statistics. Joint success uses the selected strict thresholds. Pass means are conditional on joint success. Pointing steps are angles between successive optical axes."
    )
    st.dataframe(stats.drop(columns="series"), hide_index=True, use_container_width=True)
    download(stats.drop(columns="series"), "Download measurements", "measurements")


def paths():
    names = {f"{v.label} / {v.front}": v for v in group}
    chosen = st.multiselect(
        "Trajectories",
        list(names),
        default=[
            k for k, v in names.items() if v.method in ("optimized_depthmap", "actloc", "fif_gp_det", "fif_pointing")
        ],
    )
    selected = [names[k] for k in chosen]
    if not selected:
        st.info("Choose a trajectory.")
        return
    sample = st.slider("Camera sample", 0, max(len(d.trace(v)) for v in selected) - 1, 0)
    left, middle, right = st.columns(3)
    cloud = left.checkbox("Landmarks", True)
    estimates = middle.checkbox("Registered centers", True)
    outside = right.checkbox("Include distant estimates", False)
    fig = go.Figure()
    omitted = 0
    for f in dict.fromkeys(v.front for v in selected):
        if cloud:
            pts = d.map_points(next(v for v in selected if v.front == f))
            if len(pts):
                fig.add_trace(
                    go.Scatter3d(
                        x=pts[:, 0],
                        y=pts[:, 1],
                        z=pts[:, 2],
                        name=f + " landmarks",
                        mode="markers",
                        marker=dict(
                            size=1.8, color="#8699b1" if f == "sift" else "#7ba6a6", opacity=0.32
                        ),
                        hoverinfo="skip",
                    )
                )
    directions = {}
    if d.POINTING:
        common = d.ROOT / "sift_r1_a30/traj_opt" / route / (route + "_none")
        initial = np.loadtxt(common / "stamped_Twc.txt")[sample, 1:].reshape(4, 4)
        directions["Forward input"] = initial[:3, 2]
        ray = initial[:3, 3] + np.array([[0], [4]]) * initial[:3, 2]
        fig.add_trace(go.Scatter3d(
            x=ray[:, 0], y=ray[:, 1], z=ray[:, 2], mode="lines", name="Forward input",
            line=dict(width=6, color="#183347", dash="dash"),
        ))
    for label, v in zip(chosen, selected):
        path = d.trace(v)[:, 1:].reshape(-1, 4, 4)
        xyz = path[:, :3, 3]
        col = v.color
        fig.add_trace(
            go.Scatter3d(
                x=xyz[:, 0],
                y=xyz[:, 1],
                z=xyz[:, 2],
                mode="lines",
                name=label,
                line=dict(
                    width=5, color=col, dash="dash" if front == "both" and v.front == "sift" else "solid"
                ),
                hovertemplate="Sample %{pointNumber}<br>(%{x:.2f}, %{y:.2f}, %{z:.2f}) m<extra>"
                + escape(label)
                + "</extra>",
            )
        )
        idx, e = d.query_data(v)
        if estimates and len(e):
            centers = d.estimates(v, len(path), idx)[idx]
            visible = np.isfinite(centers).all(axis=1)
            if not outside:
                omitted += int((visible & (e[:, 0] > 5)).sum())
                visible &= e[:, 0] <= 5
            c = centers[visible]
            fig.add_trace(
                go.Scatter3d(
                    x=c[:, 0],
                    y=c[:, 1],
                    z=c[:, 2],
                    mode="markers",
                    name=label + " estimates",
                    showlegend=False,
                    marker=dict(size=3, color=col, symbol="x"),
                    customdata=np.c_[idx, e][visible],
                    hovertemplate="Sample %{customdata[0]:.0f} · %{customdata[1]:.3f} m / %{customdata[2]:.2f}°<extra>"
                    + escape(label)
                    + "</extra>",
                )
            )
        if sample >= len(xyz):
            continue
        R = path[sample, :3, :3]
        directions[label] = R[:, 2]
        point = xyz[sample]
        rim = (
            point
            + np.array([[-1, -0.75, 1], [1, -0.75, 1], [1, 0.75, 1], [-1, 0.75, 1], [-1, -0.75, 1]])
            @ R.T
            * 2.4
        )
        rays = np.vstack([rim] + [np.vstack([point, p, point]) for p in rim])
        fig.add_trace(
            go.Scatter3d(
                x=rays[:, 0],
                y=rays[:, 1],
                z=rays[:, 2],
                mode="lines",
                line=dict(color=col, width=4),
                hoverinfo="skip",
                showlegend=False,
            )
        )
    fig.update_layout(
        scene=dict(
            aspectmode="data",
            xaxis_title="X (m)",
            yaxis_title="Y (m)",
            zaxis_title="Z (m)",
            camera=dict(eye=dict(x=1.0, y=-1.1, z=1.3)),
        ),
        uirevision=route + dataset,
    )
    layout(fig, 655)
    st.caption(
        f"Frustums use the 90° horizontal field of view. Crosses indicate estimates. {omitted} poses with translation error above 5 m are hidden to preserve scale."
    )
    if d.POINTING:
        rows = []
        for name, (x, y, z) in directions.items():
            rows.append({"View": name, "Yaw (°)": round(np.degrees(np.arctan2(y, x)), 2),
                         "Pitch (°)": round(np.degrees(np.arctan2(z, np.hypot(x, y))), 2)})
        st.dataframe(pd.DataFrame(rows), hide_index=True, use_container_width=True)
    st.subheader("Pointing change between frames")
    g = go.Figure()
    for name, v in zip(chosen, selected):
        raw = d.trace(v)
        a = raw[:, [3, 7, 11]]
        a /= np.linalg.norm(a, axis=1)[:, None]
        angles = np.rad2deg(np.arccos(np.clip((a[:-1] * a[1:]).sum(1), -1, 1)))
        g.add_trace(
            go.Scatter(
                x=raw[1:, 0],
                y=angles,
                name=name,
                line=dict(
                    color=v.color, dash="dot" if front == "both" and v.front == "sift" else "solid"
                ),
            )
        )
    g.update_layout(xaxis_title="Time (s)", yaxis_title="Degrees", hovermode="x unified")
    layout(g)


def status():
    all_rows = []
    for v in views:
        n = len(list(v.frames.glob("*.png"))) if v.frames.exists() else 0
        if v.preview:
            n = len(d.query_data(v)[0])
        elif not n:
            n = max(
                [len(list(folder.glob("*.png"))) for folder in v.folder.glob("frames-*/images")] + [0]
            )
        phase = "Scored" if v.ready else "Rendering" if n < 100 and n else "Rendered" if n else "Planned"
        bad = d.uniform_samples(v)
        all_rows.append(
            dict(
                Feature=v.front,
                Map=v.dataset,
                Route=v.route,
                Method=v.label,
                Source=v.source + (" · Preview" if v.preview else ""),
                Frames=n,
                Status=phase,
                Original_uniform=len(bad) if bad is not None else None,
                Scored=len(d.query_data(v)[0]) if v.ready else 0,
            )
        )
    result = pd.DataFrame(all_rows)
    a, b, c = st.columns(3)
    a.metric("Matrix plans", len(main))
    b.metric("Batches with images", len(rendered))
    c.metric("Validated batches", len(scored))
    st.subheader("Batch ledger")
    st.caption(
        "Frame counts for incomplete batches show the largest attempt on disk. Refresh for the latest checked results."
    )
    if result.Original_uniform.notna().any():
        st.caption(
            "Original_uniform counts constant RGB images detected before registration. A blank count indicates a pending check or an external run."
        )
    if st.checkbox("Only show unfinished batches"):
        result = result[result.Status != "Scored"]
    st.dataframe(
        result,
        hide_index=True,
        use_container_width=True,
        height=550,
        column_config={
            "Frames": st.column_config.ProgressColumn("Frames", min_value=0, max_value=100, format="%d")
        },
    )
    download(result, "Download batch ledger", "ledger")
    st.caption(
        "Source · "
        + str((d.ROOT / "recovery" if corrected else d.ROOT) if d.ROOT.exists() else d.ARCHIVE)
    )


{
    "Frame inspector": frame_page,
    "Head-to-head": compare_pair,
    "Benchmarks": benchmark,
    "3D trajectories": paths,
    "Run status": status,
}[page]()
