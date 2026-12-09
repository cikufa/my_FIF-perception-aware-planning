#!/usr/bin/env python3
"""Generate the compact PIVOT-vs-FIF localization result set.

Outputs are intentionally limited to:
  * one two-panel all-query localization-success ECDF figure per map, and
  * one grouped raw registration-failure figure across maps.

Every finite error is retained at its measured value. Each ECDF is normalized
by all queries, not only registered poses, so its final plateau is the raw
registration-success rate. A registration failure is a query for which either
pose-error component is non-finite; no artificial error is assigned.
"""

import argparse
import shutil
from collections import OrderedDict
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from matplotlib import rc


MAPS = OrderedDict((
    ('r1_a30', 'r1-a30'),
    ('r2_a20', 'r2-a20'),
))

CONFIGS = (
    'warehouse_bottom',
    'warehouse_diagonal',
    'warehouse_left',
    'warehouse_mid',
    'warehouse_right',
    'warehouse_side',
    'warehouse_top',
)

METHODS = OrderedDict((
    ('none', {'label': 'No Info.', 'color': '#ef6461', 'linestyle': '-'}),
    ('quad_det', {'label': 'Quad-D', 'color': '#5b5bd6', 'linestyle': '-'}),
    ('quad_trace', {'label': 'Quad-T', 'color': '#5b5bd6', 'linestyle': '--'}),
    ('pc_det', {'label': 'PC-D', 'color': '#969696', 'linestyle': '-'}),
    ('pc_trace', {'label': 'PC-T', 'color': '#969696', 'linestyle': '--'}),
    ('gp_trace', {'label': 'GP-T', 'color': '#41924a', 'linestyle': '--'}),
    ('gp_det', {'label': 'GP-D', 'color': '#41924a', 'linestyle': '-'}),
    ('pivot', {'label': 'PIVOT', 'color': '#f2ad3f', 'linestyle': '-'}),
))

PIVOT_KEY = 'pivot'
ECDF_X_MIN = 1e-2

PLOT_COLORS = {
    'none': '#d9473f',
    'quad_det': '#3455db',
    'quad_trace': '#3455db',
    'pc_det': '#8c8c8c',
    'pc_trace': '#8c8c8c',
    'gp_trace': '#2f8f3a',
    'gp_det': '#2f8f3a',
    'pivot': '#e69500',
}
PLOT_LINESTYLES = {
    'none': 'solid',
    'quad_det': 'solid',
    'quad_trace': 'dashed',
    'pc_det': 'solid',
    'pc_trace': 'dashed',
    'gp_trace': 'dashed',
    'gp_det': 'solid',
    'pivot': 'dashed',
}


def _read_pose_errors(path):
    trans = []
    rot = []
    with path.open() as stream:
        for line in stream:
            line = line.strip()
            if not line or line.startswith('#'):
                continue
            cols = line.split()
            if len(cols) < 3:
                raise ValueError('Malformed pose-error row in {}: {}'.format(path, line))
            trans.append(float(cols[1]))
            rot.append(float(cols[2]))
    if len(trans) != len(rot):
        raise ValueError('TE/RE length mismatch in {}'.format(path))
    return trans, rot


def _select_pose_error_file(directory):
    for name in ('pose_errors_path_yaw.txt', 'pose_errors.txt'):
        candidate = directory / name
        if candidate.exists():
            return candidate
    raise FileNotFoundError('No pose-error file under {}'.format(directory))


def _load_map(repo_root, map_key, optimized_subdir):
    trace_root = repo_root / 'act_map_exp' / 'trace' / 'traj_opt_{}'.format(map_key)
    fif_root = trace_root / 'traj_opt'
    pivot_root = trace_root / 'traj_opt_xyz'
    errors = {method: {'trans': [], 'rot': []} for method in METHODS}

    for cfg in CONFIGS:
        for method in METHODS:
            if method == PIVOT_KEY:
                run_dir = pivot_root / cfg / '{}_none'.format(cfg) / optimized_subdir
            else:
                run_dir = fif_root / cfg / '{}_{}'.format(cfg, method)
            pose_file = _select_pose_error_file(run_dir)
            trans, rot = _read_pose_errors(pose_file)
            errors[method]['trans'].extend(trans)
            errors[method]['rot'].extend(rot)

    totals = {len(values['trans']) for values in errors.values()}
    if len(totals) != 1:
        raise ValueError('{} methods have unequal sample counts: {}'.format(map_key, totals))
    return errors


def _finite_pair_data(values):
    trans = np.asarray(values['trans'], dtype=float)
    rot = np.asarray(values['rot'], dtype=float)
    if trans.size != rot.size:
        raise ValueError('TE/RE sample-count mismatch')
    registered = np.logical_and(np.isfinite(trans), np.isfinite(rot))
    return trans[registered], rot[registered], registered


def _registration_failure_rows(all_errors):
    rows = []
    for map_key, map_errors in all_errors.items():
        for method, values in map_errors.items():
            _, _, registered = _finite_pair_data(values)
            total = int(registered.size)
            n_failed = int(total - np.sum(registered))
            rows.append({
                'map': MAPS[map_key],
                'method': METHODS[method]['label'],
                'registration_failure_percent': 100.0 * n_failed / total,
            })
    return rows


def _shared_positive_limits(all_errors, metric):
    finite = []
    for map_errors in all_errors.values():
        for values in map_errors.values():
            trans, rot, _ = _finite_pair_data(values)
            finite.extend((trans if metric == 'trans' else rot).tolist())
    finite = np.asarray(finite, dtype=float)
    finite = finite[np.logical_and(np.isfinite(finite), finite > 0.0)]
    if finite.size == 0:
        raise ValueError('No positive finite {} errors'.format(metric))
    return float(np.min(finite) * 0.78), float(np.max(finite) * 1.18)


def _plot_all_query_ecdf_axis(ax, datasets, totals, methods, metric, limits):
    for method, values, total in zip(methods, datasets, totals):
        values = np.sort(np.asarray(values, dtype=float))
        if values.size == 0 or np.any(values <= 0.0) or not np.all(np.isfinite(values)):
            raise ValueError('{} ECDF requires positive finite values'.format(method))
        if total < values.size:
            raise ValueError('{} has more registered errors than total queries'.format(method))

        cumulative = np.arange(1, values.size + 1, dtype=float) / float(total)
        plateau = float(values.size) / float(total)
        x_values = np.concatenate(([limits[0]], values, [limits[1]]))
        y_values = np.concatenate(([0.0], cumulative, [plateau]))
        is_pivot = method == PIVOT_KEY
        ax.step(
            x_values, y_values, where='post',
            label=METHODS[method]['label'],
            color=PLOT_COLORS[method],
            linestyle=PLOT_LINESTYLES[method],
            linewidth=2.25 if is_pivot else 1.25,
            alpha=1.0 if is_pivot else 0.86,
            zorder=8 if is_pivot else 3,
        )

    if metric == 'trans':
        ax.set_xlabel('Translation error threshold (m)', fontsize=8.5)
        ax.set_title('(a) Translation error', fontsize=9.2, fontweight='semibold', pad=5)
    else:
        ax.set_xlabel('Rotation error threshold (deg)', fontsize=8.5)
        ax.set_title('(b) Rotation error', fontsize=9.2, fontweight='semibold', pad=5)
    ax.set_xscale('log')
    # Retain every observation in the cumulative count while displaying the
    # paper-relevant range from 0.01 onward. Cropping the axis does not discard
    # smaller errors: their cumulative mass is visible at the left boundary.
    ax.set_xlim(ECDF_X_MIN, limits[1])
    ax.set_ylim(0.0, 1.01)
    ticks = np.linspace(0.0, 1.0, 6)
    ax.set_yticks(ticks)
    ax.set_yticklabels([r'{:.0f}\%'.format(value * 100.0) for value in ticks])
    ax.tick_params(axis='both', which='major', labelsize=7.5, width=0.7, length=3.0)
    ax.tick_params(axis='x', which='minor', width=0.45, length=1.8)
    ax.grid(which='major', color='#b8b8b8', alpha=0.25, linewidth=0.45)
    ax.grid(which='minor', axis='x', color='#c8c8c8', alpha=0.10, linewidth=0.3)
    ax.set_axisbelow(True)
    ax.spines['top'].set_visible(False)
    ax.spines['right'].set_visible(False)
    ax.spines['left'].set_linewidth(0.75)
    ax.spines['bottom'].set_linewidth(0.75)


def _plot_map_all_query_ecdf(output_dir, map_key, map_errors, shared_limits):
    methods = list(METHODS.keys())
    trans_data = []
    rot_data = []
    totals = []
    for method in methods:
        trans, rot, registered = _finite_pair_data(map_errors[method])
        trans_data.append(trans)
        rot_data.append(rot)
        totals.append(int(registered.size))

    # Sized for a standard two-column paper figure (about 7.1 in wide).
    fig, axes = plt.subplots(1, 2, figsize=(7.1, 2.85), sharey=True)
    _plot_all_query_ecdf_axis(
        axes[0], trans_data, totals, methods, 'trans', shared_limits['trans'])
    _plot_all_query_ecdf_axis(
        axes[1], rot_data, totals, methods, 'rot', shared_limits['rot'])
    axes[0].set_ylabel('Fraction of all queries', fontsize=8.5)
    axes[1].set_ylabel('')
    handles, labels = axes[1].get_legend_handles_labels()
    # Matplotlib fills multi-row legends column-wise. This ordering places the
    # solid/dashed variants of each FIF family in the same column.
    legend_order = [0, 7, 1, 2, 3, 4, 6, 5]
    handles = [handles[idx] for idx in legend_order]
    labels = [labels[idx] for idx in legend_order]
    legend = fig.legend(
        handles, labels, loc='upper center', bbox_to_anchor=(0.5, 0.925),
        ncol=4, fontsize=6.8, frameon=False, handlelength=2.7,
        columnspacing=1.25, handletextpad=0.55, borderaxespad=0.0,
    )
    for text, method_idx in zip(legend.get_texts(), legend_order):
        method = methods[method_idx]
        if method == PIVOT_KEY:
            text.set_fontweight('bold')
    fig.suptitle(MAPS[map_key], fontsize=9.2, y=0.995, fontweight='semibold')
    fig.subplots_adjust(left=0.083, right=0.995, bottom=0.19, top=0.735, wspace=0.10)
    output = output_dir / 'localization_success_ecdf_{}.png'.format(map_key)
    fig.savefig(output, dpi=300, bbox_inches='tight', pad_inches=0.035)
    fig.savefig(output.with_suffix('.pdf'), bbox_inches='tight', pad_inches=0.035)
    plt.close(fig)
    return output


def _plot_registration_failures(output_dir, rows, map_keys=None):
    methods = list(METHODS.keys())
    row_map = {(row['map'], row['method']): row for row in rows}
    map_keys = list(map_keys) if map_keys is not None else list(MAPS.keys())
    x = np.arange(len(methods))
    width = 0.36
    fig, ax = plt.subplots(figsize=(7.1, 2.45))
    map_colors = ('#4c72b0', '#c45a50')
    for idx, map_key in enumerate(map_keys):
        map_label = MAPS[map_key]
        values = [
            row_map[(map_label, METHODS[method]['label'])]['registration_failure_percent']
            for method in methods
        ]
        offset = (idx - 0.5 * (len(map_keys) - 1)) * width
        bars = ax.bar(
            x + offset, values, width,
            label=map_label, color=map_colors[idx], alpha=0.90,
            edgecolor='white', linewidth=0.35,
        )
        for rect, value in zip(bars, values):
            ax.annotate(
                r'{:.1f}\%'.format(value),
                xy=(rect.get_x() + rect.get_width() / 2.0, value),
                xytext=(0, 3), textcoords='offset points',
                ha='center', va='bottom', fontsize=5.8,
            )

    pivot_index = methods.index(PIVOT_KEY)
    labels = [METHODS[method]['label'] for method in methods]
    ax.set_xticks(x)
    labels[pivot_index] = 'PIVOT'
    ax.set_xticklabels(labels, fontsize=6.8)
    ax.get_xticklabels()[pivot_index].set_fontweight('bold')
    ax.set_ylabel('Registration failure rate', fontsize=8.5, labelpad=3)
    ax.set_ylim(0.0, 72.0)
    yticks = np.arange(0.0, 71.0, 10.0)
    ax.set_yticks(yticks)
    ax.set_yticklabels([r'{:.0f}\%'.format(value) for value in yticks], fontsize=7.5)
    ax.tick_params(axis='both', which='major', width=0.7, length=3.0, pad=2)
    ax.legend(
        loc='upper center', bbox_to_anchor=(0.5, 1.12), ncol=2,
        fontsize=7.2, frameon=False, columnspacing=1.6,
        handletextpad=0.55, borderaxespad=0.0,
    )
    ax.grid(axis='y', color='#b8b8b8', alpha=0.25, linewidth=0.45)
    ax.set_axisbelow(True)
    ax.spines['top'].set_visible(False)
    ax.spines['right'].set_visible(False)
    ax.spines['left'].set_linewidth(0.75)
    ax.spines['bottom'].set_linewidth(0.75)
    fig.subplots_adjust(left=0.085, right=0.995, bottom=0.20, top=0.84)
    output = output_dir / 'registration_failure_rates.png'
    fig.savefig(output, dpi=300, bbox_inches='tight', pad_inches=0.035)
    fig.savefig(output.with_suffix('.pdf'), bbox_inches='tight', pad_inches=0.035)
    plt.close(fig)
    return output


def _parse_map_keys(value):
    if not value:
        return list(MAPS.keys())
    keys = [key.strip() for key in value.split(',') if key.strip()]
    unknown = [key for key in keys if key not in MAPS]
    if unknown:
        raise ValueError('Unknown map key(s): {}'.format(', '.join(unknown)))
    if not keys:
        raise ValueError('At least one map key is required')
    return keys


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--optimized-subdir', default='optimized_depthmap')
    parser.add_argument('--output-dir', default=None)
    parser.add_argument(
        '--maps', default=None,
        help='Comma-separated map keys (default: r1_a30,r2_a20).',
    )
    args = parser.parse_args()
    map_keys = _parse_map_keys(args.maps)

    repo_root = Path(__file__).resolve().parents[2]
    output_dir = (
        Path(args.output_dir).resolve()
        if args.output_dir else
        repo_root / 'act_map_exp' / 'trace' / 'analysis_outputs' / 'penalized'
    )
    output_dir.mkdir(parents=True, exist_ok=True)
    paper_dir = output_dir / 'paper_figs'
    paper_dir.mkdir(parents=True, exist_ok=True)

    rc('font', **{'serif': ['Cardo'], 'size': 13})
    rc('text', usetex=bool(shutil.which('latex') and shutil.which('dvipng')))

    all_errors = OrderedDict(
        (map_key, _load_map(repo_root, map_key, args.optimized_subdir))
        for map_key in map_keys
    )
    shared_limits = {
        'trans': _shared_positive_limits(all_errors, 'trans'),
        'rot': _shared_positive_limits(all_errors, 'rot'),
    }
    rows = _registration_failure_rows(all_errors)

    outputs = []
    for map_key, map_errors in all_errors.items():
        outputs.append(
            _plot_map_all_query_ecdf(output_dir, map_key, map_errors, shared_limits)
        )
    outputs.append(_plot_registration_failures(output_dir, rows, map_keys))

    # These are standard analysis products: keep a working copy in the
    # penalized analysis folder and a publication copy under paper_figs/.
    paper_outputs = []
    for output in outputs:
        for source in (output, output.with_suffix('.pdf')):
            if not source.exists():
                continue
            destination = paper_dir / source.name
            shutil.copy2(source, destination)
            paper_outputs.append(destination)

    print('All-query denominator: 700 queries per method and selected environment')
    print('Shared translation limits: {}'.format(shared_limits['trans']))
    print('Shared rotation limits: {}'.format(shared_limits['rot']))
    for output in outputs:
        print(output)
    for output in paper_outputs:
        print(output)


if __name__ == '__main__':
    main()
