#!/usr/bin/env python3
"""Generate the requested threshold-based localization visualization.

The joint localization outcome uses three mutually exclusive classes:
  * recall: a finite COLMAP pose with TE <= 1 m and RE <= 10 deg,
  * high error: a finite pose exceeding either threshold, and
  * no pose: either error is non-finite.

Violin densities use every finite raw TE/RE value. No finite errors are removed,
replaced, or numerically clipped; only the visible axes are limited to 1 m and
10 deg. Their overlaid mean +/- sample standard deviation uses the same complete
finite raw arrays. The source pose-error files are never modified.
"""

import argparse
import csv
import shutil
from collections import OrderedDict
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from matplotlib import rc
from matplotlib.lines import Line2D

from generate_minimal_localization_results import (
    MAPS,
    METHODS,
    PIVOT_KEY,
    _finite_pair_data,
    _load_map,
    _parse_map_keys,
)


TRANS_THRESHOLD_M = 1.0
ROT_THRESHOLD_DEG = 10.0

VIOLIN_COLORS = {
    'none': '#ef6461',
    'quad_det': '#5b5bd6',
    'quad_trace': '#8585e8',
    'pc_det': '#8f8f8f',
    'pc_trace': '#b5b5b5',
    'gp_trace': '#71ad76',
    'gp_det': '#41924a',
    'pivot': '#f2ad3f',
}

OUTCOME_COLORS = OrderedDict((
    ('recall', '#62a96b'),
    ('high_error', '#e5a13c'),
    ('no_pose', '#c95f59'),
))


def _joint_outcomes(values):
    trans = np.asarray(values['trans'], dtype=float)
    rot = np.asarray(values['rot'], dtype=float)
    if trans.size != rot.size:
        raise ValueError('TE/RE sample-count mismatch')
    registered = np.logical_and(np.isfinite(trans), np.isfinite(rot))
    high_error = np.logical_and(
        registered,
        np.logical_or(trans > TRANS_THRESHOLD_M, rot > ROT_THRESHOLD_DEG),
    )
    recall = np.logical_and(registered, np.logical_not(high_error))
    no_pose = np.logical_not(registered)
    if not np.all(np.sum(np.vstack((recall, high_error, no_pose)), axis=0) == 1):
        raise ValueError('Localization outcome classes are not exhaustive')
    return {
        'recall': int(np.sum(recall)),
        'high_error': int(np.sum(high_error)),
        'no_pose': int(np.sum(no_pose)),
        'total': int(trans.size),
    }


def _plot_outcome_bars(output_dir, all_errors):
    methods = list(METHODS.keys())
    map_items = [(map_key, MAPS[map_key]) for map_key in all_errors]
    fig_width = 7.1 if len(map_items) > 1 else 3.8
    fig, axes_grid = plt.subplots(
        1, len(map_items), figsize=(fig_width, 3.05), sharey=True,
        squeeze=False,
    )
    axes = axes_grid[0]
    for panel_idx, (ax, (map_key, map_label)) in enumerate(zip(axes, map_items)):
        x = np.arange(len(methods))
        outcomes = [_joint_outcomes(all_errors[map_key][method]) for method in methods]
        recall = np.asarray([
            100.0 * row['recall'] / row['total'] for row in outcomes
        ])
        high_error = np.asarray([
            100.0 * row['high_error'] / row['total'] for row in outcomes
        ])
        no_pose = np.asarray([
            100.0 * row['no_pose'] / row['total'] for row in outcomes
        ])

        ax.bar(
            x, recall, width=0.72, color=OUTCOME_COLORS['recall'],
            edgecolor='white', linewidth=0.35, label='Within threshold',
        )
        ax.bar(
            x, high_error, width=0.72, bottom=recall,
            color=OUTCOME_COLORS['high_error'], edgecolor='white',
            linewidth=0.35, label='Above threshold',
        )
        ax.bar(
            x, no_pose, width=0.72, bottom=recall + high_error,
            color=OUTCOME_COLORS['no_pose'], edgecolor='white',
            linewidth=0.35, label='No pose',
        )

        for position, recall_i, high_i, no_pose_i in zip(
                x, recall, high_error, no_pose):
            failure_i = high_i + no_pose_i
            ax.text(
                position, 101.2, r'{:.1f}\%'.format(failure_i),
                ha='center', va='bottom', fontsize=5.7,
            )

        pivot_index = methods.index(PIVOT_KEY)
        labels = [METHODS[method]['label'] for method in methods]
        ax.set_xticks(x)
        ax.set_xticklabels(
            labels, rotation=28, ha='right', rotation_mode='anchor', fontsize=6.8,
        )
        ax.get_xticklabels()[pivot_index].set_fontweight('bold')
        ax.set_title(
            '({}) {}'.format(chr(ord('a') + panel_idx), map_label),
            fontsize=9.2, fontweight='semibold', pad=13,
        )
        ax.text(
            0.5, 1.015, r'Labels: joint failure (\%)',
            transform=ax.transAxes, ha='center', va='bottom', fontsize=5.9,
        )
        ax.set_ylim(0.0, 106.0)
        ticks = np.arange(0.0, 101.0, 20.0)
        ax.set_yticks(ticks)
        ax.set_yticklabels([r'{:.0f}\%'.format(value) for value in ticks])
        ax.tick_params(axis='both', labelsize=7.5, width=0.7, length=3.0)
        ax.grid(axis='y', color='#b8b8b8', alpha=0.25, linewidth=0.45)
        ax.set_axisbelow(True)
        ax.spines['top'].set_visible(False)
        ax.spines['right'].set_visible(False)
        ax.spines['left'].set_linewidth(0.75)
        ax.spines['bottom'].set_linewidth(0.75)

    axes[0].set_ylabel('Fraction of all queries', fontsize=8.5)
    fig.suptitle(
        r'Joint localization outcomes at $1$ m / $10^\circ$', fontsize=9.2,
        fontweight='semibold', y=0.995,
    )
    handles, labels = axes[-1].get_legend_handles_labels()
    fig.legend(
        handles, labels, loc='upper center', bbox_to_anchor=(0.5, 0.925),
        ncol=3, fontsize=6.8, frameon=False, columnspacing=1.25,
        handletextpad=0.55, borderaxespad=0.0,
    )
    fig.subplots_adjust(
        left=0.075, right=0.995, bottom=0.245, top=0.72, wspace=0.10,
    )
    output = output_dir / 'joint_recall_failure_bars.png'
    fig.savefig(output, dpi=300, bbox_inches='tight', pad_inches=0.035)
    fig.savefig(output.with_suffix('.pdf'), bbox_inches='tight', pad_inches=0.035)
    plt.close(fig)
    return output


def _write_registration_recall_table(output_dir, all_errors):
    """Write a compact pose/no-pose table without accuracy thresholds."""
    methods = list(METHODS.keys())
    output = output_dir / 'registration_pose_no_pose_table.tex'
    rows = []
    for method in methods:
        cells = []
        for map_key in all_errors:
            _, _, registered = _finite_pair_data(all_errors[map_key][method])
            total = int(registered.size)
            pose_percent = 100.0 * float(np.sum(registered)) / float(total)
            no_pose_percent = 100.0 - pose_percent
            cells.extend((pose_percent, no_pose_percent))
        label = METHODS[method]['label']
        if method == PIVOT_KEY:
            label = r'\textbf{{{}}}'.format(label)
            value_fields = [r'\textbf{{{:.1f}}}'.format(value) for value in cells]
        else:
            value_fields = [r'{:.1f}'.format(value) for value in cells]
        rows.append(
            '{} & {} \\\\'.format(label, ' & '.join(value_fields)))

    lines = [
        r'% Requires \usepackage{booktabs}',
        r'\begin{table}[t]',
        r'  \centering',
        r'  \caption{COLMAP registration recall. A query is categorized as '
        r'\emph{Pose} when COLMAP returned finite translation and rotation '
        r'estimates and as \emph{No pose} otherwise. Percentages use all 700 '
        r'queries for each method and selected map.}',
        r'  \label{tab:registration-outcomes}',
        r'  \small',
        r'  \setlength{\tabcolsep}{4pt}',
        r'  \begin{tabular}{l' + 'rr' * len(all_errors) + '}',
        r'    \toprule',
        r'    & ' + ' & '.join(
            r'\multicolumn{{2}}{{c}}{{{}}}'.format(MAPS[key])
            for key in all_errors) + r' \\',
        r'    ' + ''.join(
            r'\cmidrule(lr){{{}-{}}}'.format(2 + 2 * idx, 3 + 2 * idx)
            for idx, _ in enumerate(all_errors)),
        r'    Method & ' + ' & '.join(
            [r'Pose (\%)', r'No pose (\%)'] * len(all_errors)) + r' \\',
        r'    \midrule',
    ]
    lines.extend('    {}'.format(row) for row in rows)
    lines.extend((
        r'    \bottomrule',
        r'  \end{tabular}',
        r'\end{table}',
    ))
    output.write_text('\n'.join(lines) + '\n')
    return output


def _write_registration_failure_table(output_dir, all_errors):
    """Write raw registration counts and failure percentages in LaTeX."""
    methods = list(METHODS.keys())
    output = output_dir / 'registration_failure_table.tex'
    rows = []
    for method in methods:
        cells = []
        for map_key in all_errors:
            _, _, registered = _finite_pair_data(all_errors[map_key][method])
            total = int(registered.size)
            registered_n = int(np.sum(registered))
            failure_n = total - registered_n
            failure_percent = 100.0 * failure_n / total
            cells.extend((str(registered_n), str(failure_n),
                          r'{:.1f}'.format(failure_percent)))
        label = METHODS[method]['label']
        if method == PIVOT_KEY:
            label = r'\textbf{{{}}}'.format(label)
            cells = [r'\textbf{{{}}}'.format(value) for value in cells]
        rows.append('{} & {} \\\\'.format(label, ' & '.join(cells)))

    lines = [
        r'% Requires \usepackage{booktabs}',
        r'\begin{table}[t]',
        r'  \centering',
        r'  \caption{Raw COLMAP registration outcomes. Registered and failed '
        r'counts use all 700 queries per method and environment. A failure '
        r'means COLMAP returned no finite translation/rotation estimate; '
        r'high but finite pose errors remain registered.}',
        r'  \label{tab:registration-failures}',
        r'  \small',
        r'  \setlength{\tabcolsep}{4pt}',
        r'  \begin{tabular}{l' + 'rrr' * len(all_errors) + '}',
        r'    \toprule',
        r'    & ' + ' & '.join(
            r'\multicolumn{{3}}{{c}}{{{}}}'.format(MAPS[key])
            for key in all_errors) + r' \\',
        r'    ' + ''.join(
            r'\cmidrule(lr){{{}-{}}}'.format(2 + 3 * idx, 4 + 3 * idx)
            for idx, _ in enumerate(all_errors)),
        r'    Method & ' + ' & '.join(
            [r'Registered', r'Failed', r'Failure (\%)'] * len(all_errors))
            + r' \\',
        r'    \midrule',
    ]
    lines.extend('    {}'.format(row) for row in rows)
    lines.extend((
        r'    \bottomrule',
        r'  \end{tabular}',
        r'\end{table}',
    ))
    output.write_text('\n'.join(lines) + '\n')
    return output


def _style_violin(parts, methods):
    for body, method in zip(parts['bodies'], methods):
        is_pivot = method == PIVOT_KEY
        body.set_facecolor(VIOLIN_COLORS[method])
        body.set_edgecolor('#181818' if is_pivot else '#555555')
        body.set_linewidth(1.35 if is_pivot else 0.65)
        body.set_alpha(0.92 if is_pivot else 0.62)
    for key in ('cbars', 'cmins', 'cmaxes'):
        artist = parts.get(key)
        if artist is not None:
            artist.set_color('#555555')
            artist.set_linewidth(0.65)


def _plot_violin_axis(ax, datasets, totals, methods, metric):
    positions = np.arange(1, len(methods) + 1)
    parts = ax.violinplot(
        datasets, positions=positions, widths=0.82,
        showmeans=False, showmedians=False, showextrema=False,
        points=240,
    )
    _style_violin(parts, methods)

    means = np.asarray([float(np.mean(values)) for values in datasets])
    stds = np.asarray([float(np.std(values, ddof=1)) for values in datasets])
    display_limit = TRANS_THRESHOLD_M if metric == 'trans' else ROT_THRESHOLD_DEG
    if np.any(means > display_limit):
        raise ValueError('A raw mean lies beyond the requested violin axis')

    # Statistics stay raw. Whisker endpoints are visually bounded by zero and
    # the requested axis limit; a triangle flags an upper endpoint beyond view.
    lower = np.minimum(stds, means)
    upper = np.minimum(stds, display_limit - means)
    ax.errorbar(
        positions, means, yerr=np.vstack((lower, upper)), fmt='none',
        ecolor='#4a4a4a', elinewidth=0.65,
        capsize=3.4, capthick=0.75, alpha=0.82, zorder=7,
    )
    ax.hlines(
        means, positions - 0.15, positions + 0.15,
        colors='#111111', linewidth=1.55, zorder=9,
    )
    overflow = means + stds > display_limit
    if np.any(overflow):
        ax.scatter(
            positions[overflow], np.full(np.sum(overflow), display_limit * 0.985),
            marker='^', s=11, facecolor='#505050', edgecolor='white',
            linewidth=0.3, alpha=0.78, zorder=10,
        )

    # KDE width inside a truncated view does not report how many raw samples
    # lie beyond that view. State the finite high-error fraction explicitly.
    # The denominator remains all queries, matching the registration-failure
    # figure and making the percentages directly comparable across methods.
    above_cap_ratios = np.asarray([
        float(np.sum(values > display_limit)) / float(total)
        for values, total in zip(datasets, totals)
    ])
    for position, ratio in zip(positions, above_cap_ratios):
        ax.text(
            position, display_limit * 0.925,
            r'{:.1f}\%'.format(100.0 * ratio),
            ha='center', va='center', fontsize=8.0, fontweight='bold',
            bbox=dict(facecolor='white', edgecolor='none', alpha=0.80, pad=0.35),
            zorder=20,
        )

    labels = [METHODS[method]['label'] for method in methods]
    ax.set_xticks(positions)
    ax.set_xticklabels(
        labels, rotation=28, ha='right', rotation_mode='anchor', fontsize=7.6,
    )
    for tick, method in zip(ax.get_xticklabels(), methods):
        if method == PIVOT_KEY:
            tick.set_fontweight('bold')

    if metric == 'trans':
        ax.set_title('(a) Translation', fontsize=10.0, fontweight='semibold', pad=15)
        ax.text(
            0.5, 1.015, r'Raw $>1$ m (\% of all queries)',
            transform=ax.transAxes, ha='center', va='bottom', fontsize=8.0,
        )
        ax.set_ylabel('Translation error (m)', fontsize=9.2)
        ax.set_ylim(0.0, TRANS_THRESHOLD_M)
        ax.set_yticks(np.linspace(0.0, TRANS_THRESHOLD_M, 6))
    else:
        ax.set_title('(b) Rotation', fontsize=10.0, fontweight='semibold', pad=15)
        ax.text(
            0.5, 1.015, r'Raw $>10^\circ$ (\% of all queries)',
            transform=ax.transAxes, ha='center', va='bottom', fontsize=8.0,
        )
        ax.set_ylabel('Rotation error (deg)', fontsize=9.2)
        ax.set_ylim(0.0, ROT_THRESHOLD_DEG)
        ax.set_yticks(np.linspace(0.0, ROT_THRESHOLD_DEG, 6))
    ax.tick_params(axis='both', labelsize=8.2, width=0.7, length=3.0)
    ax.grid(axis='y', color='#b8b8b8', alpha=0.25, linewidth=0.45)
    ax.set_axisbelow(True)
    ax.spines['top'].set_visible(False)
    ax.spines['right'].set_visible(False)
    ax.spines['left'].set_linewidth(0.75)
    ax.spines['bottom'].set_linewidth(0.75)


def _plot_thresholded_violins(output_dir, map_key, map_errors):
    methods = list(METHODS.keys())
    trans_data = []
    rot_data = []
    totals = []
    for method in methods:
        trans, rot, _ = _finite_pair_data(map_errors[method])
        totals.append(len(map_errors[method]['trans']))
        trans_data.append(trans)
        rot_data.append(rot)

    fig, axes = plt.subplots(1, 2, figsize=(7.1, 3.2))
    _plot_violin_axis(axes[0], trans_data, totals, methods, 'trans')
    _plot_violin_axis(axes[1], rot_data, totals, methods, 'rot')
    handles = (
        Line2D([], [], linestyle='-', linewidth=1.55,
               color='#111111', label=r'Raw mean $\pm$ SD'),
        Line2D([], [], marker='^', linestyle='None', markersize=4,
               markerfacecolor='#111111', markeredgecolor='white',
               label='SD exceeds axis'),
    )
    fig.legend(
        handles=handles, loc='upper center', bbox_to_anchor=(0.5, 0.91),
        ncol=2, fontsize=7.8, frameon=False, columnspacing=1.4,
        handletextpad=0.5, borderaxespad=0.0,
    )
    fig.suptitle(MAPS[map_key], fontsize=10.2, fontweight='semibold', y=0.995)
    fig.subplots_adjust(left=0.078, right=0.995, bottom=0.25, top=0.71, wspace=0.19)
    output = output_dir / 'threshold_capped_violins_{}.png'.format(map_key)
    fig.savefig(output, dpi=300, bbox_inches='tight', pad_inches=0.035)
    fig.savefig(output.with_suffix('.pdf'), bbox_inches='tight', pad_inches=0.035)
    plt.close(fig)
    return output


def _write_raw_statistics(output_dir, all_errors):
    output = output_dir / 'violin_raw_statistics.csv'
    fields = (
        'map', 'method', 'metric', 'total_queries', 'finite_n', 'no_pose_n',
        'raw_mean', 'raw_sample_std', 'display_limit',
        'raw_above_display_limit_n',
        'raw_above_display_limit_percent_all_queries',
        'raw_above_display_limit_percent_registered',
    )
    with output.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for map_key, map_errors in all_errors.items():
            for method in METHODS:
                trans, rot, _ = _finite_pair_data(map_errors[method])
                total_queries = len(map_errors[method]['trans'])
                for metric, values, display_cap in (
                        ('trans', trans, TRANS_THRESHOLD_M),
                        ('rot', rot, ROT_THRESHOLD_DEG)):
                    above_cap_n = int(np.sum(values > display_cap))
                    writer.writerow({
                        'map': MAPS[map_key],
                        'method': METHODS[method]['label'],
                        'metric': metric,
                        'total_queries': total_queries,
                        'finite_n': int(values.size),
                        'no_pose_n': int(total_queries - values.size),
                        'raw_mean': float(np.mean(values)),
                        'raw_sample_std': float(np.std(values, ddof=1)),
                        'display_limit': display_cap,
                        'raw_above_display_limit_n': above_cap_n,
                        'raw_above_display_limit_percent_all_queries': (
                            100.0 * above_cap_n / total_queries),
                        'raw_above_display_limit_percent_registered': (
                            100.0 * above_cap_n / values.size),
                    })
    return output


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

    rc('font', **{'serif': ['Cardo'], 'size': 12})
    rc('text', usetex=bool(shutil.which('latex') and shutil.which('dvipng')))

    all_errors = OrderedDict(
        (map_key, _load_map(repo_root, map_key, args.optimized_subdir))
        for map_key in map_keys
    )
    outputs = [_plot_outcome_bars(output_dir, all_errors)]
    for map_key, map_errors in all_errors.items():
        outputs.append(_plot_thresholded_violins(output_dir, map_key, map_errors))
    outputs.append(_write_raw_statistics(output_dir, all_errors))
    outputs.append(_write_registration_recall_table(output_dir, all_errors))
    outputs.append(_write_registration_failure_table(output_dir, all_errors))

    # Mirror the default localization products into the publication folder.
    paper_outputs = []
    for output in outputs:
        sources = [output]
        if output.suffix == '.png':
            sources.append(output.with_suffix('.pdf'))
        for source in sources:
            if not source.exists():
                continue
            destination = paper_dir / source.name
            shutil.copy2(source, destination)
            paper_outputs.append(destination)

    print('Violin KDEs use all finite raw errors; only axes are visually limited.')
    for output in outputs:
        print(output)
    for output in paper_outputs:
        print(output)


if __name__ == '__main__':
    main()
