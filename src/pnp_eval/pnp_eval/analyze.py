"""Turn the evaluator's JSON lines into metrics tables and plots.

  ros2 run pnp_eval analyze --raw results/raw --out results

Reads every ``<condition>.jsonl`` in --raw (one line per scene, written by run_eval) and
writes metrics.md / metrics.csv, per-object and per-attempt CSVs and PNG plots.

An optional ``annotations.json`` in --raw marks scenes as infrastructure faults after the
fact (each entry: condition, seed, stack_fault, fault_reason, evidence). It only changes the
*cause label* of unsorted objects; every scene stays in every rate, and each annotation is
listed in metrics.md.
"""
import argparse
import csv
import glob
import json
import math
import os
import statistics as st

from pnp_eval import scene as sc

PICKED_STAGES = {'', 'retreat', 'plan_place', 'place_lower', 'gripper'}
CONDITION_LABELS = {
    'perception': 'RGB-D perception (fixed-joint grasp assist)',
    'oracle': 'Ground-truth poses (oracle, fixed-joint grasp assist)',
    'friction': 'RGB-D perception, friction-only grasps (no assist)',
}
TAXONOMY = ['perception', 'planning', 'grasp', 'slip/drop', 'timeout', 'stack fault',
            'not attempted', 'other']


def wilson(k, n, z=1.96):
    if n == 0:
        return (float('nan'), float('nan'))
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return (max(0.0, c - h), min(1.0, c + h))


def pct(values, q):
    if not values:
        return float('nan')
    s = sorted(values)
    k = (len(s) - 1) * q
    lo, hi = math.floor(k), math.ceil(k)
    return s[lo] + (s[hi] - s[lo]) * (k - lo)


def summary(values):
    if not values:
        return {'n': 0, 'mean': float('nan'), 'median': float('nan'), 'p90': float('nan'),
                'max': float('nan')}
    return {'n': len(values), 'mean': st.mean(values), 'median': st.median(values),
            'p90': pct(values, 0.9), 'max': max(values)}


def attempt_model(attempt, scene):
    """Which simulated object an attempt targeted, plus the pose error of that detection."""
    t = attempt['target']
    for log in scene['detections']:
        for d in log['detections']:
            if d['id'] == t['id'] and abs(d['x'] - t['x']) < 1e-6 and abs(d['y'] - t['y']) < 1e-6:
                for m in log['matches']:
                    if m['detection'] == d['id']:
                        return m['model'], m
                return None, None
    return None, None


def analyze_condition(scenes, cell):
    objects, attempts, first_dets = [], [], []
    for s in scenes:
        if s['detections']:
            first_dets.extend(s['detections'][0]['matches'])
        per_model_attempts = {}
        for i, a in enumerate(s['attempts']):
            model, err = attempt_model(a, s)
            a = dict(a, seed=s['seed'], index=i, model=model, pose_error=err)
            a['picked'] = a['failure_stage'] in PICKED_STAGES
            a['category'] = 'success' if a['success'] else \
                sc.categorize_attempt(a['failure_stage'], err)
            attempts.append(a)
            if model:
                per_model_attempts.setdefault(model, []).append(a)
        ever_seen = {m['model'] for log in s['detections'] for m in log['matches']}
        for model in sorted(cell['objects']):
            outcome = s['outcome'].get(model, 'missing')
            tries = per_model_attempts.get(model, [])
            if outcome == 'correct_bin':
                cause = ''
            elif s.get('stack_fault'):
                # infrastructure fault during the scene (process died/hung, stack wedged)
                cause = 'stack fault'
            elif s['task_timeout']:
                cause = 'timeout'
            elif outcome == 'wrong_bin':
                cause = 'perception'
            elif not tries:
                cause = 'perception' if model not in ever_seen else 'not attempted'
            elif tries[-1]['success']:
                cause = 'slip/drop'
            else:
                cause = tries[-1]['category']
            objects.append({'seed': s['seed'], 'model': model, 'outcome': outcome,
                            'attempts': len(tries),
                            'first_try': bool(tries) and tries[0]['success']
                            and outcome == 'correct_bin',
                            'cause': cause})

    n_obj = len(objects)
    placed = sum(o['outcome'] == 'correct_bin' for o in objects)
    first = sum(o['first_try'] for o in objects)
    picked = sum(a['picked'] for a in attempts)
    succ = [a for a in attempts if a['success']]
    place_ok = 0
    for a in succ:
        s = next(x for x in scenes if x['seed'] == a['seed'])
        if a['model'] and s['outcome'].get(a['model']) == 'correct_bin':
            place_ok += 1
    per_call = [a['planning_time_s'] / a['planning_attempts'] for a in attempts
                if a['planning_attempts'] > 0]
    xy = [m['xy_error_m'] * 1000 for m in first_dets]
    yaw = [m['yaw_error_deg'] for m in first_dets if m['yaw_error_deg'] is not None]
    hgt = [m['height_error_m'] * 1000 for m in first_dets]
    shape_ok = [m['shape_correct'] for m in first_dets]
    first_logs = [s['detections'][0] for s in scenes if s['detections']]
    missed = sum(len(log['missed']) for log in first_logs)
    spurious = sum(len(log['spurious']) for log in first_logs)
    causes = {c: sum(o['cause'] == c for o in objects) for c in TAXONOMY}
    att_causes = {c: sum(a['category'] == c for a in attempts if not a['success'])
                  for c in TAXONOMY}
    return {
        'faults': sum(bool(s.get('stack_fault')) for s in scenes),
        'escapes': sum(a.get('escapes', 0) for a in attempts),
        'scenes': len(scenes), 'objects': n_obj, 'placed': placed,
        'sort_rate': placed / n_obj if n_obj else float('nan'),
        'sort_ci': wilson(placed, n_obj),
        'first_try': first, 'first_try_rate': first / n_obj if n_obj else float('nan'),
        'scenes_all_sorted': sum(all(o['outcome'] == 'correct_bin' for o in objects
                                     if o['seed'] == s['seed']) for s in scenes),
        'attempts': len(attempts), 'picked': picked,
        'pick_rate': picked / len(attempts) if attempts else float('nan'),
        'place_ok': place_ok, 'place_rate': place_ok / picked if picked else float('nan'),
        'cycle': summary([a['cycle_time_s'] for a in succ]),
        'cycle_wall': summary([a['cycle_wall_time_s'] for a in succ]),
        'planning_per_cycle': summary([a['planning_time_s'] for a in succ]),
        'planning_per_call_ms': summary([1000 * v for v in per_call]),
        'planner_calls_per_cycle': summary([a['planning_attempts'] for a in succ]),
        'perception_ms': summary([1000 * a['perception_time_s'] for a in attempts]),
        'scene_time': summary([s['total_time_s'] for s in scenes if s['total_time_s']]),
        'xy_mm': summary(xy), 'yaw_deg': summary(yaw), 'height_mm': summary(hgt),
        'xy_list': xy, 'yaw_list': yaw,
        'shape_acc': sum(shape_ok) / len(shape_ok) if shape_ok else float('nan'),
        'n_dets': len(first_dets), 'missed': missed, 'spurious': spurious,
        'causes': causes, 'attempt_causes': att_causes,
        'cycle_list': [a['cycle_time_s'] for a in succ],
        'objects_rows': objects, 'attempt_rows': attempts,
    }


def fmt(v, d=1):
    return '–' if v is None or (isinstance(v, float) and math.isnan(v)) else f'{v:.{d}f}'


def apply_annotations(scenes, cond, annotations):
    """Mark annotated scenes as stack faults (in place); return the annotations used."""
    used = []
    by_seed = {s['seed']: s for s in scenes}
    for a in annotations:
        if a['condition'] != cond or a['seed'] not in by_seed:
            continue
        s = by_seed[a['seed']]
        if a.get('stack_fault') and not s.get('stack_fault'):
            s['stack_fault'] = True
            s['fault_reason'] = a['fault_reason']
            used.append(a)
    return used


def write_tables(res, out, annotations=()):
    conds = [c for c in ('perception', 'oracle', 'friction') if c in res] + \
        [c for c in res if c not in ('perception', 'oracle', 'friction')]
    lines = ['# Pick-and-place evaluation (Gazebo Harmonic simulation)', '',
             'Generated by `ros2 run pnp_eval analyze` from `results/raw/*.jsonl`. '
             'Each scene: 4 objects at random collision-free poses (seeded), sorted into '
             '3 colour bins by one `/pnp/run_task` call. Outcomes are checked against '
             'Gazebo ground-truth poses.', '']
    lines += ['| Metric | ' + ' | '.join(conds) + ' |', '|---|' + '---|' * len(conds)]

    def row(name, f):
        lines.append(f'| {name} | ' + ' | '.join(f(res[c]) for c in conds) + ' |')

    row('Condition', lambda r: '')
    lines.pop()
    row('Scenes / objects', lambda r: f"{r['scenes']} / {r['objects']}")
    row('Objects sorted into the correct bin', lambda r: f"{r['placed']}/{r['objects']} = "
        f"**{100 * r['sort_rate']:.1f} %** (95 % CI {100 * r['sort_ci'][0]:.1f}–"
        f"{100 * r['sort_ci'][1]:.1f})")
    row('Sorted on the first attempt', lambda r: f"{100 * r['first_try_rate']:.1f} %")
    row('Scenes fully sorted', lambda r: f"{r['scenes_all_sorted']}/{r['scenes']}")
    row('Pick success (grasp verified, per attempt)',
        lambda r: f"{r['picked']}/{r['attempts']} = {100 * r['pick_rate']:.1f} %")
    row('Place success (in correct bin, per picked attempt)',
        lambda r: f"{r['place_ok']}/{r['picked']} = {100 * r['place_rate']:.1f} %")
    row('Cycle time per placed object, sim s (median / p90)',
        lambda r: f"{fmt(r['cycle']['median'])} / {fmt(r['cycle']['p90'])}")
    row('Cycle time per placed object, wall s (median)',
        lambda r: fmt(r['cycle_wall']['median']))
    row('Planning time per cycle, s (median)',
        lambda r: fmt(r['planning_per_cycle']['median'], 2))
    row('Planning time per planner call, ms (median / p90)',
        lambda r: f"{fmt(r['planning_per_call_ms']['median'], 0)} / "
        f"{fmt(r['planning_per_call_ms']['p90'], 0)}")
    row('Perception service time, ms (median)', lambda r: fmt(r['perception_ms']['median'], 0))
    row('Scene time (all objects), sim s (median)', lambda r: fmt(r['scene_time']['median']))
    row('Escape moves (retreat blocked, backed out unchecked)', lambda r: str(r['escapes']))
    row('Scenes with an infrastructure fault (kept in all rates; stack restarted)',
        lambda r: str(r['faults']))
    lines += ['', '## Pose estimation error (first detection of every scene, vs ground truth)',
              '', '| Metric | ' + ' | '.join(conds) + ' |', '|---|' + '---|' * len(conds)]
    row('Matched detections', lambda r: str(r['n_dets']))
    row('Position error x-y, mm (mean / median / p90 / max)',
        lambda r: ' / '.join(fmt(r['xy_mm'][k]) for k in ('mean', 'median', 'p90', 'max')))
    row('Yaw error (boxes, symmetry-aware), deg (mean / median / p90 / max)',
        lambda r: ' / '.join(fmt(r['yaw_deg'][k]) for k in ('mean', 'median', 'p90', 'max')))
    row('Height error, mm (mean / max)',
        lambda r: f"{fmt(r['height_mm']['mean'])} / {fmt(r['height_mm']['max'])}")
    row('Shape (box / cylinder) correct', lambda r: f"{100 * r['shape_acc']:.1f} %")
    row('Missed / spurious detections', lambda r: f"{r['missed']} / {r['spurious']}")
    lines += ['', '## Failure taxonomy', '',
              'Per object that did not end in its bin (cause of the last failed attempt; '
              'a grasp miss counts as *perception* when the detection used for it was off by '
              '> 12 mm or > 12 deg):', '',
              '| Cause | ' + ' | '.join(conds) + ' |', '|---|' + '---|' * len(conds)]
    for c in TAXONOMY:
        row(c, lambda r, c=c: str(r['causes'][c]))
    lines += ['', 'Per failed attempt (an object can be retried once):', '',
              '| Cause | ' + ' | '.join(conds) + ' |', '|---|' + '---|' * len(conds)]
    for c in TAXONOMY:
        row(c, lambda r, c=c: str(r['attempt_causes'][c]))
    stages = sorted({a['failure_stage'] for r in res.values() for a in r['attempt_rows']
                     if not a['success']})
    lines += ['', 'Failing stage reported by the behaviour tree (per failed attempt):', '',
              '| Stage | ' + ' | '.join(conds) + ' |', '|---|' + '---|' * len(conds)]
    for stg in stages:
        row(f'`{stg}`', lambda r, stg=stg: str(sum(
            not a['success'] and a['failure_stage'] == stg for a in r['attempt_rows'])))
    labels = [f'**{c}** = {CONDITION_LABELS.get(c, c)}' for c in conds]
    lines += ['', 'Conditions: ' + '; '.join(labels) + '.']
    if annotations:
        lines += ['', '## Annotations (results/raw/annotations.json)', '',
                  'Scenes relabelled as infrastructure faults after the run. They stay in '
                  'every rate; only the cause of their unsorted objects changes.', '']
        lines += [f"- {a['condition']} seed {a['seed']}: {a['fault_reason']} "
                  f"(evidence: {a['evidence']})" for a in annotations]
    with open(os.path.join(out, 'metrics.md'), 'w') as f:
        f.write('\n'.join(lines) + '\n')

    keys = ['scenes', 'objects', 'placed', 'sort_rate', 'first_try_rate', 'scenes_all_sorted',
            'attempts', 'picked', 'pick_rate', 'place_ok', 'place_rate', 'shape_acc',
            'missed', 'spurious', 'escapes', 'faults']
    with open(os.path.join(out, 'metrics.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['condition'] + keys + ['sort_ci_lo', 'sort_ci_hi'] +
                   [f'{m}_{s}' for m in ('cycle', 'cycle_wall', 'planning_per_cycle',
                                         'planning_per_call_ms', 'perception_ms', 'xy_mm',
                                         'yaw_deg', 'height_mm')
                    for s in ('mean', 'median', 'p90', 'max')] +
                   [f'cause_{c}' for c in TAXONOMY])
        for c in conds:
            r = res[c]
            w.writerow([c] + [r[k] for k in keys] + list(r['sort_ci']) +
                       [r[m][s] for m in ('cycle', 'cycle_wall', 'planning_per_cycle',
                                          'planning_per_call_ms', 'perception_ms', 'xy_mm',
                                          'yaw_deg', 'height_mm')
                        for s in ('mean', 'median', 'p90', 'max')] +
                       [r['causes'][t] for t in TAXONOMY])
    with open(os.path.join(out, 'per_object.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['condition', 'seed', 'model', 'outcome', 'attempts', 'first_try', 'cause'])
        for c in conds:
            for o in res[c]['objects_rows']:
                w.writerow([c, o['seed'], o['model'], o['outcome'], o['attempts'],
                            int(o['first_try']), o['cause']])
    with open(os.path.join(out, 'attempts.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        cols = ['seed', 'index', 'model', 'target_id', 'success', 'failure_stage', 'category',
                'cycle_time_s', 'cycle_wall_time_s', 'planning_time_s', 'planning_attempts',
                'perception_time_s', 'grasp_candidates', 'feasible_grasps', 'grasps_tried',
                'expected_grasp_width_m', 'measured_grasp_width_m', 'escapes']
        w.writerow(['condition'] + cols + ['xy_error_m', 'yaw_error_deg'])
        for c in conds:
            for a in res[c]['attempt_rows']:
                e = a['pose_error'] or {}
                w.writerow([c] + [a.get(k, '') for k in cols] +
                           [e.get('xy_error_m', ''), e.get('yaw_error_deg', '')])
    return conds


def plot(res, conds, out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    os.makedirs(os.path.join(out, 'plots'), exist_ok=True)
    colors = {'perception': '#2a6fdb', 'oracle': '#7a7a7a', 'friction': '#d9822b'}

    fig, ax = plt.subplots(figsize=(6.4, 3.6))
    for i, c in enumerate(conds):
        r = res[c]
        lo, hi = r['sort_ci']
        ax.bar(i, 100 * r['sort_rate'], color=colors.get(c, '#555'), width=0.6)
        err = [[max(0.0, 100 * (r['sort_rate'] - lo))], [max(0.0, 100 * (hi - r['sort_rate']))]]
        ax.errorbar(i, 100 * r['sort_rate'], yerr=err, color='k', capsize=4)
        ax.text(i, 100 * r['sort_rate'] + 2, f"{100 * r['sort_rate']:.1f} %", ha='center')
    ax.set_xticks(range(len(conds)), conds)
    ax.set_ylabel('objects in correct bin [%]')
    ax.set_ylim(0, 110)
    ax.set_title('Sorting success (95 % Wilson CI)')
    fig.tight_layout()
    fig.savefig(os.path.join(out, 'plots', 'success_rate.png'), dpi=120)
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(6.4, 3.6))
    bottom = [0] * len(conds)
    palette = ['#2a6fdb', '#d9822b', '#c23b3b', '#8e44ad', '#555555', '#e0b000', '#aaaaaa',
               '#2c9c5a']
    for k, cause in enumerate(TAXONOMY):
        vals = [res[c]['causes'][cause] for c in conds]
        if sum(vals) == 0:
            continue
        ax.bar(range(len(conds)), vals, bottom=bottom, label=cause, color=palette[k], width=0.6)
        bottom = [b + v for b, v in zip(bottom, vals)]
    ax.set_xticks(range(len(conds)), conds)
    ax.set_ylabel('objects not sorted')
    ax.set_title('Failure taxonomy (per object)')
    if any(bottom):
        ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(out, 'plots', 'failure_taxonomy.png'), dpi=120)
    plt.close(fig)

    if 'perception' in res and res['perception']['xy_list']:
        r = res['perception']
        fig, axs = plt.subplots(1, 2, figsize=(8, 3.2))
        axs[0].hist(r['xy_list'], bins=30, color='#2a6fdb')
        axs[0].set_xlabel('x-y position error [mm]')
        axs[0].set_ylabel('detections')
        axs[1].hist(r['yaw_list'], bins=30, color='#2a6fdb')
        axs[1].set_xlabel('yaw error, boxes [deg]')
        fig.suptitle('Perception pose error vs Gazebo ground truth (first detection per scene)')
        fig.tight_layout()
        fig.savefig(os.path.join(out, 'plots', 'pose_error.png'), dpi=120)
        plt.close(fig)

    fig, ax = plt.subplots(figsize=(6.4, 3.6))
    data = [res[c]['cycle_list'] for c in conds]
    ax.boxplot(data, showfliers=True)
    ax.set_xticks(range(1, len(conds) + 1), conds)
    ax.set_ylabel('sim seconds')
    ax.set_title('Cycle time per placed object (detect -> retreat from bin)')
    fig.tight_layout()
    fig.savefig(os.path.join(out, 'plots', 'cycle_time.png'), dpi=120)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--raw', default='results/raw')
    ap.add_argument('--out', default='results')
    ap.add_argument('--objects', default=None)
    args = ap.parse_args()
    if args.objects is None:
        from ament_index_python.packages import get_package_share_directory
        args.objects = os.path.join(get_package_share_directory('pnp_description'),
                                    'config', 'objects.yaml')
    cell = sc.load_cell(args.objects)
    os.makedirs(args.out, exist_ok=True)
    res = {}
    annotations, used = [], []
    ann_path = os.path.join(args.raw, 'annotations.json')
    if os.path.exists(ann_path):
        with open(ann_path) as f:
            annotations = json.load(f)
    for path in sorted(glob.glob(os.path.join(args.raw, '*.jsonl'))):
        cond = os.path.splitext(os.path.basename(path))[0]
        with open(path) as f:
            scenes = [json.loads(line) for line in f if line.strip()]
        used += apply_annotations(scenes, cond, annotations)
        res[cond] = analyze_condition(scenes, cell)
    conds = write_tables(res, args.out, used)
    plot(res, conds, args.out)
    for c in conds:
        r = res[c]
        print(f"{c}: {r['placed']}/{r['objects']} sorted ({100 * r['sort_rate']:.1f} %), "
              f"pick {100 * r['pick_rate']:.1f} %, median cycle {r['cycle']['median']:.1f} s")


if __name__ == '__main__':
    main()
