"""Scene randomisation and outcome classification (pure Python, unit-tested)."""
from __future__ import annotations

import math
import random

import yaml


def load_cell(path: str) -> dict:
    with open(path) as f:
        return yaml.safe_load(f)


def footprint_radius(spec: dict) -> float:
    """Radius of the circle enclosing the object's footprint."""
    sx, sy = spec['size'][0], spec['size'][1]
    return 0.5 * math.hypot(sx, sy) if spec['shape'] == 'box' else 0.5 * sx


def sample_scene(seed: int, cell: dict, max_tries: int = 10000) -> dict:
    """Random non-overlapping poses for every object in the catalogue.

    Positions are uniform in the spawn region, yaw uniform in [-pi, pi); centres keep at
    least ``min_separation`` apart and the enclosing circles stay 1 cm apart, so the
    layout is always collision-free but can be tight enough to block some grasps.
    Returns {model_name: (x, y, z, yaw)} with z = half the object height (resting).
    """
    rng = random.Random(seed)
    region = cell['spawn_region']
    names = sorted(cell['objects'])
    for _ in range(max_tries):
        placed = {}
        ok = True
        for name in names:
            spec = cell['objects'][name]
            r = footprint_radius(spec)
            for _ in range(200):
                x = rng.uniform(*region['x'])
                y = rng.uniform(*region['y'])
                clash = False
                for other, (ox, oy, _, _) in placed.items():
                    d = math.hypot(x - ox, y - oy)
                    if d < region['min_separation'] or \
                            d < r + footprint_radius(cell['objects'][other]) + 0.01:
                        clash = True
                        break
                if not clash:
                    break
            else:
                ok = False
                break
            yaw = rng.uniform(-math.pi, math.pi) if spec['shape'] == 'box' else 0.0
            placed[name] = (x, y, spec['size'][2] / 2.0, yaw)
        if ok:
            return placed
    raise RuntimeError('could not sample a collision-free scene')


def classify_final(name: str, pose: tuple, cell: dict) -> str:
    """Where an object ended up: correct_bin | wrong_bin | table | dropped."""
    x, y, z = pose[:3]
    color = cell['objects'][name]['color']
    for bin_color, b in cell['bins'].items():
        half = b['inner_size'] / 2.0 + 0.005
        if abs(x - b['center'][0]) <= half and abs(y - b['center'][1]) <= half \
                and z < b['wall_height'] + 0.05:
            return 'correct_bin' if bin_color == color else 'wrong_bin'
    if z < -0.05 or abs(y) > 0.7 or x > 0.85 or x < -0.35:
        return 'dropped'
    if z > 0.2:
        return 'held'
    return 'table'


def yaw_symmetry(spec: dict) -> float | None:
    """Rotational symmetry period of the footprint (None = rotationally symmetric)."""
    if spec['shape'] == 'cylinder':
        return None
    sx, sy = spec['size'][0], spec['size'][1]
    return math.pi / 2.0 if abs(sx - sy) < 1e-6 else math.pi


def wrap(a: float, period: float) -> float:
    return (a + period / 2.0) % period - period / 2.0


def match_detections(detections: list, gt: dict, cell: dict, max_dist: float = 0.05):
    """Match detections to ground-truth objects of the same colour (greedy, nearest first).

    ``detections``: list of dicts {id, color, shape, x, y, z, yaw, size}
    ``gt``: {model_name: (x, y, z, yaw)} for objects that should be visible.
    Returns (matches, missed, spurious) where each match is a dict of errors.
    """
    pairs = []
    for i, d in enumerate(detections):
        for name, (x, y, z, _) in gt.items():
            if cell['objects'][name]['color'] != d['color']:
                continue
            dist = math.hypot(d['x'] - x, d['y'] - y)
            if dist <= max_dist:
                pairs.append((dist, i, name))
    pairs.sort()
    used_d, used_g, matches = set(), set(), []
    for dist, i, name in pairs:
        if i in used_d or name in used_g:
            continue
        used_d.add(i)
        used_g.add(name)
        d, (x, y, z, yaw) = detections[i], gt[name]
        spec = cell['objects'][name]
        sym = yaw_symmetry(spec)
        matches.append({
            'model': name, 'detection': d['id'],
            'xy_error_m': dist,
            'z_error_m': abs(d['z'] - z),
            'yaw_error_deg': None if sym is None else abs(math.degrees(wrap(d['yaw'] - yaw, sym))),
            'shape_correct': d['shape'] == spec['shape'],
            'height_error_m': abs(d['size'][2] - spec['size'][2]),
        })
    missed = sorted(set(gt) - used_g)
    spurious = [detections[i]['id'] for i in range(len(detections)) if i not in used_d]
    return matches, missed, spurious


def scene_fault(res, probe, held: bool, on_table: list) -> str | None:
    """Infrastructure fault of one evaluated scene, or None (pure function, unit-tested).

    ``res``: the /pnp/run_task response (None = timed out); ``probe``: the detection
    health-check response after the run (None = service dead or not answering);
    ``held``: some object is still welded to the hand; ``on_table``: objects left on the table.
    A task that ends with success=false (e.g. detection failed three times in a row) is a
    fault too: the run was aborted, not finished.
    """
    if res is None:
        return 'run_task timed out'
    if not res.success:
        return f'task aborted ({res.message})'
    if probe is None:
        return 'detection service dead or not answering after the run'
    if not probe.success:
        return f'detection failing after the run ({probe.message})'
    if held:
        return 'an object is still welded to the hand after the run (detach lost)'
    if not res.attempts and on_table:
        return 'task made no attempt with objects on the table (stack wedged)'
    return None


FAILURE_CATEGORY = {
    'grasp_generation': 'planning',
    'plan_pregrasp': 'planning',
    'approach': 'planning',
    'retreat': 'planning',
    'plan_place': 'planning',
    'place_lower': 'planning',
    'move_named': 'planning',
    'grasp_empty': 'grasp',
    'grasp_width': 'grasp',
    'attach': 'grasp',
    'gripper': 'grasp',
    'release': 'other',
    'timeout': 'timeout',
}


def categorize_attempt(stage: str, pose_error: dict | None,
                       xy_tol: float = 0.012, yaw_tol_deg: float = 12.0) -> str:
    """Map a failing stage to the failure taxonomy.

    A grasp that closes on nothing / the wrong width is blamed on perception when the
    detection used for it was measurably off (xy error > xy_tol or yaw error > yaw_tol),
    otherwise on grasping itself.
    """
    cat = FAILURE_CATEGORY.get(stage, 'other')
    if cat == 'grasp' and pose_error is not None:
        yaw_bad = pose_error.get('yaw_error_deg') is not None and \
            pose_error['yaw_error_deg'] > yaw_tol_deg
        if pose_error['xy_error_m'] > xy_tol or yaw_bad:
            return 'perception'
    return cat
