"""
Tiny analytic RGB-D renderer for unit tests.

A pinhole camera above a table with upright boxes and cylinders. Ray casting is exact
(slab test for boxes, quadratic for cylinders), so tests can compare estimated poses
against known ground truth without Gazebo.
"""
from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np

COLORS_RGB = {
    'red': (217, 25, 25),
    'green': (25, 178, 38),
    'blue': (25, 51, 217),
}
TABLE_RGB = (140, 115, 90)


@dataclass
class SynthObject:
    color: str
    shape: str            # 'box' | 'cylinder'
    x: float
    y: float
    yaw: float
    size: tuple           # box: (length, width, height); cylinder: (diameter, diameter, height)


def intrinsics(width=640, height=480, hfov=1.047):
    fx = (width / 2.0) / math.tan(hfov / 2.0)
    return np.array([[fx, 0.0, width / 2.0], [0.0, fx, height / 2.0], [0.0, 0.0, 1.0]])


def look_down_pose(x=0.5, y=0.0, z=1.0, tilt=0.0):
    """World <- optical frame transform for a camera above (x, y, z) looking down.

    Optical frame: z forward (down), x right, y down in the image. ``tilt`` rotates the
    camera about the world y axis (positive tilts the view towards +x).
    """
    # optical z -> world -z, optical x -> world -y, optical y -> world -x
    R = np.array([[0.0, -1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
    c, s = math.cos(tilt), math.sin(tilt)
    Ry = np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])
    T = np.eye(4)
    T[:3, :3] = Ry @ R
    T[:3, 3] = (x, y, z)
    return T


def render(objects, K, T_world_cam, width=640, height=480, table_z=0.0,
           depth_noise=0.0, seed=0):
    """Return (rgb uint8 HxWx3, depth float32 HxW [m] along the optical axis)."""
    u, v = np.meshgrid(np.arange(width) + 0.0, np.arange(height) + 0.0)
    d_cam = np.stack(((u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones_like(u)), -1)
    R, o = T_world_cam[:3, :3], T_world_cam[:3, 3]
    d = d_cam @ R.T                                  # world ray directions (z_cam = 1)
    t_best = np.full(u.shape, np.inf)
    rgb = np.zeros((height, width, 3), np.uint8)

    with np.errstate(divide='ignore', invalid='ignore'):
        t_table = (table_z - o[2]) / d[..., 2]
    hit = t_table > 0
    t_best[hit] = t_table[hit]
    rgb[hit] = TABLE_RGB

    for ob in objects:
        h = ob.size[2]
        c, s = math.cos(ob.yaw), math.sin(ob.yaw)
        # ray in object frame (origin at footprint centre on the table)
        ox = (o[0] - ob.x) * c + (o[1] - ob.y) * s
        oy = -(o[0] - ob.x) * s + (o[1] - ob.y) * c
        oz = o[2] - table_z
        dx = d[..., 0] * c + d[..., 1] * s
        dy = -d[..., 0] * s + d[..., 1] * c
        dz = d[..., 2]
        with np.errstate(divide='ignore', invalid='ignore'):
            if ob.shape == 'box':
                hl, hw = ob.size[0] / 2.0, ob.size[1] / 2.0
                tmin = np.full(u.shape, -np.inf)
                tmax = np.full(u.shape, np.inf)
                for oo, dd, lo, hi in ((ox, dx, -hl, hl), (oy, dy, -hw, hw), (oz, dz, 0.0, h)):
                    t1 = (lo - oo) / dd
                    t2 = (hi - oo) / dd
                    tmin = np.maximum(tmin, np.minimum(t1, t2))
                    tmax = np.minimum(tmax, np.maximum(t1, t2))
                t_hit = np.where((tmax >= tmin) & (tmin > 0), tmin, np.inf)
            else:
                r = ob.size[0] / 2.0
                # top cap
                t_cap = (h - oz) / dz
                cap = (t_cap > 0) & ((ox + t_cap * dx) ** 2 + (oy + t_cap * dy) ** 2 <= r * r)
                t_hit = np.where(cap, t_cap, np.inf)
                # side
                a = dx ** 2 + dy ** 2
                b = 2 * (ox * dx + oy * dy)
                cc = ox ** 2 + oy ** 2 - r * r
                disc = b * b - 4 * a * cc
                t_side = (-b - np.sqrt(np.maximum(disc, 0))) / (2 * a)
                zs = oz + t_side * dz
                side = (disc >= 0) & (t_side > 0) & (zs >= 0) & (zs <= h)
                t_hit = np.minimum(t_hit, np.where(side, t_side, np.inf))
        closer = t_hit < t_best
        t_best[closer] = t_hit[closer]
        rgb[closer] = COLORS_RGB[ob.color]

    depth = t_best.astype(np.float32)          # t is the optical-axis depth (z_cam = 1)
    depth[~np.isfinite(depth)] = np.nan
    if depth_noise > 0:
        depth = depth + np.random.default_rng(seed).normal(0, depth_noise, depth.shape)
        depth = depth.astype(np.float32)
    return rgb, depth
