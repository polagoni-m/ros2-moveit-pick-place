"""RGB-D tabletop object segmentation and pose estimation (pure NumPy / OpenCV).

Pipeline (one aligned colour + depth frame -> list of ObjectEstimate):

1. back-project the depth image to 3-D points and transform them into the world frame;
2. keep points inside the work-area ROI;
3. fit the table plane with RANSAC and refine it by least squares (SVD);
4. foreground = points more than ``min_height`` above the plane;
5. classify foreground pixels by colour in HSV and split each colour mask into
   connected components (one component = one object instance);
6. per instance: take the top-face points, fit the minimum-area rectangle and the
   principal axes (PCA) of their x-y footprint, decide box vs cylinder from how much
   of the rectangle the footprint fills, and build a pose (centre + yaw) and size.

Nothing in this module touches ROS, so it is unit-tested on synthetic clouds.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import math

import cv2
import numpy as np


@dataclass
class ColorRange:
    """HSV ranges in OpenCV units (H 0..180, S and V 0..255). Several hue bands allowed."""

    hue_bands: list
    min_sat: int = 110
    min_val: int = 50


DEFAULT_COLORS = {
    'red': ColorRange(hue_bands=[(0, 10), (170, 180)]),
    'green': ColorRange(hue_bands=[(40, 85)]),
    'blue': ColorRange(hue_bands=[(100, 130)]),
}


@dataclass
class SegmentationParams:
    roi_x: tuple = (0.28, 0.75)        # work-area ROI in the world frame [m]
    roi_y: tuple = (-0.30, 0.30)
    roi_z: tuple = (-0.10, 0.40)
    ransac_iterations: int = 150
    ransac_threshold: float = 0.012    # plane inlier distance [m] (~2.5 sigma of depth noise)
    ransac_sample: int = 4000          # points sub-sampled for RANSAC
    min_height: float = 0.015          # foreground: this far above the table plane [m]
    top_band: float = 0.012            # points within this of the top height = top face [m]
    min_pixels: int = 120              # smaller colour components are ignored
    cylinder_fill_max: float = 0.88    # hull_area / rect_area below this -> cylinder
    elongation_min: float = 1.15       # PCA axis ratio above this -> use PCA yaw
    colors: dict = field(default_factory=lambda: dict(DEFAULT_COLORS))
    seed: int = 0


@dataclass
class ObjectEstimate:
    id: str  # noqa: A003
    color: str
    shape: str                 # 'box' | 'cylinder'
    position: np.ndarray       # (3,) world, geometric centre
    yaw: float                 # rad, major axis (0 for cylinders)
    size: np.ndarray           # (3,) length (major), width, height
    num_points: int
    confidence: float
    footprint: np.ndarray = None   # (N, 2) top-face x-y points, for debugging


@dataclass
class Plane:
    normal: np.ndarray   # unit, pointing up (+z)
    d: float             # n . p + d = 0

    def height(self, pts: np.ndarray) -> np.ndarray:
        return pts @ self.normal + self.d


# --------------------------------------------------------------------------- geometry

def backproject(depth: np.ndarray, K: np.ndarray) -> np.ndarray:
    """Depth image [m] -> (H, W, 3) points in the optical frame (NaN where invalid)."""
    h, w = depth.shape
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    u, v = np.meshgrid(np.arange(w, dtype=np.float64), np.arange(h, dtype=np.float64))
    z = depth.astype(np.float64)
    z = np.where(np.isfinite(z) & (z > 0.0), z, np.nan)
    return np.stack(((u - cx) * z / fx, (v - cy) * z / fy, z), axis=-1)


def transform_points(pts: np.ndarray, T: np.ndarray) -> np.ndarray:
    """Apply a 4x4 homogeneous transform to (..., 3) points."""
    return pts @ T[:3, :3].T + T[:3, 3]


def fit_plane_ransac(pts: np.ndarray, iterations: int, threshold: float,
                     rng: np.random.Generator) -> tuple[Plane, np.ndarray]:
    """Robust plane fit. Returns the refined plane and the inlier mask over ``pts``."""
    n_pts = pts.shape[0]
    if n_pts < 3:
        raise ValueError('need at least 3 points for a plane')
    best_inliers, best_count = None, -1
    for _ in range(iterations):
        idx = rng.choice(n_pts, 3, replace=False)
        p0, p1, p2 = pts[idx]
        n = np.cross(p1 - p0, p2 - p0)
        norm = np.linalg.norm(n)
        if norm < 1e-9:
            continue
        n /= norm
        d = -n @ p0
        inliers = np.abs(pts @ n + d) < threshold
        count = int(inliers.sum())
        if count > best_count:
            best_count, best_inliers = count, inliers
    plane = refine_plane(pts[best_inliers])
    for _ in range(2):   # re-select inliers around the refined plane and refit
        inliers = np.abs(plane.height(pts)) < threshold
        plane = refine_plane(pts[inliers])
    inliers = np.abs(plane.height(pts)) < threshold
    return plane, inliers


def refine_plane(pts: np.ndarray) -> Plane:
    """Least-squares plane through ``pts`` (smallest singular vector), normal pointing up."""
    c = pts.mean(axis=0)
    _, _, vt = np.linalg.svd(pts - c, full_matrices=False)
    n = vt[-1]
    if n[2] < 0:
        n = -n
    return Plane(normal=n, d=float(-n @ c))


def wrap_angle(a: float, period: float = 2.0 * math.pi) -> float:
    """Wrap ``a`` into [-period/2, period/2)."""
    return (a + period / 2.0) % period - period / 2.0


def footprint_pose(xy: np.ndarray, cylinder_fill_max: float, elongation_min: float,
                   pad: float = 0.0):
    """Estimate shape, centre, yaw and extents of a top-face footprint.

    Returns (shape, centre_xy, yaw, length, width). ``pad`` (one pixel footprint) is added
    to the extents because a hull through pixel centres is one pixel too small.
    - minimum-area rectangle (rotating calipers) gives extents and a yaw estimate;
    - PCA of the points gives the principal (major) axis, which is used for yaw when
      the footprint is clearly elongated (for near-square footprints the principal
      axes are ill-defined and the rectangle edge direction is used instead);
    - hull area / rectangle area ~ 1 for boxes and ~ pi/4 for discs -> cylinder test.
    """
    pts32 = xy.astype(np.float32)
    (cx, cy), (w, h), angle_deg = cv2.minAreaRect(pts32)
    hull = cv2.convexHull(pts32)
    hull_area = float(cv2.contourArea(hull))
    rect_area = max(float(w * h), 1e-12)
    fill = hull_area / rect_area

    if fill < cylinder_fill_max:
        (ccx, ccy), _ = cv2.minEnclosingCircle(pts32)
        diameter = float(math.sqrt(4.0 * hull_area / math.pi))
        return 'cylinder', np.array([ccx, ccy]), 0.0, diameter + pad, diameter + pad

    # rectangle yaw: direction of the longer side
    rect_yaw = math.radians(angle_deg)
    length, width = float(w), float(h)
    if h > w:
        rect_yaw += math.pi / 2.0
        length, width = float(h), float(w)

    cov = np.cov((xy - xy.mean(axis=0)).T)
    evals, evecs = np.linalg.eigh(cov)
    major = evecs[:, 1]
    ratio = math.sqrt(max(evals[1], 1e-12) / max(evals[0], 1e-12))
    yaw = math.atan2(major[1], major[0]) if ratio > elongation_min else rect_yaw
    yaw = wrap_angle(yaw, math.pi)  # a box is symmetric under 180 deg
    return 'box', np.array([cx, cy]), yaw, length + pad, width + pad


# --------------------------------------------------------------------------- pipeline

def color_masks(rgb: np.ndarray, colors: dict) -> dict:
    """Per-colour boolean masks from an RGB8 image."""
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    hch, sch, vch = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    out = {}
    for name, cr in colors.items():
        m = np.zeros(hch.shape, dtype=bool)
        for lo, hi in cr.hue_bands:
            m |= (hch >= lo) & (hch <= hi)
        out[name] = m & (sch >= cr.min_sat) & (vch >= cr.min_val)
    return out


def detect_objects(rgb: np.ndarray, depth: np.ndarray, K: np.ndarray,
                   T_world_cam: np.ndarray, params: SegmentationParams | None = None):
    """Full pipeline. Returns (list[ObjectEstimate], Plane, debug dict)."""
    p = params or SegmentationParams()
    rng = np.random.default_rng(p.seed)

    pts = transform_points(backproject(depth, K), T_world_cam)     # (H, W, 3) world
    valid = np.all(np.isfinite(pts), axis=-1)
    x, y, z = pts[..., 0], pts[..., 1], pts[..., 2]
    with np.errstate(invalid='ignore'):
        roi = (valid & (x >= p.roi_x[0]) & (x <= p.roi_x[1]) & (y >= p.roi_y[0])
               & (y <= p.roi_y[1]) & (z >= p.roi_z[0]) & (z <= p.roi_z[1]))
    roi_pts = pts[roi]
    if roi_pts.shape[0] < 100:
        return [], None, {'reason': 'too few points in ROI'}

    sample = roi_pts
    if sample.shape[0] > p.ransac_sample:
        sample = roi_pts[rng.choice(roi_pts.shape[0], p.ransac_sample, replace=False)]
    plane, _ = fit_plane_ransac(sample, p.ransac_iterations, p.ransac_threshold, rng)

    height = np.full(depth.shape, np.nan)
    height[roi] = plane.height(roi_pts)
    with np.errstate(invalid='ignore'):
        fg = roi & (height > p.min_height)

    kernel = np.ones((3, 3), np.uint8)
    estimates = []
    for color, cmask in color_masks(rgb, p.colors).items():
        mask = (cmask & fg).astype(np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        n_lab, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
        for lab in range(1, n_lab):
            if stats[lab, cv2.CC_STAT_AREA] < p.min_pixels:
                continue
            sel = labels == lab
            obj_pts = pts[sel]
            obj_h = height[sel]
            # Robust top height: a high percentile is biased upwards by depth noise, so
            # take the median of the points near it (the top face), then select the
            # top-face points symmetrically around that median.
            coarse = float(np.percentile(obj_h, 95))
            near_top = obj_h[obj_h > coarse - 2.0 * p.top_band]
            top = float(np.median(near_top))
            top_sel = np.abs(obj_h - top) < p.top_band
            top_pts = obj_pts[top_sel]
            if top_pts.shape[0] < 20:
                continue
            pixel_size = float(np.nanmedian(depth[sel])) / float(K[0, 0])
            shape, cxy, yaw, length, width = footprint_pose(
                top_pts[:, :2], p.cylinder_fill_max, p.elongation_min, pad=pixel_size)
            # centre: half-way between the top face and the table plane, along the normal
            centre = np.array([cxy[0], cxy[1], 0.0])
            centre[2] = -(plane.normal[0] * cxy[0] + plane.normal[1] * cxy[1] + plane.d) \
                / plane.normal[2]
            centre = centre + plane.normal * (top / 2.0)
            conf = float(min(1.0, top_pts.shape[0] / 300.0))
            estimates.append(ObjectEstimate(
                id='', color=color, shape=shape, position=centre, yaw=yaw,
                size=np.array([length, width, top]), num_points=int(obj_pts.shape[0]),
                confidence=conf, footprint=top_pts[:, :2]))

    # stable ids: colour_k ordered by x then y
    estimates.sort(key=lambda e: (e.color, round(e.position[0], 3), round(e.position[1], 3)))
    counts = {}
    for e in estimates:
        k = counts.get(e.color, 0)
        e.id = f'{e.color}_{k}'
        counts[e.color] = k + 1
    return estimates, plane, {'roi_points': int(roi_pts.shape[0]),
                              'foreground_pixels': int(fg.sum())}


def yaw_error(est_yaw: float, true_yaw: float, symmetry: float) -> float:
    """Smallest absolute yaw difference given the object's rotational symmetry period."""
    return abs(wrap_angle(est_yaw - true_yaw, symmetry))
