"""Estimate upright carton poses from instance masks and calibrated RGB-D."""

from math import atan2, pi

import cv2
import numpy as np


class Carton:
    def __init__(self, name, center, yaw, dimensions, top):
        self.name = name
        self.center = center
        self.yaw = yaw
        self.dimensions = dimensions
        self.top = top

    def to_dict(self):
        return {
            'name': self.name,
            'center': self.center,
            'yaw': self.yaw,
            'dimensions': self.dimensions,
            'top': self.top,
        }


def depth_points(depth, camera_matrix, world_from_camera):
    depth = np.asarray(depth, dtype=np.float32)
    matrix = np.asarray(camera_matrix, dtype=np.float64).reshape(3, 3)
    transform = np.asarray(world_from_camera, dtype=np.float64)
    if depth.ndim != 2 or transform.shape != (4, 4):
        raise ValueError('Expected a depth image in metres and a 4x4 transform.')
    if not np.isfinite(matrix).all() or matrix[0, 0] <= 0 or matrix[1, 1] <= 0:
        raise ValueError('Camera intrinsics are invalid.')
    rows, columns = np.indices(depth.shape, dtype=np.float32)
    pixels = np.stack((columns, rows), axis=-1).reshape(-1, 1, 2)
    normalized = cv2.undistortPoints(pixels, matrix, None).reshape(*depth.shape, 2)
    rays = np.concatenate((normalized, np.ones((*depth.shape, 1))), axis=-1)
    points = rays * np.where(depth > 0, depth, np.nan)[..., None]
    return points @ transform[:3, :3].T + transform[:3, 3]


def estimate_carton(name, mask, points, dimensions, tolerance=0.035):
    mask = np.asarray(mask, dtype=bool)
    if mask.shape != points.shape[:2]:
        raise ValueError('Mask and depth must have the same image dimensions.')
    valid = points[mask & np.isfinite(points).all(axis=2)]
    if len(valid) < 30:
        raise ValueError('Insufficient valid depth inside the instance mask.')
    top = float(np.percentile(valid[:, 2], 95))
    surface = valid[np.abs(valid[:, 2] - top) < 0.015]
    if len(surface) < 30:
        raise ValueError('No usable horizontal top surface.')
    rectangle = cv2.minAreaRect(surface[:, :2].astype(np.float32))
    corners = cv2.boxPoints(rectangle)
    edges = np.roll(corners, -1, axis=0) - corners
    lengths = np.linalg.norm(edges, axis=1)
    observed = sorted(rectangle[1])
    expected = sorted(dimensions[:2])
    if any(abs(a-b) > tolerance for a, b in zip(observed, expected)):
        raise ValueError(f'Visible top size {observed} does not match carton footprint {expected}.')
    short_edge = edges[int(np.argmin(lengths))]
    yaw = atan2(float(short_edge[1]), float(short_edge[0])) % pi
    x, y = rectangle[0]
    return Carton(name, (float(x), float(y), top - dimensions[2]/2),
                  yaw, tuple(dimensions), top)


def depth_masks(points, source_pallet, minimum_pixels=50):
    """Offline baseline for separated, horizontal carton tops; not a learned model."""
    x, y, z = np.moveaxis(points, 2, 0)
    center, size = source_pallet['position'], source_pallet['size']
    region = (np.isfinite(points).all(axis=2)
              & (np.abs(x-center[0]) < size[0]/2)
              & (np.abs(y-center[1]) < size[1]/2)
              & (z > center[2]+size[2]/2+0.08))
    levels = np.round(np.where(region, z, 0) / 0.02).astype(np.int32)
    masks = []
    for level in np.unique(levels[region]):
        count, components, stats, _ = cv2.connectedComponentsWithStats(
            ((levels == level) & region).astype(np.uint8), connectivity=8)
        for label in range(1, count):
            if stats[label, cv2.CC_STAT_AREA] >= minimum_pixels:
                masks.append(components == label)
    return masks


def highest_cartons(cartons):
    if not cartons:
        return []
    height = max(c.top for c in cartons)
    return [c for c in cartons if c.top >= height - 0.025]
