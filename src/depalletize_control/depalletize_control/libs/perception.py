"""Fit known-size cartons resting on a horizontal face, in world metres."""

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
        self.clearance = 0.0

    def to_dict(self):
        return {
            'name': self.name,
            'center': self.center,
            'yaw': self.yaw,
            'dimensions': self.dimensions,
            'top': self.top,
            'top_center': (*self.center[:2], self.top),
            'clearance': self.clearance,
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


def top_surface(mask, points):
    """Horizontal RANSAC: a single world Z defines each plane hypothesis."""
    if mask.shape != points.shape[:2]:
        raise ValueError('Mask and depth must have the same image dimensions.')
    z = points[:, :, 2]
    valid = mask.astype(bool) & np.isfinite(points).all(axis=2)
    heights = z[valid]
    if len(heights) < 30:
        raise ValueError('Insufficient valid depth inside the instance mask.')
    samples = np.random.default_rng(42).choice(heights, 64)
    level = max(samples, key=lambda h: np.count_nonzero(np.abs(heights - h) < 0.005))
    inliers = valid & (np.abs(z - level) < 0.005)
    _, labels, stats, _ = cv2.connectedComponentsWithStats(inliers.astype(np.uint8))
    largest = 1 + np.argmax(stats[1:, cv2.CC_STAT_AREA])
    if stats[largest, cv2.CC_STAT_AREA] < 30:
        raise ValueError('No usable horizontal surface.')
    return labels == largest


def estimate_carton(name, mask, points, dimensions, tolerance=0.035, *, upright=False):
    """Fit a connected top-surface mask. Dimensions follow short edge, long edge, height."""
    surface = points[mask]
    if len(surface) < 30:
        raise ValueError('Insufficient surface points.')
    top = float(np.median(surface[:, 2]))
    rectangle = cv2.minAreaRect(surface[:, :2].astype(np.float32))
    corners = cv2.boxPoints(rectangle)
    edges = np.roll(corners, -1, axis=0) - corners
    lengths = np.linalg.norm(edges, axis=1)
    observed = sorted(rectangle[1])
    a, b, c = sorted(dimensions)
    faces = [(a, b, c), (a, c, b), (b, c, a)]
    if upright:
        # Two touching upright cartons can mimic one 300 x 400 mm face in depth.
        faces = [(*sorted(dimensions[:2]), dimensions[2])]
    dimensions = min(faces, key=lambda face: np.linalg.norm(np.subtract(observed, face[:2])))
    if np.linalg.norm(np.subtract(observed, dimensions[:2])) > tolerance:
        raise ValueError(f'Visible top size {observed} does not match a carton face.')
    # Both rectangles measure distances between pixel centres. Their area ratio
    # gives square metres per pixel for the fixed overhead camera.
    pixels = cv2.findNonZero(mask.astype(np.uint8))
    pixel_area = np.prod(cv2.minAreaRect(pixels)[1])
    coverage = len(surface) * np.prod(observed) / (pixel_area * np.prod(dimensions[:2]))
    if coverage < 0.78:
        raise ValueError('Too little of the expected top face is visible.')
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


def clearance(surface, anchor, scale, offset):
    """Inscribed radius at the proposed centre, including crop edges and holes."""
    x, y = anchor
    padded = np.pad(surface.astype(np.uint8), 1)
    distance = cv2.distanceTransform(padded, cv2.DIST_L2, cv2.DIST_MASK_PRECISE)
    # Subtract a pixel for the boundary and account for rounding to the anchor.
    return max(0.0, (float(distance[y+1, x+1]) - 1) * scale - float(offset))
