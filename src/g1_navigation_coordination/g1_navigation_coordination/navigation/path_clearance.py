"""Estimate observed coverage of the initial route from finite LiDAR returns."""

from math import floor, ceil, hypot, isfinite, sqrt
from typing import AbstractSet, Optional, Sequence, Set, Tuple

from .path_obstacle import Point2D

import numpy as np

from .resumption import Corridor


def corridor_cells(path, robot_xy, lookahead, width, cell, body_radius):
    """Rasterize the inspected route in odom, excluding the robot interior."""
    required = set()
    remaining = lookahead
    half_diagonal = cell / sqrt(2.0)

    for start, end in zip(path, path[1:]):
        dx = end[0] - start[0]
        dy = end[1] - start[1]
        length = hypot(dx, dy)
        if length == 0.0:
            continue

        take = min(length, remaining)
        ux, uy = dx / length, dy / length
        stop = (start[0] + take * ux, start[1] + take * uy)
        margin = width + half_diagonal

        low = np.floor((np.minimum(start, stop) - margin) / cell).astype(int)
        high = np.floor((np.maximum(start, stop) + margin) / cell).astype(int)

        for i in range(low[0], high[0] + 1):
            for j in range(low[1], high[1] + 1):
                x = (i + 0.5) * cell
                y = (j + 0.5) * cell

                # Exclude only cells entirely inside the configured body radius.
                if hypot(x - robot_xy[0], y - robot_xy[1]) + half_diagonal <= body_radius:
                    continue

                along = (x - start[0]) * ux + (y - start[1]) * uy
                along = min(take, max(0.0, along))
                gap = hypot(x - start[0] - along * ux, y - start[1] - along * uy)
                if gap <= margin:
                    required.add((i, j))

        remaining -= take
        if remaining <= 0.0:
            break

    return required

def required_path_cells(
    path: Sequence[Point2D],
    *,
    lookahead_m: float,
    half_width_m: float,
    cell_size_m: float,
) -> Set[Tuple[int, int]]:
    """Build the fixed odom grid for the initially blocked route."""
    dimensions = (lookahead_m, half_width_m, cell_size_m)
    if any(not isfinite(value) or value <= 0 for value in dimensions):
        raise ValueError("Path and grid dimensions must be finite and positive")

    if len(path) < 2:
        return set()

    if any(not isfinite(x) or not isfinite(y) for x, y in path):
        return set()

    # Build the complete route region once. The robot may still move
    # between opening verification and reaching a confirmed stop.
    return corridor_cells(
        path=path,
        robot_xy=path[0],
        lookahead=lookahead_m,
        width=half_width_m,
        cell=cell_size_m,
        body_radius=0.0,
    )

def required_path_cells(path, robot_xy, lookahead, width, cell, body_radius):
    """Return the cells of the remaining path that require clearance evidence."""
    return corridor_cells(
        path=path,
        robot_xy=robot_xy,
        lookahead=lookahead,
        width=width,
        cell=cell,
        body_radius=body_radius,
    )

def measure_volume(required, origin, hits, cell, z_min, z_max):
    """Classify a finite set of odom cells over the specified height interval.

    origin and hits are expressed in odom at the cloud acquisition time.
    hits contains physical finite returns from one sensor origin.
    """
    origin = np.asarray(origin, dtype=float)
    if not required or not np.isfinite(origin).all() or z_max <= z_min:
        return Corridor.UNKNOWN

    hits = np.asarray(hits, dtype=float).reshape(-1, 3)
    hits = hits[np.isfinite(hits).all(axis=1)]
    if not len(hits):
        return Corridor.UNKNOWN

    layers = ceil((z_max - z_min) / cell)
    height = (z_max - z_min) / layers

    cells = np.asarray(sorted(required))
    low = cells.min(axis=0)
    size = cells.max(axis=0) - low + 1

    required_mask = np.zeros(tuple(size), dtype=bool)
    required_mask[tuple((cells - low).T)] = True
    seen = np.zeros((*size, layers), dtype=bool)

    def voxel_indices(points):
        xy = np.floor(points[:, :2] / cell).astype(int) - low
        z = np.floor((points[:, 2] - z_min) / height).astype(int)
        inside = (
            ((xy >= 0) & (xy < size)).all(axis=1)
            & (z >= 0)
            & (z < layers)
        )
        return xy[inside, 0], xy[inside, 1], z[inside]

    # Measured occupancy takes precedence over any free-space observations.
    i, j, _ = voxel_indices(hits)
    if required_mask[i, j].any():
        return Corridor.BLOCKED

    delta = hits - origin
    ranges = np.linalg.norm(delta, axis=1)

    # Keep one voxel diagonal between free samples and the measured surface.
    end_margin = hypot(sqrt(2.0) * cell, height)
    valid = ranges > end_margin
    if not valid.any():
        return Corridor.UNKNOWN

    directions = delta[valid] / ranges[valid, None]
    limits = ranges[valid] - end_margin

    # Limit ray evaluation to the region containing the inspected corridor.
    far_xy = np.maximum(
        abs(low * cell - origin[:2]),
        abs((low + size) * cell - origin[:2]),
    )
    far_z = max(abs(z_min - origin[2]), abs(z_max - origin[2]))
    far = min(float(limits.max()), hypot(np.linalg.norm(far_xy), far_z))

    step = min(height, cell) / 2.0
    for distance in np.arange(step, far + step, step):
        points = origin + directions[limits >= distance] * distance
        seen[voxel_indices(points)] = True

    if seen[required_mask].all():
        return Corridor.CLEAR

    return Corridor.UNKNOWN