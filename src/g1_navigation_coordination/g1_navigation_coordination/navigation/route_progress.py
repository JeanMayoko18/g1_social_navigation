"""Qualify physical progress after a coordinated Mode-C restart."""

from dataclasses import dataclass
from enum import Enum
from math import hypot, isfinite
from typing import Optional, Sequence

from .path_obstacle import Point2D


class RouteProgress(Enum):
    INSUFFICIENT = "INSUFFICIENT"
    ON_INITIAL_ROUTE = "ON_INITIAL_ROUTE"
    DETOUR_ENGAGED = "DETOUR_ENGAGED"


@dataclass(frozen=True)
class _Projection:
    along_m: float
    distance_m: float
    within_span: bool


def _project(point: Point2D, path: Sequence[Point2D]) -> Optional[_Projection]:
    """Project onto the closest segment of a finite polyline."""
    best = None
    travelled_m = 0.0

    for start, end in zip(path, path[1:]):
        dx = end[0] - start[0]
        dy = end[1] - start[1]
        length_m = hypot(dx, dy)
        if length_m == 0.0:
            continue

        ux = dx / length_m
        uy = dy / length_m
        offset_x = point[0] - start[0]
        offset_y = point[1] - start[1]
        along_m = offset_x * ux + offset_y * uy
        bounded_m = min(length_m, max(0.0, along_m))

        distance_m = hypot(
            offset_x - bounded_m * ux,
            offset_y - bounded_m * uy,
        )
        if best is None or distance_m < best.distance_m:
            best = _Projection(
                along_m=travelled_m + bounded_m,
                distance_m=distance_m,
                within_span=0.0 <= along_m <= length_m,
            )
        travelled_m += length_m

    return best


def classify_route_progress(
    *,
    initial_path: Sequence[Point2D],
    restart_path: Sequence[Point2D],
    restart_position: Point2D,
    current_position: Point2D,
    min_progress_m: float,
    on_route_m: float,
    detour_offset_m: float,
) -> RouteProgress:
    """Compare measured robot motion with the initial and restart routes."""
    thresholds = (min_progress_m, on_route_m, detour_offset_m)
    if not all(isfinite(value) and value > 0.0 for value in thresholds):
        raise ValueError("Route progress thresholds must be finite and positive")
    if detour_offset_m <= on_route_m:
        raise ValueError("detour_offset_m must exceed on_route_m")

    start = _project(restart_position, restart_path)
    current = _project(current_position, restart_path)
    original = _project(current_position, initial_path)
    if start is None or current is None or original is None:
        return RouteProgress.INSUFFICIENT

    # Both robot positions must agree with the same restart plan.
    if max(start.distance_m, current.distance_m) > on_route_m:
        return RouteProgress.INSUFFICIENT
    if not current.within_span or not original.within_span:
        return RouteProgress.INSUFFICIENT

    displacement_m = hypot(
        current_position[0] - restart_position[0],
        current_position[1] - restart_position[1],
    )
    forward_m = current.along_m - start.along_m
    if min(displacement_m, forward_m) < min_progress_m:
        return RouteProgress.INSUFFICIENT

    if original.distance_m <= on_route_m:
        return RouteProgress.ON_INITIAL_ROUTE
    if original.distance_m >= detour_offset_m:
        return RouteProgress.DETOUR_ENGAGED

    return RouteProgress.INSUFFICIENT