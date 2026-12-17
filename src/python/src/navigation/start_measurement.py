"""Measure where the robot actually is, instead of assuming where it was put.

``start_conditions.start_pose`` asserts a pose from geometry -- the corridor
centreline, at the middle of the mat's side -- and the assertion is wrong even
when close: the marked square spans one metre, split into half-metre cells
centred at 1.25 and 1.75, so the assumed 1.5 is the one along-corridor position
the robot can never legally occupy. The localizer's search is local, so it can
never discover an error that size.

The scan already contains the answer: with the chassis aligned, the four
cardinal rays give the distance to the walls ahead, behind and each side --
that IS the position, relative to the corridor. Which side of the mat is
neither knowable nor needed (the track is symmetric under 90 degree rotation,
and the robot declares its own starting section); what matters is how far
along the corridor it stands and how far to the corner.

Measured rationale: ``adr:0053-direction-inference-and-start-pose``.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import TYPE_CHECKING

import numpy as np
from shared.config.constants import RobotSpecs, TrackDimensions
from shared.domain.enums import Direction, Section

from src.config.tuning_helpers import get_tuning
from src.navigation.utils import _wedge_median as _wedge_median_impl

if TYPE_CHECKING:
    from shared.config.navigation_tuning import NavigationTuning

_SECTION_ROTATIONS: tuple[Section, ...] = (Section.SOUTH, Section.EAST, Section.NORTH, Section.WEST)
"""Sections in 90-degree rotation order, starting from the frame poses are built in."""


@dataclass(frozen=True, slots=True)
class MeasuredStart:
    """A starting pose read off the track rather than assumed.

    Attributes:
        x: Position in the declared section's frame (m).
        y: Position in the declared section's frame (m).
        distance_ahead_m: Clear track between the robot and the wall it faces.
            See ``adr:0053-direction-inference-and-start-pose``.
        outer_wall_distance_m: Distance to the outer wall, across the corridor.
        corridor_width_m: Width of the corridor the robot stands in, or ``None``
            when it is level with a corner rather than the inner block and both
            side rays reach outer walls, which measures the mat and not a
            corridor.
    """

    x: float
    y: float
    distance_ahead_m: float
    outer_wall_distance_m: float
    corridor_width_m: float | None


def _wedge_median(
    ranges: np.ndarray,
    angles: np.ndarray,
    center_rad: float,
    half_width_rad: float,
) -> float | None:
    """Median valid LIDAR range in a wedge about ``center_rad``.

    Thin wrapper over :func:`src.navigation.utils._wedge_median` that pins the
    valid-range window to the LIDAR's own physical bounds (see that function's
    docstring for why a median is used).
    """
    return _wedge_median_impl(
        ranges.tolist(),
        angles.tolist(),
        center_rad,
        half_width_rad,
        min_valid_range_m=RobotSpecs.LIDAR_MIN_RANGE,
        max_valid_range_m=RobotSpecs.LIDAR_MAX_RANGE * 0.99,
    )


def _rotate_into(section: Section, x: float, y: float) -> tuple[float, float]:
    """Rotate a pose built in the SOUTH frame into ``section``'s frame.

    A quarter turn about the mat's centre maps each section onto the next, and
    with equal corridors the track is invariant under it -- which is exactly why
    the section is a free choice rather than something to be measured.
    """
    turns = _SECTION_ROTATIONS.index(section)
    for _ in range(turns):
        x, y = TrackDimensions.MAX_COORD - y, x
    return x, y


def measure_start_pose(
    ranges_m: np.ndarray | tuple[float, ...] | list[float],
    angles_rad: np.ndarray | tuple[float, ...] | list[float],
    direction: Direction,
    section: Section = Section.SOUTH,
    closing_tolerance_m: float | None = None,
    tuning: NavigationTuning | None = None,
) -> MeasuredStart | None:
    """Read the robot's pose out of a scan, assuming only its corridor and direction.

    Args:
        ranges_m: LIDAR ranges, already sanitised (no NaN/inf).
        angles_rad: Matching bearings in the robot frame, 0 = forward.
        direction: Inferred travel direction. Needed because it decides which
            way along the corridor "ahead" points, and which side the outer
            wall is on -- clockwise keeps the inner block on the robot's right,
            counterclockwise on its left, so the outer wall is opposite it.
        section: The corridor the robot calls its starting one.
        closing_tolerance_m: How far ``forward + back`` may fall short of the
            mat before the reading is rejected. Opposite rays along a
            corridor must span the mat, so their sum is a free validity
            check -- it needs no knowledge of where the robot is. The margin is
            deliberately generous: a false rejection costs a re-run, and a
            false acceptance costs the round. Defaults to the tuning
            profile's value; see
            ``adr:0053-direction-inference-and-start-pose`` for the sizing.
        tuning: Navigation tuning instance. Defaults to loaded defaults.

    Returns:
        The measured start, or ``None`` when the scan cannot support one --
        a ray with no valid return, or opposite rays that do not span the mat,
        which means something is standing in one of them. ``None`` is a refusal
        to guess, and callers should treat it as "do not race", not as "use the
        old assumption".

    Uses tuning: start_measurement.ray_half_width_deg, CLOSING_TOLERANCE_M
    """
    tuning = get_tuning(tuning)
    ray_half_width_rad = math.radians(tuning.start_measurement.ray_half_width_deg)
    closing_tolerance_m = (
        closing_tolerance_m if closing_tolerance_m is not None else tuning.start_measurement.closing_tolerance_m
    )

    ranges = np.asarray(ranges_m, dtype=float)
    angles = np.asarray(angles_rad, dtype=float)

    forward = _wedge_median(ranges, angles, 0.0, ray_half_width_rad)
    back = _wedge_median(ranges, angles, math.pi, ray_half_width_rad)
    left = _wedge_median(ranges, angles, math.pi / 2, ray_half_width_rad)
    right = _wedge_median(ranges, angles, -math.pi / 2, ray_half_width_rad)
    if forward is None or back is None or left is None or right is None:
        return None

    if abs((forward + back) - TrackDimensions.MAX_COORD) > closing_tolerance_m:
        return None

    # Clockwise travel keeps the inner block to the right, so the outer wall is
    # the left ray; counterclockwise is the mirror of that.
    clockwise = direction is Direction.CLOCKWISE
    outer, inner = (left, right) if clockwise else (right, left)

    # Both side rays reaching outer walls measures the mat across, not a
    # corridor: the robot is level with a corner, past the inner block. Only a
    # sum that falls short of the mat is a corridor width.
    span = outer + inner
    corridor_width = span if span < TrackDimensions.MAX_COORD - closing_tolerance_m else None

    # ``back`` is the distance to the wall behind, so it *is* the along-corridor
    # coordinate when travelling in the axis' positive direction, and the mat
    # less that when travelling against it.
    along = TrackDimensions.MAX_COORD - back if clockwise else back
    x, y = _rotate_into(section, along, outer)
    return MeasuredStart(
        x=x,
        y=y,
        distance_ahead_m=forward,
        outer_wall_distance_m=outer,
        corridor_width_m=corridor_width,
    )
