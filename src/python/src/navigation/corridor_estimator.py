"""Estimate corridor widths from LIDAR alone, without being told the layout.

Every other part of navigation is handed ``metadata["corridor_widths"]`` --
the path is built from it and the localizer matches against a wall model built
from it. That is only legitimate if someone measured the mat first, and WRO
places the inner walls randomly before each round.

This exploits the one guarantee the rules give: each corridor is either 0.6 m
or 1.0 m, so the robot never measures a width, only decides between two. The
LIDAR sits at the chassis centre, so left range plus right range spans wall to
wall wherever the robot is. Two gates keep bad readings out: ALIGNMENT (side
rays only span the corridor when roughly parallel) and PLAUSIBILITY (at a
corner the inward ray runs off down the next corridor).

Unknown corridors report ``NARROW`` rather than ``None``, the *safe*
assumption: planning 1.0 m as 0.6 m keeps the path nearer the outer wall and
inside the true corridor, while the converse puts it 0.15 m from the inner
block face -- closer than the chassis half-diagonal (0.180 m). See
``adr:0057-blind-corridor-follower-and-width``.
"""

from __future__ import annotations

import math
from typing import TYPE_CHECKING

from shared.config.constants import CorridorDimensions
from shared.domain.enums import Direction, Section
from shared.domain.models import CorridorWidthMeasurement

from src.config.tuning_helpers import get_tuning
from src.navigation.race_tracker import TRAVEL_DIRS
from src.navigation.utils import _nearest_ray, axis_offset_rad

if TYPE_CHECKING:
    from collections.abc import Sequence

    from shared.config.navigation_tuning import NavigationTuning


def measure_corridor_width(
    ranges_m: Sequence[float],
    angles_rad: Sequence[float],
    yaw: float,
    tuning: NavigationTuning | None = None,
) -> CorridorWidthMeasurement | None:
    """Wall-to-wall width through the robot, or ``None`` if this scan can't say.

    Args:
        ranges_m: LIDAR ranges.
        angles_rad: Matching robot-frame bearings (0 = forward).
        yaw: Current heading (radians, world frame).
        tuning: Navigation tuning instance. Defaults to the default tuning profile.

    Returns:
        CorridorWidthMeasurement with plausibility and alignment flags, or
        ``None`` when the chassis is too far off the corridor axis or the
        total is not physically plausible.

    Uses tuning: corridor_estimator.plausible_width_margin_m
    """
    tuning = get_tuning(tuning)
    margin = tuning.corridor_estimator.plausible_width_margin_m
    min_plausible_width = CorridorDimensions.NARROW - margin
    max_plausible_width = CorridorDimensions.WIDE + margin

    # Heading error against the nearest track axis; corridors always run along one.
    axis_error = axis_offset_rad(yaw)
    is_aligned = abs(axis_error) <= tuning.direction_estimator.alignment_tolerance_rad

    left = _nearest_ray(ranges_m, angles_rad, math.pi / 2)
    right = _nearest_ray(ranges_m, angles_rad, -math.pi / 2)
    width = (left + right) * math.cos(axis_error) if is_aligned else 0.0
    is_plausible = min_plausible_width < width < max_plausible_width

    if is_aligned and is_plausible:
        return CorridorWidthMeasurement(
            width_m=width,
            is_plausible=True,
            is_aligned=True,
            alignment_error_rad=abs(axis_error),
            side_range_left_m=left,
            side_range_right_m=right,
        )
    return None


def classify_width(width_m: float, tuning: NavigationTuning | None = None) -> float:
    """Snap a raw measurement to whichever of the two legal widths it is.

    Uses tuning: corridor_estimator.decision_boundary_m
    """
    boundary = get_tuning(tuning).corridor_estimator.decision_boundary_m
    return CorridorDimensions.NARROW if width_m < boundary else CorridorDimensions.WIDE


def section_from_heading(yaw: float, direction: Direction) -> Section:
    """Which corridor the robot is in, from heading alone.

    On a rectangular loop driven in a known direction, each section is
    travelled along a different bearing — south-bound on the east side going
    clockwise, north-bound on the west side, and so on — so the four
    (section, direction) travel vectors are all distinct. Snapping the IMU
    heading to the nearest axis therefore identifies the corridor outright.

    This deliberately avoids using the position estimate. Attributing a width
    measurement via position is circular: the position comes from matching
    against a wall model built from the widths being estimated, so a wrong
    belief mis-attributes the reading that would have corrected it, and the
    error locks in. Heading breaks that loop — it comes from the IMU and owes
    nothing to the map.

    Args:
        yaw: Heading in radians, world frame (0 = +x).
        direction: Travel direction for this round, chosen before the start.
    """
    heading = (math.cos(yaw), math.sin(yaw))
    return max(
        (s for (s, d) in TRAVEL_DIRS if d == direction),
        key=lambda s: heading[0] * TRAVEL_DIRS[(s, direction)].nx + heading[1] * TRAVEL_DIRS[(s, direction)].ny,
    )


class CorridorWidthEstimator:
    """Running per-section estimate of the track layout, from LIDAR only.

Starts from ``assumed_width`` and re-classifies each corridor only after
repeated agreeing observations. The default prior is narrow, the safe one for
the Open Challenge (corridors are independently 60 or 100 cm). The Obstacles
Challenge is not that round: its corridors are all 100 cm by rule, so assuming
narrow there is known wrong for every corridor -- a blind turn into a sign
before ``_MIN_SAMPLES`` accumulate is a real collision (see
``adr:0057-blind-corridor-follower-and-width``).

This changes where the estimator starts, not whether it measures -- unless
``fixed=True``: for a challenge whose width is a known constant, a sign- or
pillar-hugging ray must not vote it falsely narrow. ``fixed`` keeps every
other behaviour and only stops ``observe_measurement`` from changing
``widths``.
    """

    def __init__(
        self,
        min_samples: int | None = None,
        assumed_width: float = CorridorDimensions.NARROW,
        tuning: NavigationTuning | None = None,
        *,
        fixed: bool = False,
    ) -> None:
        resolved_tuning = get_tuning(tuning)
        if min_samples is None:
            min_samples = resolved_tuning.corridor_estimator.min_samples
        self._min_samples = min_samples
        self._decision_boundary = resolved_tuning.corridor_estimator.decision_boundary_m
        self._fixed = fixed
        self._widths: dict[Section, float] = dict.fromkeys(Section, assumed_width)
        self._observed: set[Section] = set()
        self._votes: dict[Section, list[int]] = {s: [0, 0] for s in Section}
        """Per section, ``[narrow_votes, wide_votes]``."""

    @property
    def widths(self) -> dict[Section, float]:
        """Current best estimate for every section (metres)."""
        return dict(self._widths)

    @property
    def observed_sections(self) -> set[Section]:
        """Sections that have been confirmed at least once, rather than assumed."""
        return set(self._observed)

    @property
    def is_complete(self) -> bool:
        """True once every corridor has been measured rather than assumed."""
        return len(self._observed) == len(Section)

    def observe(
        self,
        section: Section,
        ranges_m: Sequence[float],
        angles_rad: Sequence[float],
        yaw: float,
    ) -> bool:
        """Fold one scan into the estimate for ``section``.

        Returns:
            ``True`` if this observation changed the estimate, so the caller
            knows to replan against the new layout.
        """
        m = measure_corridor_width(ranges_m, angles_rad, yaw)
        if m is None:
            return False
        return self.observe_measurement(section, m.width_m)

    def observe_measurement(self, section: Section, measured: float) -> bool:
        """Fold in a width already measured by :func:`measure_corridor_width`.

        Separate from :meth:`observe` so a reading can be taken before it can
        be attributed. A blind round infers its travel direction after it has
        started driving, and attribution needs that direction, so the scans
        from before it settles would otherwise be discarded -- which throws
        away the cleanest readings of the starting corridor and leaves the
        first surviving ones to be taken at a corner, where the side rays span
        the *next* corridor. Buffer the measurements, replay them here once the
        direction is known.
        """
        if self._fixed:
            return False

        votes = self._votes[section]
        votes[1 if measured >= self._decision_boundary else 0] += 1
        if sum(votes) < self._min_samples:
            return False

        verdict = CorridorDimensions.WIDE if votes[1] > votes[0] else CorridorDimensions.NARROW
        self._observed.add(section)
        if math.isclose(self._widths[section], verdict):
            return False
        self._widths[section] = verdict
        return True
