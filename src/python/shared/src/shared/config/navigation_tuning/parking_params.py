"""Parallel-parking maneuver tuning group.

Fields are inherited from the generated DTO
(:mod:`shared.config.generated.navigation.parking.parking_schema`). This module
adds only derived behaviour; every field value comes from the checked-in TOML.
"""

from __future__ import annotations

from shared.config.generated.navigation.parking.parking_schema import (
    NavigationParkingParking,
)


class ParkingParams(NavigationParkingParking):
    """Parallel-parking maneuver parameters.

    Attributes (inherited from the generated DTO):
        parallel_tolerance_m: WRO rule max allowed wheel-to-wall distance
            difference (m) for "parallel" parking.
        pos_reach_dist_m: Distance (m) threshold for "reached staging
            position."
        default_max_frames: Max control ticks before the parking maneuver
            gives up (20s @ 20Hz by default).
        saturated_steer_threshold: Normalized steering magnitude counted as
            "at physical lock."
        saturation_stuck_ticks: Consecutive ticks of saturated steering
            before triggering a reverse-reorient.
        speed: Constant driving speed (m/s) during the parking maneuver.
        min_lookahead_dist_m: Floor distance (m) to avoid near-zero-distance
            curvature blow-up in pure pursuit.
        wall_standoff_m: Closest the chassis footprint may approach the
            field wall backing the parking lot.
        marker_standoff_m: Closest the chassis footprint may approach a
            parking-bay marker fin.
        attempt_after_final_lap: Whether to pursue the parking bay once the
            final lap is counted. ``False`` stops in the finish section
            instead.
        derive_lot_from_in_bay_start: Build the parking lot from the START
            POSE when metadata carries none.
    """

    # Why the parking lot is derived from the start pose, and why pursuing
    # the bay is off by default: docs/nav-parking.md.
