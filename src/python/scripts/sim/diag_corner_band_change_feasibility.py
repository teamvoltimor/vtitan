r"""Can the chassis change BAND in a corner going forwards, and what does reversing buy?

Decides the operator's proposal (enter the corner aligned, then REVERSE with
the opposite steering angle once fully inside the 1 m x 1 m corner square) with
geometry rather than opinion: every band change demands a radius the chassis
lacks. See ``adr:0088-refuted-config-knobs`` for the priced conclusion.

The three facts it rests on, all from config: the turn radius is a SPEED CURVE
``R(v) = MIN_TURN_RADIUS_INTERCEPT_M + MIN_TURN_RADIUS_SLOPE_S * v`` capped at
``MIN_TURN_RADIUS_CAP_M`` (slower is tighter, so "just crawl" has to be scored
too); a band change is NOT the 0.20 m between division lines (clearance is
half the sign, half the chassis and ``sign_clearance_margin_m`` on each side);
and reversing an Ackermann chassis flips the yaw response, so a reverse arc
adds heading the same way while spending room backwards.

It reports: for a forward-only S-curve the lateral offset is bounded by ``2R``
however long it is, so the first table is arithmetic pass/fail; the second
prices the reverse segment (L/R radians of heading, L bounded by the corner
square).

CAVEAT: the simulator under-rotates during manoeuvres, so a sim A/B would be
biased against this proposal; geometry is not.

Usage::

    VTITAN_HARDWARE_PROFILE=... python scripts/sim/diag_corner_band_change_feasibility.py
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from shared.config.constants import CorridorDimensions, RobotSpecs, TrackDimensions, TrafficSignSpecs

from scripts.common.tables import print_table


def _radius(v: float) -> float:
    """The turn radius the chassis actually achieves at speed ``v``."""
    r = RobotSpecs.MIN_TURN_RADIUS_INTERCEPT_M + RobotSpecs.MIN_TURN_RADIUS_SLOPE_S * abs(v)
    return min(r, RobotSpecs.MIN_TURN_RADIUS_CAP_M)


def _band_change_m(margin_m: float) -> tuple[float, float, float]:
    """Centre-to-centre lateral shift for the worst legal sign pair.

    Returns ``(inner_centre, outer_centre, shift)``. Passing a sign that stands
    on the near division line means clearing it on the WALL side; passing one on
    the far line means clearing it on the far side. Half the sign, half the
    chassis and the router's margin stack on both.
    """
    near, far = CorridorDimensions.DIVISION_OUTER, CorridorDimensions.DIVISION_INNER
    stack = TrafficSignSpecs.WIDTH / 2.0 + RobotSpecs.WIDTH / 2.0 + margin_m
    inner_centre = near - stack
    outer_centre = far + stack
    return inner_centre, outer_centre, outer_centre - inner_centre


def _s_curve(shift: float, radius: float) -> tuple[float, float] | None:
    """Longitudinal run and arc angle for a two-arc lane change, or None if impossible.

    Two opposite arcs of the same radius give ``lateral = 2R(1 - cos phi)`` and
    ``longitudinal = 2R sin phi``. Lateral is therefore bounded by ``2R`` no
    matter how much room there is, which is the whole point: this is a hard
    ceiling, not a tuning limit.
    """
    if shift > 2.0 * radius:
        return None
    phi = math.acos(1.0 - shift / (2.0 * radius))
    return 2.0 * radius * math.sin(phi), math.degrees(phi)


def main() -> int:
    """Print the forward-only ceiling, then what a reverse segment adds."""
    margin = 0.10  # sign_router.sign_clearance_margin_m
    inner, outer, shift = _band_change_m(margin)
    corner = TrackDimensions.CORNER_MAX - TrackDimensions.CORNER_MIN

    print("GEOMETRY")
    print(f"  chassis            {RobotSpecs.LENGTH:.3f} x {RobotSpecs.WIDTH:.3f} m")
    print(f"  corner free square {corner:.2f} x {corner:.2f} m")
    print(f"  division lines     {CorridorDimensions.DIVISION_OUTER} / {CorridorDimensions.DIVISION_INNER}")
    print(
        f"  clearance stack    sign/2 + chassis/2 + margin = "
        f"{TrafficSignSpecs.WIDTH / 2:.3f} + {RobotSpecs.WIDTH / 2:.3f} + {margin:.3f}"
    )
    print(f"  centre must be at  <= {inner:.3f} (pass near sign wall-side) or >= {outer:.3f} (pass far sign outside)")
    print(f"  WORST BAND CHANGE  {shift:.3f} m of lateral shift")
    print()

    print("FORWARD-ONLY S-CURVE -- lateral is bounded by 2R at ANY length")
    rows = []
    for v in (0.05, 0.10, 0.15, 0.20, 0.30, 0.40, 0.58):
        r = _radius(v)
        fits = _s_curve(shift, r)
        rows.append(
            [
                f"{v:.2f}",
                f"{r:.3f}",
                f"{2 * r:.3f}",
                "YES" if fits else "IMPOSSIBLE",
                f"{fits[0]:.3f}" if fits else "-",
                f"{fits[1]:.0f}" if fits else "-",
            ]
        )
    print_table(rows, ["speed m/s", "R(v)", "max lateral 2R", "reaches?", "long. run m", "arc deg"])
    print()

    print("REVERSE SEGMENT -- heading bought by backing L metres at R(v)")
    print(f"  the corner square bounds L; a {RobotSpecs.LENGTH:.2f} m chassis fully inside")
    print(f"  {corner:.2f} m leaves about {corner - RobotSpecs.LENGTH:.2f} m of straight-line room,")
    print("  and a reverse ARC uses the diagonal, so L is generous rather than tight.")
    rows = []
    for v in (0.05, 0.10, 0.15, 0.20):
        r = _radius(v)
        rows.append(
            [
                f"{v:.2f}",
                f"{r:.3f}",
                *[f"{math.degrees(length / r):.0f}" for length in (0.15, 0.25, 0.35, 0.50)],
            ]
        )
    print_table(
        rows,
        ["speed m/s", "R(v)", "L=0.15", "L=0.25", "L=0.35", "L=0.50"],
    )
    print("  (columns are degrees of heading gained, per reverse segment)")
    print()
    print(
        "READ IT LIKE THIS: if the forward table says IMPOSSIBLE at every speed whose\n"
        "radius the corner can contain, the band change cannot be tuned into existence\n"
        "and a reverse segment is not an optimisation but the only primitive that reaches.\n"
        "The simulator under-rotates 40-50% during manoeuvres, so it is biased AGAINST\n"
        "this proposal; a sim A/B that says no would not be evidence."
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
