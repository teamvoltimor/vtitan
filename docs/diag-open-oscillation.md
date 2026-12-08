Diagnostic: Open zig-zag

Is the Open zig-zag a CONTROL limit cycle, a PATH that moves, or a corner the chassis runs wide?

The Open rounds run on a track with a ~1.00 m corridor and the car visibly
snakes down the straights. This script characterises that snake and attributes
it. It exists to defeat SIX naive reads, each of which was tried and failed
first:

1. "``crosstrack_error_m`` oscillates, count its zero crossings."  It has none,
   ever. ``track_geometry.cross_track_error`` returns
   ``project_onto_path(...).distance_m``, UNSIGNED, and its own docstring says
   so. Sign changes on it are identically zero and mean nothing. The sign is
   RECONSTRUCTED here (see 3) and the reconstruction is VALIDATED against the
   published magnitude before any of it is believed.

2. "Mean |crosstrack| is small, so it drifts."  A mean cannot separate a steady
   bias (parked off-centre, harmless) from an oscillation (crossing the
   centreline repeatedly, expensive). The discriminating statistics are the
   ZERO-CROSSING RATE and the spatial WAVELENGTH, measured against PATH
   DISTANCE and not time -- a slower car oscillating at the same spatial
   wavelength shows a lower temporal frequency and looks cured when nothing
   changed. Both are reported, plus the temporal period, so the two views can
   be reconciled instead of one silently standing in for the other.

3. "Segment the straights with ``path_turn_ahead_rad < 0.10``."  That leaves
   almost nothing: the corner preview is armed over most of the lap, so the
   "straight" set collapses to a handful of ticks -- and with it the travel
   axis, which then comes out of a garbage chord. Straights are segmented on
   HEADING instead: contiguous ticks whose ``pose_yaw`` is within a tolerance
   of an axis. The lateral coordinate is then a WORLD axis, and the path's own
   lateral is the median of ``steer_target`` over the segment (target points lie
   on the planned path; the Open Challenge has no sign router, so no deformation
   can move them).

4. "The car wobbles" does not say WHICH loop wobbles. The same projection
   separates them: on a straight the planned path's lateral coordinate is
   CONSTANT, so a target residual comparable to the pose residual means
   target/path selection is the oscillator, while a target residual near zero
   means the path is stationary and the chassis is limit-cycling on it.

5. "Differentiate the gyro for the achieved turn radius."  ``/imu/data``
   ``angular_velocity`` is IDENTICALLY ZERO in these bags -- the BNO08x runs in
   UART-RVC mode, which publishes orientation only. A radius computed that way
   comes out infinite and nothing raises. Differentiating ``pose_yaw`` instead
   does not rescue it either: per-tick pose yaw noise does not separate a
   straight from a corner. So the achieved radius is measured here over a WHOLE
   CORNER instead: total heading change across the corner is far above the
   noise, and ``R_achieved = path_length / |total heading change|``. That is a
   real measurement of what the chassis traced at race speed, and it needs
   neither the gyro nor a per-tick derivative. It inherits the ~10% over-read
   of bag pose path length, which is stated wherever it is printed.

6. "``lookahead_distance_m`` is a constant", and "the speed ladder is
   ``motion/speed.toml``".  Neither holds.
   ``WaypointController.select_lookahead`` ramps the lookahead between
   ``lookahead_long`` and ``lookahead_short`` on
   ``crosstrack / effective_transition`` and on
   ``path_turn_ahead_rad / corner_turn_threshold_rad``, where
   ``effective_transition`` is ``min(lookahead_transition, wall budget)`` and the
   budget is derived from the path's distance to the MAT EDGE -- a function of
   corridor width, so a width change silently re-scales that ramp. The motor
   profile's ``motion/speed.toml`` overrides the whole Open ladder, so occupancy
   of every rung is counted so the report names the ladder in force rather than
   the file that looks authoritative.

The planned corner radius is reconstructed too, by CIRCLE-FITTING the recorded
``steer_target`` points through each corner rather than trusting
``waypoints.toml``'s ``arc_radius``: ``corner_arc_radius`` returns
``min(max_radius, max(w_entry, w_exit)/2 - center_bias_m)``, so the ceiling
binds only on a narrow corridor.

``R_min = 0.053 + 1.86 * v`` is also printed for reference, but it is an
EXTRAPOLATED fit above Obstacles speeds and every figure derived from it is
labelled as such. The achieved-radius measurement above is what carries weight.

See adr:0049-corner-arcs-per-corridor-and-commit-distance for the Open zigzag
chain (tighter arc, then the shortened straight) and adr:0052-pursuit-target-
selection for the lookahead ramp and the target search.

Usage:
    VTITAN_HARDWARE_PROFILE='270deg-hiwonder-35kg,rev-hd-hex-motor-6000rpm' PYTHONPATH=. \
        pixi run -e dev python scripts/bag/diag_bag_open_oscillation.py \
        ../../data/live/runs/run_20260912_074544 ... --label WIDE
