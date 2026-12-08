Waypoint controller: lookahead

Select lookahead distance from off-path distance and upcoming turn.

Was gated on forward LIDAR clearance instead, despite
``lookahead_transition``'s own name and config docstring already
saying "crosstrack" -- in a wide corridor, forward clearance often
stays generous through a corner, so the long lookahead never yielded
to the short one exactly when a tighter turn was needed. With
curvature-based steering (see ``compute_steering``), a long lookahead
to a target that is only modestly off-axis commands a much smaller
curvature than the corner needs, producing a wide, slow arc instead of
a decisive turn (see ``adr:0052-pursuit-target-selection``).

Gating on crosstrack error instead closes the loop correctly: falling
behind on a turn grows the crosstrack error, which shortens the
lookahead, which increases the commanded curvature, which corrects the
error back down.

The threshold is the smaller of ``lookahead_transition`` and what the
path itself can afford (see :meth:`set_crosstrack_budget`). The fixed
value assumes room to drift into that the blind narrow prior does not
leave: on hardware crosstrack stayed under the threshold through a
corner, so the lookahead stayed long and the curvature stayed weak the
whole way into the wall. The loop above is sound; it was armed past the
point of no return. See ``adr:0052-pursuit-target-selection``.

Crosstrack is nonetheless a *lagging* signal -- it cannot rise until
the corner has already been missed -- so it is joined here by the
planned path's own upcoming turn, which is known in advance. On
hardware the robot sat at a large heading error for seconds while still
commanding a small fraction of full lock, because it was still on-path
and so still on the long lookahead; only once crosstrack rose did the
short lookahead arm and steering jump to a much larger command. The
magnitude was right and the timing was a corner late. Previewing the
turn arms the same response on entry instead. See
``adr:0052-pursuit-target-selection``.

Either signal alone shortens the lookahead. Curvature (``2y/L**2``) is
quadratic in lookahead, so halving it quadruples the commanded turn
without touching a gain -- which is why this is the lever rather than
``STEER_KP``.

A third signal, ``sign_ahead``, exists for the same reason: a sign
deformation biases ``select_target_point``'s OUTPUT sideways, but
``crosstrack_error`` is measured against the raw, undeformed path
BEFORE that bias is applied -- by design the robot is still close to
the raw centerline during a sign pass, so crosstrack reads near-zero
and never arms the short lookahead the deformation actually needs.
The long lookahead then hands the router a point down-path to bias,
and the same quadratic-curvature relationship makes a long lookahead
undershoot the lateral offset it's asked to add. See
``adr:0052-pursuit-target-selection`` and
``adr:0051-sign-lane-planner``. Unlike crosstrack and turn_ahead,
this is a boolean rather than a magnitude: whether a routed sign
exists within activation distance, not how far off the deformation
would move.

Args:
    crosstrack_error: Perpendicular distance from the planned path (metres)
    turn_ahead_rad: Heading change the planned path makes within the
        preview distance (see ``track_geometry.path_turn_ahead``).
        Defaults to 0.0, i.e. "no corner known", which preserves the
        pure crosstrack behaviour for callers that cannot supply it.
    sign_ahead: Whether a routed (not-yet-passed) sign sits within
        activation distance of the chassis. Defaults to ``False``,
        preserving prior behaviour for callers that cannot supply it
        (e.g. Open Challenge, which never has a sign router).

Returns:
    Lookahead distance in meters
