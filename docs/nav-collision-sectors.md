Collision avoidance: sector blanking

Blank the LIDAR returns that land on an obstacle the planner already owns.

The reactive layer in this module exists for what the planner does *not*
know about: walls it is drifting into, and unmapped returns. A traffic sign
the ``SignRouter`` is actively routing around is the opposite case -- the
planner has a deliberate plan for it, and that plan is to pass it at
``lateral_offset`` centre-to-centre -- a gap narrower than ``contact_dist``
once the sign's own half-width is subtracted. So with the raw scan the escape
maneuver fires on every single sign pass and reverses the robot out of a gap
the planner aimed for on purpose: the reactive layer overrides the planner
and every planning-side knob reads flat (see
``adr:0056-raw-and-masked-scan``, "The escape layer is the gate").

So the split is by *provenance*, not by distance: a return attributable to a
mapped, actively-routed sign is withheld from the escape trigger, while walls
and genuinely unknown returns keep the full guard. This is deliberately
narrower than blanking the whole obstacle class from perception
(``lidar_sees_obstacles=False``), which is a diagnostic only -- the C1
really does see the signs, and an unmapped one must still stop the robot.

Masked rays are set to ``inf`` rather than dropped, so the returned array
stays index-aligned with ``lidar_angles``. ``inf`` is already this module's
no-return sentinel: ``sector_ranges`` filters it via ``np.isfinite`` and
``_forward_path_ranges`` rejects it via its lateral-offset test.

Args:
    lidar_ranges: Array of LIDAR range measurements.
    lidar_angles: Per-ray bearings (radians, 0 = forward). Synthesised from a
        full ``[-pi, pi)`` sweep when omitted, matching the rest of this module.
    robot_pose: Robot pose in world frame, needed to place each ray's endpoint
        on the map.
    mapped_xy: World positions of the mapped obstacles to withhold, each
        paired with its own corridor
        (``SignRouter.routed_sign_positions_by_corridor``). A ray is only
        attributed to a sign if its endpoint is within ``radius_m`` AND
        ``robot_pose`` itself is currently in that sign's corridor --
        proximity alone is not trustworthy under a believed pose that is a
        wrong-but-consistent rigid rotation of the truth (the blind-mode
        rotational-lock failure), which can reproject a genuinely unmapped
        obstacle's ray onto a routed sign's coordinates purely by coincidence.
        Gated on the ROBOT's own corridor rather than the ray endpoint's: a ray
        endpoint can jitter across a hard corridor boundary between ticks from
        ordinary LIDAR angle quantisation even when it is legitimately close to
        a sign just inside that boundary, which would make an endpoint-keyed
        gate flap; the robot itself is normally well inside a corridor, not
        standing on its 1.0/2.0 boundary, whenever anything is close enough to
        mask. See ``_SignTrack.corridor`` for the matching guard on the
        discovery side.
    radius_m: How close a ray endpoint must be to the anchor to count as
        that obstacle. Must cover the obstacle's own half-diagonal plus
        localisation and mapping error, but stay well under the distance to the
        nearest wall behind it -- too large and a wall standing behind a sign
        is silently masked along with it.
    cluster_xy: World positions of pillar-shaped LIDAR clusters this tick.
        When given (with ``assoc_m`` > 0) each mapped position is first
        SNAPPED to its nearest cluster, and the mask is anchored on the
        cluster instead of on the belief.
    assoc_m: How far a belief may sit from its cluster and still be the same
        pillar. 0 disables the snap and restores belief-anchored masking.

WHY THE SNAP EXISTS. ``radius_m`` was doing two jobs with incompatible
requirements: covering the MAP'S ERROR (how far the belief can be from the
thing) and covering the OBSTACLE'S EXTENT (how big the thing is). The first
wants a large radius, the second a small one, and on hardware no single value
satisfies both. Raising it is not available either: a wall behind a sign can
be close enough that masking it removes a guard nothing else replaces.

Snapping separates them. ASSOCIATION (belief to cluster) can be generous
because a wrong association only costs the mask; EXTENT (cluster to ray) can
stay tight because the cluster is measured, not believed. The cluster finder
is the proposer's own ``find_clusters``, already in production inside the
gated range fusion, and it detects a free-standing run of pillar width,
bounded on both sides by a step, which a flat wall cannot satisfy. See
``adr:0058-sign-discovery-range-and-barrier-belief`` and
``adr:0056-raw-and-masked-scan``.

Returns:
    A copy of ``lidar_ranges`` with attributed rays set to ``inf``. The input
    is returned unchanged (as an array) when there is nothing to mask.
