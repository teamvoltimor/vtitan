# Parking bay pursuit

## Deriving the lot from the start pose

`derive_lot_from_in_bay_start` builds the parking lot from the START POSE
when metadata carries none. Without it parking is unreachable code on
hardware: blind runs give the navigator only `starting_conditions`, so
`park_controller_from_metadata` finds no `parking_lot` and returns None.
Measured over 255 bags, a ParkController has NEVER been constructed on this
robot: 0 of 227 readable, 67 of them reaching three laps, so the lap
precondition was met 67 times and parking still never engaged. Every parking
figure this project holds comes from the simulator.

The lot needs no sensing to be located: in the Obstacles Challenge the robot
STARTS INSIDE IT, so the start pose IS the lot, with the two fins
`BLOCK_SPACING_FACTOR` chassis lengths apart (0.45 m) along the wall.

The flag is ON by default because "it never even tried" is a worse failure
than "it tried and could not", and the operator asked to SEE it attempt the
manoeuvre. It will very probably fail, and that is not this flag's doing:
depth is 0.194 m of chassis against a 0.20 m pocket (6 mm total slack, +/-3 mm
on the centre), and the maximum heading error is 1.16 deg against the 6.0 deg
the rule allows, while measured cross-track at sign passes is 46.3 mm.

## attempt_after_final_lap

`False` (shipped) ends the round the way rule 1.3 pays for: the lap counter
increments at the along-track CENTRE of the 1 m start straight, so the robot
is already inside the finish section at that instant, and
`WaypointParams.FINISH_APPROACH_M` has capped the approach to `slow_mps` so
the ~0.09 m coast stays inside the 0.50 m of section left ahead of it.

Shipped False because the pursuit is a large net LOSS while the bay is
geometrically unreachable (0.194 m chassis into a 0.20 m bay). Measured blind
on the 256 corpus, parking OFF against ON, one invocation: `in-time` 158 vs
62, collisions 4 vs 51, timeouts 61 vs 110 -- while `laps>=3` is IDENTICAL at
159.
