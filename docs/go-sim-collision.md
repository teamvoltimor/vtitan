# Collision stepping

`AllowedStep` (`src/go/internal/sim/collision/allowed_step.go`) returns the
furthest along the commanded step the chassis may actually go, matching
`collision_stepping.py`'s `allowed_step`. `stepBisections` bisects that
fraction eight times, matching `_STEP_BISECTIONS`: eight halvings resolve a
7.5mm tick to ~0.03mm, well under the 30mm LIDAR noise the navigator steers
on, so more would be measuring nothing.

## Rotation and translation are limited separately

That separation is the whole point. A wall bounds how far the chassis may
TURN, not whether it may advance: a real car against a wall keeps driving
with its corner scraping while the steering gradually pulls it clear.
Scaling both together instead leaves the chassis stuck at its maximum yaw
forever, because from there every step asks for more rotation. Each tick the
turn needs about 2mm more clearance than the same tick's forward motion
earns, so no fraction of it ever fits.

So the algorithm keeps the full translation and takes whatever fraction of
the turn fits alongside it. Advancing at the limiting angle earns a fraction
of a millimeter of clearance per tick, which lets a little more of the turn
through on the next one, and the chassis peels away. Only if the translation
itself is blocked, driving squarely into a wall, is it cut back, and then to
nothing, so head-on contact still makes no progress and reversing out is
still a real escape.

## Sliding

`slide` changes only the blocked-translation branch. Without it the move is
scaled along the vector it already had, so a chassis leaning into a surface
loses the along-surface component too and barely advances; at a shallow
angle the loss is more than an order of magnitude (see
`adr:0086-simulator-realism`). With it, the translation is decomposed and the
surviving component kept (`slideAlong`), which is what contact with
friction-free sliding actually does.
