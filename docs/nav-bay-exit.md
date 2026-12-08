Bay exit maneuver

Ratchet out of the pocket against the OUTER WALL, never touching a fin.

The legal replacement for the stall-bounded cycle. Same shape -- steer
toward the open side, alternate forward and reverse -- but the leg ends
when the NEXT pose would come within
``BAY_EXIT_CLEARANCE_MARGIN_M`` of a fin, which is a prediction rather
than a collision. 9.24.7 ends the round on the touch the old backstop
waited for. The wall behind the pocket is a different matter: 9.18
expressly permits touching a wall the vehicle does not move, and leaning
on it is not incidental here but the entire mechanism.

Why bounding the DISTANCE instead cannot work: the swept extent along
the wall is ``(L cos t + W sin t) / 2``, and against the fin face yaw
alone consumes most of the slack before any leg bound applies.
(``BAY_EXIT_FORWARD_M`` and ``BAY_EXIT_CYCLE_REVERSE_M`` sweeping
byte-identical was long read as confirming this. It was not: their bound
was DEAD -- see the falsy-zero note in ``_cycle_command``. A flat sweep
meant an unreachable code path, not a refuted idea.)

FREE SPACE CANNOT DO IT, and that is arithmetic rather than tuning. At
constant steering magnitude the shuffle is a closed cycle:
``dy/dtheta = L sin(theta) / tan(delta)`` depends on neither speed nor
its sign, so ``y`` is a state function of ``theta`` and returning theta
returns y with it. Varying the magnitude BETWEEN legs does break that --
the net is ``L (1 - cos a) (1/tan(d_fwd) - 1/tan(d_rev))`` -- but it
buys outward displacement at a fixed exchange rate of ``a / 2`` per
metre travelled ALONG the wall, in the same direction every cycle. The
pocket grants only a sliver of along-wall slack each way at the judges'
placement, a tiny fraction of the travel that frees the rotation. No leg
schedule closes that gap.

The wall does. It CLIPS the yaw (``_wall_feasible_yaw_rad``) while
leaving the translation free, which is exactly what ``allowed_step``
does against a solid surface, and a clipped rotation is precisely the
non-holonomic constraint the conservation argument assumes away. So both
legs run pinned to the clip and both PAY OUT: the forward leg sits at
``+theta_max`` and gains ``ds sin(theta_max)`` outward, the reverse leg
settles at ``-theta_max`` and gains ``|ds| sin(theta_max)`` outward
again, while the along-wall excursion cancels between them. The yaw won
relaxes the clip for the next cycle -- ``d(out)/d(travel) =
tan(theta_max(out))``, exponential, free rotation after enough
shuffling.

Reaching ``-theta_max`` is why the reverse HOLDS the forward lock rather
than reversing it. Backing with the wheels where they are swings the
nose the other way, so yaw crosses zero and pins against the far side of
the clip. Opposite lock drives yaw the SAME sense on both legs, so it
saturates at one side of the clip and never reaches the side the reverse
leg's gain lives on. It also charges a full servo swing at every leg
change, most of the leg spent stationary. Holding costs nothing, which is
what made ``BAY_EXIT_HOLD_STEER`` worth shipping on the older exit.

The crossing between the two sides of the clip is DEAD DISTANCE -- the
outward gain over it cancels by symmetry -- so what the steering angle
buys is how cheaply the yaw gets across, which is the reverse of what
this manoeuvre wanted when it arced through free space. It costs
``2 theta_max L / (tan(delta) YAW_GAIN)``, a small fraction of the fin
clearance that bounds the leg at full lock. At a low arc the crossing IS
the leg and nothing is ever pinned, which is why the ratchet shuffled
for almost no outward travel there and escaped quickly at full lock.
Both bay-exit constants moved for this reason; see their fields for the
numbers.
