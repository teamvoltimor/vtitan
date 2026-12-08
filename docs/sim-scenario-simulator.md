Scenario simulator

Builds and runs a closed-loop Open or Obstacles Challenge simulation from metadata.

Sign routing and parking are wired in exactly like the real ROS2 node
(``TrackNavigator`` in ``src/ros2/navigation/node.py``): a ``SignRouter`` is
built from ``metadata["sign_positions"]`` and a ``ParkController`` from
``metadata["parking_lot"]``, both ``None`` for the Open Challenge. By default
camera detections are simulated as always-empty (``SimulatedHardwareGateway``
has no vision model), so sign colors resolve from scenario-metadata ground
truth rather than a detector — the same simplification the Open Challenge
sim already makes for pose (perfect odometry) and LIDAR (ground-truth
raycasts). Pass ``emit_vision_detections=True`` to instead exercise the real
camera confirmation path in ``sign_router.py`` via a synthetic emulator
(``src/simulation/vision_emulator.py``).

Pose comes from the ``LidarLocalizer`` estimate by default — the same
position source the real robot uses. Pass ``use_lidar_localization=False``
for ground-truth pose, which is still useful as a control: the difference
between the two runs is a direct measure of what state estimation costs.

The default was ground truth until it was found to flatter every number the
sim produced. A robot handed perfect odometry is being asked an easier
question than the one it faces on a track, and the gap only shows up where
it is expensive to find. Defaults now match the hardware; make the sim
easier deliberately, not by omission. See ``adr:0086-simulator-realism``.

``blind`` is on by default too, for the same reason: a round the robot
drives knowing the corridor widths is not the round it will actually be
given. It withholds the start pose as well -- see ``known_start`` below,
which is the arm that hands it back. A blind run seeds the BELIEVED start
from ``assumed_start_conditions`` (a fixed guess, always SOUTH) while the
chassis is physically placed at the scenario's true start, exactly as
hardware behaves. That gap was the substance of a long on-track debugging
session. See ``adr:0053-direction-inference-and-start-pose``.

What blind does NOT withhold is error in the placement itself: the believed
start is a fixed guess, not a *perturbed* one, so the robot is wrong in a
known, repeatable way rather than an unpredictable one. Use
``sensor_errors`` to close that; see below.

``blind=True`` withholds the *layout*. Normally the
corridor widths in the metadata reach the robot twice over — the planned
path is built from them and the localizer matches scans against a wall
model built from them — which is only honest if someone measured the mat
first. WRO randomises the inner walls each round, so in blind mode the
robot starts assuming every corridor is narrow (the safe prior) and
estimates the real widths from LIDAR as it drives, replanning whenever an
estimate changes. The metadata is then used only to build the physical
track the robot is driving on, never to tell it anything.

``known_start`` is a DIAGNOSTIC arm, not a mode the hardware can run: it
keeps blind's layout and sign-discovery handicaps but seeds the believed
pose from the true start instead of ``assumed_start_conditions``. It exists
to isolate one variable, because blind bundles three (layout, direction,
start pose) and the middle arm of ``blind-source`` cannot separate them.
The believed-vs-true offset in ordinary blind is a STABLE rigid rotation --
exactly the section-relabelling angle (assumed start is always SOUTH, so a
NORTH start reads 180 deg, EAST 90, WEST -90) -- holding across a whole run.
Since the track is
4-fold symmetric and the pass-side rule is rotation-invariant, that
rotation *should* be harmless; this arm is how to find out whether some
part of the pipeline is nonetheless mixing the believed frame with
absolute truth. See ``adr:0053-direction-inference-and-start-pose``.

``blind`` covers what the robot knows about the *track*. ``sensor_errors``
covers what it knows about *itself* — where it was placed and which way it
is pointing — which the sim otherwise supplies exactly. See
:class:`SensorErrors`; it implies ``use_lidar_localization`` for the same
reason ``blind`` does.
