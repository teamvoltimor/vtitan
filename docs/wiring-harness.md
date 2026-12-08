# vtitan wiring harness

vtitan robot wiring harness, ported from the WireViz draft.

THIS FILE IS THE ONLY TRACKED SOURCE. harness.netlist.txt, .svg and .png are
gitignored build output -- regenerate all three with `npm run artifacts`
(see package.json) after any change here, or they silently go stale and
`git status` will NOT warn you, because git cannot see them.

Pin/signal sources (do not restate literals elsewhere -- update these files
instead and re-run `npm run build`):
  config/hardware/motors/servo.toml         -> servo PWM: GPIO12
  config/hardware/motors/bts7960.toml       -> RPWM GPIO13, LPWM GPIO26, R_EN GPIO6, L_EN GPIO5
  config/hardware/motors/encoder.toml       -> quadrature pin_a GPIO16, pin_b GPIO20
  config/hardware/button/gpio.toml          -> button GPIO4, pull-up, GND-to-pin
  config/hardware/challenge_mode.toml       -> challenge-mode jumper GPIO23, pull-up,
                                                GND-to-pin, ON THE ZERO
  config/hardware/display/oled_node.toml    -> SSD1306 over I2C1 (blinka backend)
  docs/bts7960-ibt2-wiring.md               -> RPWM/LPWM independence rationale,
                                                R_EN/L_EN held permanently HIGH,
                                                R_IS/L_IS deliberately unwired (no ADC)
  docs/challenge-mode-jumper-spec.md        -> jumper polarity + boot-time read

CONFIRMED by the user: the GPIO23 jumper is on the PI ZERO, matching
challenge_mode.toml. docs/challenge-mode-jumper-spec.md used to say "Pi 5";
that was the wrong board and has been corrected. Consistent with the rest of
this drawing, where every other GPIO is the Zero's -- and with the spec's own
no-conflict list (button=4, servo=12, motor PWM=13, IN3/IN4=5/6,
encoders=16/20), all of which are Zero pins. JUMPER hangs off PI below.

Power tree (as described by the user, not derived from repo docs -- the
repo has no power/harness documentation of its own):
  Ovonic 3S LiPo (11.1V nominal, 50C; 2200mAh and 3000mAh packs both used,
  interchangeably -- BATT below is whichever is in the robot that day)
    -> SW1 (inline power switch)
    -> SPLIT_MAIN (Y-split)
         -> DCDC_5V5A (12/24V -> 5V@5A buck, USB-C output) -> Pi 5
         -> SPLIT_DRIVE (Y-split)
              -> U_REG (Mini-560 Pro, 5V) -> SERVO (Hiwonder)
              -> U_MOTOR (BTS7960) B_POS/B_NEG (motor supply)

Parts identification is COMPLETE as of 2026-09-05. Every component that has
a model number carries it as a manufacturerPartNumber prop. The three that
do NOT -- SW1, U_LVL and BUTTON -- are generic unbranded parts with no model
number to record (confirmed by the user); their blank prop is a finding, not
a gap still being worked. Do not go looking for those three again.

SW1 is rated 10 A / 125 V AC (user, 2026-09-05). Note the AC: this is an
AC-rated switch used on an 11.1 V DC circuit, and an AC rating does not
transfer to DC unchanged. The usual reason is arc quenching -- AC current
crosses zero 100-120x/second and self-extinguishes the arc, DC does not, so
AC-rated switches are conventionally derated hard for DC.

That conventional derate is MILDER here than the rule of thumb implies,
because it is mostly a high-voltage effect: sustaining an arc across
separating contacts needs roughly 12-15 V, and this pack is 11.1 V nominal
(12.6 V charged). The circuit sits right around the threshold, so break arcs
should be weak-to-absent rather than the sustained arc that destroys an
AC-rated switch at 125 V DC. Low voltage is doing the work here, not the
switch's rating.

So the real exposure is THERMAL CARRY and CONTACT EROSION, not arc-over:
  - 10 A is a continuous-carry figure, and drive draw is ~10 A average at
    max_duty = 0.5 with ~20 A instantaneous peaks -- at, or over, rating.
  - Switch-on inrush into DCDC_5V5A's input capacitance is a make-arc /
    contact-pitting event on every power-up, independent of drive current.
None of this is settled: 125 V AC is the only rating on the part, and its DC
carry rating is unknown. Treat the above as reasoning, not measurement.

The 10 A figure makes SW1 the LOWEST-rated element
in the power path by a wide margin: the BTS7960 is a 43 A part and a 3S 50C
2200mAh pack can deliver ~110 A, so the switch, not the H-bridge or the
battery, is the weakest link in series with the drive branch.

Whether 10 A is sufficient depends on drive-motor stall current, which THIS
REPO DOES NOT RECORD anywhere -- there is no current figure in
config/hardware/motors/ at all, only pins, duty and PID gains. The REV HD Hex
datasheet figure is ~20 A stall at 12 V; that is from the part's datasheet,
NOT from this repo, and should be confirmed against the actual motor before
anyone relies on it. If it holds, then:
  - max_duty = 0.5 (config/hardware/motors/encoder.toml:27) caps AVERAGE
    current at roughly half stall, i.e. ~10 A -- right at the switch rating,
    with instantaneous peaks at the full ~20 A each PWM cycle.
  - Stall is a REAL operating condition on this robot, not a theoretical
    one: wedging against a wall is a known, repeatedly observed failure mode.
So the margin is thin-to-negative under a sustained wall push. This is NOT a
call to change anything -- it is the number to have in hand if SW1 ever runs
warm, pits or arcs on make/break, or the robot browns out under hard
acceleration. Failure stays confined to SW1 (contacts welding closed, or the
housing melting); it does not propagate into the rest of the tree.

If it ever DOES need replacing, the spec to buy against is a DC rating at or
above ~20 A at 12 V DC -- an automotive/marine-style switch quotes DC
directly and removes the AC-to-DC guesswork above.

SCHEMATIC LAYOUT: schX/schY are hand-placed in three bands -- Pi 5 and its
sensors on top, the battery spine through the middle in supply order, the
Zero and everything it drives along the bottom. Placement is driven by NET
LABELS, not by the component boxes: tscircuit renders a label box on every
pin, on both sides of a chip, so two chips in the same row need roughly 8
units between centres or their labels collide while the boxes themselves sit
nowhere near each other. Checking for box overlap alone will pass a drawing
that is unreadable. Budget for the labels, and re-render to check.

Board split: the Pi Zero 2 W owns motor/servo/button/encoder/OLED. The
Pi 5 owns the Hailo AI+ 26 TOPS module (its header/PCIe slot), the camera
(Pi Camera Module 3 Wide, CSI), the LIDAR (RPLIDAR Slamtec C1, via a
USB-to-UART adapter -- NOT direct USB), the MCP2221A/BNO085 IMU bridge,
and its own 5V@5A USB-C power feed.

Encoder runs entirely at 3.3V off the Zero: ENC_VCC on the Zero's 3V3 rail,
ENC_A/ENC_B straight to GPIO16/20. Nothing on this leg crosses a voltage
boundary, so it stays clear of the level converter. (Stated by the user
2026-09-03; the repo doesn't record the encoder's supply voltage --
config/hardware/motors/encoder.toml is pins and PID gains only.)

Pi 5 <-> Pi Zero link: USB gadget Ethernet (g_ether/cdc_ether, usb0,
192.168.250.1), confirmed in docs/sensor-verification.md and
docs/dds-shm-transport-disabled.md -- carries all inter-board ROS2 traffic.
That one cable also POWERS the Zero: sensor-verification.md's 2026-07-25
USB-link investigation notes the Zero "drawing its power through the same
micro-USB port carrying the data" (vcgencmd get_throttled = 0x0, no
undervoltage). So it is broken out below into its three electrically
distinct conductors -- VBUS, GND, and the D+/D- data pair as one logical
line -- rather than a single abstract link, because VBUS is what sources
the Zero's whole 5V rail (U_MOTOR VCC, U_LVL HV, OLED, encoder).

SETTLED by the user: USB VBUS off the Pi 5 is the Zero's ONLY 5V feed, at
race time as well as during development -- there is no second regulator off
the battery, so node 5 has exactly the one source drawn below. The Zero's
other micro-USB port (PWR IN) stays unused. Note the consequence: the whole
Zero side (U_MOTOR logic VCC, U_LVL HV, OLED, encoder) is powered through the
Pi 5's USB port, and its budget is therefore that port's, not the battery's.

BTS7960 IN/EN pins are 5V logic; Pi Zero GPIO is 3.3V -- every signal that
crosses that boundary routes through the level converter (U_LVL), not
directly to GPIO.

GROUND is drawn as a ground symbol per pin (<netlabel net="GND">), not as
pairwise <trace> wiring. It is one 26-pin node, and daisy-chaining it cost 26
of the drawing's 73 traces and dragged long return runs across the whole
canvas for no information. The symbols carry the same netlist -- verify by
counting members of NET: GND in harness.netlist.txt, not by looking for wires.

Regulator grounds: DCDC_5V5A and U_REG are both non-isolated buck converters,
so VIN_NEG and VOUT_NEG are the same physical node inside each module. Under
the old pairwise wiring that tie had to be drawn explicitly or the net split
in two; on the GND symbol it is implicit, since both pins land on the same
node by construction. It still matters physically: without it the servo's
GPIO12 signal has no return path to the Zero, and the Pi 5 has no reference
to the battery at all.

NOT modeled: GPIO pull-up/pull-down config from /boot/firmware/config.txt
(e.g. the `gpio=5,6,26=op,dl` boot-float fix), the button's
`pull_up = true` in gpio.toml, and the jumper's internal pull-up. Those are
internal Broadcom SoC pad configuration, not physical components or wires
-- there's nothing to draw. The GND-to-pin wiring of the button and the
jumper (both shown) is the only part of that story that's a real physical
connection.

R_IS/L_IS on the H-bridge are left unconnected ON PURPOSE, not by omission:
they are analog current-sense outputs, the Pi has no ADC, and no external
converter is on hand (docs/bts7960-ibt2-wiring.md, "Not wired").
