Diagnostic: sign assignment

Can a RECOMPUTED assignment over the 24 legal cells replace the track map?

The shipped ``ObservedSignMap`` is free-form clustering: every observation either
joins a track or starts one, so the believed map holds far more pillars than the
track admits, and a large share of believed positions match no legal lattice
point. Four dedup attempts AT PUBLICATION have been measured worse
(adr:0058-sign-discovery-range-and-barrier-belief). This asks
the other question: what if the map never invents a position at all, and instead
ASSIGNS accumulated evidence to the 24 positions a pillar may legally stand at,
at most 2 per section, recomputed every tick rather than committed incrementally?

The prototype here is a SLOT map:

* Evidence is accumulated PER LEGAL CELL. Each observation snaps to its nearest
  legal cell; further than ``--accept-r`` from every one of them it makes no
  claim and is dropped (counted, since that drop rate is the whole question of
  whether the evidence in a bag can support an assignment at all).
* The assignment is the top ``--max-per-section`` cells of each section by
  accumulated confidence weight, above ``--min-evidence``. Recomputed from the
  totals every tick, so it is NOT first-past-the-post: a phantom that published
  early loses its cell the moment the real pillar out-evidences it. That is the
  specific failure of MAX_SIGNS_PER_SECTION (b9e5fffd), which was monotone.
* Publication is monotone in slot COUNT and non-monotone in slot CONTENT. The
  router keys ``_passed``/``_engaged`` by list index, so a slot is never removed;
  it is RE-POINTED at whichever cell now ranks there. A published sign therefore
  cannot vanish under a committed router -- but it can MOVE, and how often that
  happens is the churn number this script exists to produce.

ARMS. The bare assignment leaves two risks open, and each has a knob, so the
prototype runs SEVERAL assignment arms over ONE shared evidence accumulator in
one replay (the knobs change how evidence becomes slots, never the evidence):

* ``pool`` -- colour is decided over every cell within this radius of the
  assigned one, not by that cell alone. 0.0 is per-cell (the arm already
  measured); 0.25 pools the two LANES of one depth (0.20 m apart), which is
  exactly the pair a re-point swaps between; 0.55 also pools the neighbouring
  DEPTH row (0.50 m apart).
* ``margin`` -- hysteresis on the re-point. A challenger cell must out-weigh the
  incumbent by this FACTOR before the slot moves. 1.0 is pure ranking. The cost
  is measured directly as the DELAY between the tick the challenger first led
  and the tick the slot actually moved.
* ``laneflip`` -- an adversarial control, not a candidate. Every assigned cell
  is replaced by its lane partner (same section, same depth, other division
  line), i.e. lane is deliberately wrong 100% of the time. Since lane is the
  coin-flip axis AND the axis the pass-side rule keys on, the routing rate of
  this arm is what says whether the routing improvement is really about lane.

CONTROLS, because a churn number means nothing without a base rate:

* The SHIPPED map already rewrites a published sign position in place on every
  closer observation. That rate is measured in the same replay, on the same
  observations, and printed alongside. If the assignment churns less than what
  already ships, churn is not a reason to reject it.
* Cardinality: the assignment is bounded by 2*4 = 8 BY CONSTRUCTION. It is
  printed anyway, because a number that is not 8-bounded proves the path wrong.
* Routing error is judged exactly as ``diag_bag_pass_side.py`` judges it, with
  ``pass_side_lateral_axis``, for EVERY arm in the same pass over the same bag.
  Believed-count alone is not a verdict: a count that falls because real pillars
  merged is a regression wearing a disguise -- so the shipped map's passes are
  additionally split on whether the assignment covered them, and the UNCOVERED
  ones are decomposed into phantom / starved / outranked.

FIDELITY: detections are paired with the pose the CAMERA SAW FROM, as
``diag_bag_sign_track_birth.py`` does, not the pose at receipt.

Usage::

    pixi run -e dev python scripts/bag/diag_bag_sign_assignment.py \
        data/live/runs/run_2026090[6-9]_* data/live/runs/run_2026091[01]_*
