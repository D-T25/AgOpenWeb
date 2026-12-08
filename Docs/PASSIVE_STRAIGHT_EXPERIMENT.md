# Experimental Passive guidance on straight passes

Use **Tool Config → Passive** in the web UI. Continuous correction is off by default.
It requires engaged autosteer, a forward straight AB pass, and a recent implement RTK-fixed
PANDA/PAOGI fix (UDP 19999). It is not active in reverse or during turns.

Enter the antenna's forward/right offsets measured from the implement's working point.
For tilt compensation, also enter the vertical difference between the antenna and that
working point with the implement level. A height of zero leaves tilt correction off and
preserves compatibility with older tool profiles. A nonzero height requires valid heading
and roll from the same dual-GNSS PAOGI fix. If unavailable, Passive correction pauses and
clears the learned offset; tractor guidance itself is not switched off. Verify mount
orientation and the receiver's roll sign before any field use.

The controller softens feedback near the noise floor and increases its retained
counter-draft learning gain on a persistent same-sign error. This does not raise the
configured offset cap or the per-second slew limit. The controller and tilt geometry
are independent of the older Passive code. Straight-line tests are simulated;
there has been no tractor test or license determination for the complete application.

## Simulation comparison

Matched runs compared the preceding experimental branch, this revision, and the old
continuous controller on the same modeled tractor, implement and GNSS input. Across
13 straight scenarios and 10 seeds (390 trajectories including the two references),
this revision reduced mean working-point RMS versus the preceding experiment in
12 of 13 scenarios. Illustrative ten-seed results here are not field targets:

| Scenario | Preceding experiment | This revision |
|---|---:|---:|
| 3° sidehill | 14.36 cm | 8.02 cm |
| 3° sidehill, final 30 s | 8.99 cm | 0.53 cm |
| Steady draft on level ground | 3.97 cm | 1.69 cm |
| Sidehill with GNSS dropout | 21.00 cm | 16.15 cm |
| Alternating draft on level ground | 12.43 cm | 12.69 cm |

Full-window RMS uses seconds 30–180; the dropout check also verified return to
zero correction with stale fixes. The simulation adapter runs the production
controller and tilt projection, not a real GNSS receiver or live steering hardware.

## Alternating draft refinement

When the residual and learned offset point the same way, the old offset is
contributing to the error. With persistent evidence, the controller now backs
that offset out faster. It retains steady correction near the line and reduces
the extra response for slow GNSS fixes. Offset and slew caps are unchanged.

In a matched 20-scenario, 10-seed comparison with the prior tilt-enabled version
(400 trajectories), standard alternating-draft RMS improved from 12.73 to 9.22 cm
in all 10 pairs. The seven additional alternating-draft cases also improved,
including faster/slower travel, shorter/longer patches, a sidehill and delayed
2 Hz fixes. The standard steady-draft case was essentially unchanged
(1.70 vs. 1.69 cm). Some non-alternating cases increased slightly; the largest
increase was 0.42 cm in the slower constant-slope case. These are simulation
results, not an on-tractor validation. Very short patches still produce more
error because the tractor and implement take time to respond.
