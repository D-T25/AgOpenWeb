# Back Into Pass Preview (experimental, display only)

In the web UI, open **Tool Configuration → Passive → Back Into Pass Preview**.
Open a field and select the desired straight AB pass. With autosteer off and
the tractor stopped, press **Set Start** and tap near the selected line where the
implement should stop. The blue line and crossbar are the locked pass and
start marker (they do not change tractor guidance). You drive, steer and brake.

The card shows distance to the mark, separate tractor and implement cross-track
errors, and the hitch angle. Both the tractor rear-axle center and the implement
working point must be within 5 cm of the same locked line. Both body headings
must be within 1.5° of the forward pass heading, and the hitch angle must also
be within 1.5°. These are preview display thresholds, not field accuracy claims.
The model uses these same finish checks and reserves room before the mark. It estimates whether a separate
hitch-aware controller in a simple model could line the implement up before
the mark. It does not steer, tell you the wheel angle, sense a clear route,
check a swept footprint, or make braking decisions. Manual steering may
follow a different path. Do not use the estimate to judge clearance.

Requirements: tractor with a conventional steering axle, one trailing tool
(no articulated tractor, mounted tool, or tow-between), RTK-fixed position
on both receivers, dual-antenna heading from the implement, and matching hitch
and antenna geometry. The tractor can use **single GPS plus IMU**: in Vehicle
Configuration → GPS, leave **Dual GPS** off and drive straight forward first
to let the existing heading fusion align the IMU. If the IMU was unavailable
during startup, reset direction and repeat the forward alignment. A tractor
with true dual heading and Auto Dual/Fix off is still supported. The preview
confirms actual movement direction independently; it holds the mark while
position changes are too small to distinguish forward from reverse. Set tractor
wheelbase and rear axle to hitch pin. Set trailing hitch length from pin to the
tool's effective axle, and tool-to-pivot offset from the axle to the working
point (positive toward the tractor). Configure the implement antenna offsets in
Passive, including height if using roll compensation. Forward Passive does not
need to be on. This first version rejects curved passes and uses received GPS
timestamps and plausibility checks for a display only; it does not certify
synchronized measurements suitable for actuation.

Display clears the lock after forward movement, changed field/reference/geometry,
or autosteer/turn handoff. A stale fix pauses the prediction. Re-select the mark
when changing which pass you intend to enter. The feature does not create field
flags or move, nudge, select, or switch any guidance line. Closing the card
clears the preview. No app or profile settings are written.

Run planner checks: `node --test Tests/web/back-into-pass.test.cjs`.
