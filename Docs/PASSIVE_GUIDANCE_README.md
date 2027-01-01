# Passive Implement Guidance

**Active branch** · [D-T25/AgOpenWeb · experiment/combined-implement-guidance](https://github.com/D-T25/AgOpenWeb/tree/experiment/combined-implement-guidance)

Passive guidance keeps the selected pass fixed. It moves the tractor's steering target
sideways as needed to bring a trailing implement back onto the pass. The controller does
not steer the implement directly.

> **Experimental.** Field validation is pending. One T-wheel tap can change real steering.
> Live calibration steers the tractor. [Predictive feedback](#predictive-feedback)
> requires a matching live calibration. The T wheel starts and stops correction.

## Combined implement guidance

This experimental branch changes both SIM and live steering. The tests below are
synthetic. They do not establish field safety. Keep hardware steering isolated
during simulator testing. Unexpected pass changes and AutoSteer dropouts remain
unresolved. The offset cap applies to a target, not the tractor footprint.

### Try it in SIM

1. Enable SIM and keep simulator control of steering hardware off. Select a
   trailing tool with accurate hitch, working point and antenna dimensions.
   In **Tool Configuration → Passive**, enable the master and Curve Compensation.
2. Select a straight pass and engage AutoSteer. Leave T off. The normal
   response calibration is separate. Run it on Level if needed.
3. For an immediate comparison without fitting, tap T. SIM uses the combined
   controller with profile lengths until it has measurements. With the same
   track and speed, use Record Guidance Test for each run.
4. For a working fit, turn T off. In **Working calibration · this session** press
   **Learn** once. Keep the drill down. Select **SIM → Drill → Slope test ±6°**.
   It applies a repeatable -5 cm bias and 6 cm sinusoid over 100 m with 2 s lag.
   The roll input is synthetic. Drive at least two full cycles on a straight.
   Both slope signs need 10 m of qualifying data at 2° or more. Alternatively
   10 m near level estimates only the constant bias.
5. To fit turning length and tractor tracking, use Level and Apply drift,
   then drive steady left and right arcs with T off and learning still active.
   Aim for a 40–60 m radius and at least 50 m of steady travel each way.
   Each side requires 10 m of usable arc after settling. The first 15 m and
   changing curvature are excluded. A displayed pivot replaces the profile
   pivot only in the controller. Tool placement and coverage are unchanged.
6. **Hold** freezes the estimates. T also freezes them and starts correction.
   Repeat the same disturbance and route. Learn starts over. Clear discards
   the session fit. SIM and live do not exchange fits. Changing rig, steering
   settings, receiver offsets or source invalidates the fit. Restarting clears it.

The T-wheel remains the only passive engagement control. Working calibration
collects only with T off and AutoSteer on. The operator must keep the implement
working during learning. No automatic lift detection or GNSS epoch pairing was
added. The standard simulator does not reproduce the field plant used in the
[separate test harness](../Tools/implement-study/README.md).

### Live input and fallback

The existing live response calibration, RTK, fresh fix, geometry, forward travel,
turn and engagement checks still apply. Live uses the prior predictive controller
when level bias has not been learned, or on a curve when the pivot has not
been learned. The status and recording identify the fallback. An unlearned
roll coefficient contributes zero. Learning is session-only and is not a
replacement for live response calibration. The recording includes fit values,
roll used by the fit, current target rate and offset warning.

The combined law previews curvature at pursuit distance minus half the effective
turning length. It subtracts measured tractor curve bias, then applies learned
level and slope offsets. A bounded integral works over three turning lengths at
100% aggressiveness. It waits 15 m, with fading temporary feedback during
acquisition. The target rate is 0.762 m divided by the longer of response time
and turning length divided by speed, capped at 0.35 m/s. The operator maximum
offset is a separate limit. Sudden slope reversals are still a weak point.

## Previous controller and fallback

### Forecast and adaptive correction

This experimental branch changes **both simulator and live steering**. Keep physical
steering isolated for simulator evaluation. The higher target rates have no field
validation. Unexpected pass changes and AutoSteer dropouts remain unresolved.

With curve compensation on a curved pass, a working point, zero tool side offset,
calibrated response of at least 2.2 seconds and error under 0.5 m, the controller
calculates target speed. The base rate is 0.762 m divided by the longer of the
calibration delay and drawbar transit time. A projected shortfall increases the
rate by up to 65%, with a 0.35 m/s ceiling. Closing on the line removes the boost.
Other cases retain 0.20 m/s. Maximum tractor correction limits target displacement
independently. It cannot guarantee the tractor stays within that distance.

The forecast projects the hitch and working point along the nominal pass using
steering lookahead and estimated slip. It uses at least half a drawbar beyond
the pursuit distance and at least two seconds beyond the response time.
The existing feedback takes over if a forecast cannot be formed, including near
open path ends. The amber offset warning appears after one second at the
operator limit with over 1 cm additional demand. It clears after half a second
without that condition, or immediately on reversal or reset.

[Offline trials](../Tools/passive-guidance/README.md) use synthetic paths,
ideal positions and fixed pursuit distance. Their results are separate from
the application tests below.

## Slow tractor response experiment

This candidate is for simulation evaluation. It changes the shared controller,
including live operation. There has been no field validation. Leave physical
steering outputs isolated. The Windows build at `0bf64fc` predates this change.

When calibrated tractor response exceeds 1.2 seconds, the controller progressively
blends in a target that accounts for how fast the tractor and implement are moving
across the pass. At 2.2 seconds and above this replaces the previous feedback
calculation. The forecast above takes precedence when available.

### Persistent side draft

The damped controller follows the hitch with a virtual trailing axle. At each new
implement fix it compares the GPS working point with the lateral position expected
from the rigid drawbar and configured tool offset. It filters this difference with
a 0.65 s time constant, in pass order, within the maximum correction. The estimate
starts fresh on a new engagement or pass. The curve preview and inside trim can
return to zero without clearing a continuing load. No operator settings were added.

The model depends on the measured geometry, synchronized positions and accurate
heading. Incorrect offsets or stale data can look like side drift. It cannot tell
a persistent GPS bias from a physical load. Test in simulation with outputs isolated.

The CurveExitRetainsOnlyContinuingSideDraft tests use both signs of a 16 cm
modeled axle drift starting at 2 s, with a 3.58 s calibrated response. The load
either persists for the full course or stops at 55 s. The trailing working point
is 0.914 m behind the axle, so the expected steady correction magnitude is about
18.4 cm when the load persists. These are idealized tests with matching geometry,
not field accuracy claims.

The two SlowTractorSettlesWithoutRepeatedOvershoot cases use a 2.59 s response,
7.5 km/h, a 1.8 m hitch, a 6.096 m trailing length and a working point 0.914 m
behind the axle. These approximate a simulator recording. They assume 5.2 m
pure pursuit lookahead and synthetic bends. They do not replay a GPS trace.
On the previous damping branch the no-drift acquisition peak after entering the one-inch band fell from
17.49 to 1.46 inches. The bend peak fell from 11.99 to 1.30 inches.
Changing lookahead to 6.2 m still produced 6.29 inches after acquisition.
Adding simulated side drift also produced errors over five inches.
The uncalibrated course results below still apply.

### Bounded curve correction experiment

For simulator evaluation with physical outputs isolated. This change affects
the shared steering controller. It does not address unexpected pass changes
or AutoSteer dropouts. Do not use it to diagnose those events on machinery.

The damped controller waits one calibrated response time with the implement
more than 25 mm inside and the tractor more than 50 mm inside its previous
target. If closing motion should leave at most 12 mm of error at the prediction
horizon, it stops adding correction. Extra trim grows by at most 25 mm/s and
cannot exceed 75 mm or 22% of the geometric correction, whichever is less.
It clears at a bend reversal, on a straight or on a new pass. A separate
estimate continues to handle side draft. This earlier comparison used a 0.20 m/s limit.

In 60 paired synthetic comparisons, mean bend RMS changed from 2.12 to
2.08 inches. With induced inside steering bias it improved from 2.25 to
2.09 inches. With zero imposed bias it rose from 1.67 to 1.68 inches.
These exploratory results use the same scenarios as development. A new
simulator recording is needed to verify the effect on the actual course.

## Previous fork integration test status

**Four simulated cases failed in the earlier controller.** That test used
0.20 m/s. Each disturbance runs independently with the original acceptance
limits. Compared with fork develop at `3109bae`, left drift RMS fell from
1.061 to 0.350 inches and S-bend RMS from 1.232 to 0.325 inches. Both drift
directions and both curve exits pass. No tractor or GPS replay was tested.

The abrupt reversal switches the modeled side load from −16 to +16 cm.
The reference model now peaks at 4.55 inches (previously 6.27), above the
3-inch limit. All three motor models meet the 8-second reversal recovery
limit but miss both the 6.5-inch peak and the under-4.8-second exit limits.

| Motor | Peak (in) | Reversal recovery (s) | Exit before (s) | Exit now (s) |
|---|---:|---:|---:|---:|
| Keya | 7.68 | 6.7 | 9.9 | 5.5 |
| Cytron | 7.72 | 6.6 | 9.8 | 5.4 |
| Danfoss | 7.79 | 6.5 | 9.5 | 5.4 |

Reproduce the course checks with
`dotnet test Tests/AgOpenWeb.VehicleToolScenarios.Tests --filter FullyQualifiedName~PassiveCourseTests`.
The integration run used .NET SDK 10.0.100. Recheck with the repository SDK and
run the full contribution harnesses before proposing an upstream change.

## Quick start

1. [Enable passive guidance](#enable-passive-guidance) before starting the host. Correction starts off.
2. Open **Tool Configuration → Passive**. Check the implement geometry, antenna measurements and maximum correction under **Antenna and correction limits**.
3. For a software trial, open the [drill simulator](#drill-simulator) with steering hardware disconnected. For receiver setup, see [GPS connection](#gps-connection). The implement uses UDP **9990**.
4. Check the [conditions for correction](#when-correction-runs). On the display holding control, tap the **T wheel** below AutoSteer to toggle Passive. Hold it for about half a second to adjust aggressiveness.
5. For corrections, follow [Predictive feedback](#predictive-feedback). Leave the T wheel off to monitor only.
6. Watch the [implement lightbar](#lightbars) to see where the drill is relative to the pass. The antenna globe can appear with Passive off. It shows position availability, not RTK quality.

**If the implement loses its fix**, Passive disengages. Tractor guidance can continue
on its normal target while its own requirements are met. Once the implement signal
is healthy, check the drill position and tap the T wheel again when safe. Signal
recovery alone leaves Passive off.

## Record a guidance test

1. Park safely and verify the tractor and implement fixes. On the display holding control,
   open **Tool Configuration → Passive → Record Guidance Test**. Check that the fix count
   advances. Recording alone does not engage steering, activate Passive or start calibration.
2. For the first check keep AutoSteer off. Verify that the recorded coordinates and speed
   make sense before attempting a supervised drive. For a comparison, use separate runs
   over the same path at similar speeds. Note the direction, soil conditions and where
   the drill appeared to wander. Keep the operator free to take over.
3. Park and tap **Stop and save test**. Wait for **Saved** and check the number of fixes.
   **Partial** means storage fell behind. **No GPS samples** means the file has only headings.
   Each recording ends automatically after one hour. A new recording creates a new file.
4. Copy the CSV from **Documents/AgOpenWeb/GuidanceTests** on the host computer to USB.
   With a custom data root use `AGOPENWEB_DATA/AgOpenWeb/GuidanceTests`.
   The files include precise field locations. Share privately and delete when no longer needed.
   The recorder does not upload files or provide live viewing.

Each row corresponds to a completed tractor GPS cycle. Times are UTC host timestamps.
The implement timestamp can repeat between receiver updates. Check fix quality and age.
`implement_xte_m` is blank when the working-center error is unavailable, including when
Passive is off. The implement coordinates are antenna readings. Model coordinates describe
the calculated tool pose. The hitch angle estimates implement heading minus tractor heading.
A course over ground may differ from true implement yaw, particularly at low speed.

`tractor_xte_m` is the guidance error against the current steering target. Use
`implement_xte_m` for tracking against the fixed pass. Steering command is the guidance
setpoint. Check engagement before interpreting it. Actual angle is blank without a recent
module report (500 ms), or comes from the virtual wheels in virtual-only simulation.
Use `source` to separate SIM and LIVE. Check calibration_matches before using response times.
The controller column identifies the selected mode. An armed mode can still output zero.

## Guidance diagnostics and simulator checks

Open **Tool Configuration → Passive → Guidance diagnostics** to inspect the tractor and implement errors, feedback correction, path correction, final tractor offset, GPS age, roll and processing time. The final offset includes any damping and limits. It changes the tractor target while the pass stays fixed.

With the simulator disconnected from steering hardware, open **Drill → Simulated GPS**. Select a normal fix, up to 2 cm of lateral noise, a 300 ms delay, or signal loss. The receiver selection is locked during calibration. Loss disengages Passive. Restore Normal and tap the T wheel to engage again. These controls affect the simulated observation only.

For developer details, see [how the GPS worker and host divide responsibility](ARCHITECTURE.md#passive-implement-guidance).



## Enable passive guidance

Passive guidance is off by default. To try it on Windows, close AgOpenWeb and
start the host from PowerShell in the folder containing the executable.

```powershell
$env:AGOPENWEB_FEATURES = "passive"
.\AgOpenWeb.Desktop.exe
```

If you use other features, add `passive` to their comma-separated list. The
development option `all` includes passive guidance. Restart without `passive`
or `all` to disable it. The host leaves saved tool settings in place, keeps
the implement GPS listener closed and refuses passive commands when disabled.

With the feature available, the T wheel, Passive tab, implement lightbar and
drill simulator are available together. Curve Compensation stays a per-tool
setting. The globe can appear with the T wheel disengaged when the
simulator has a tool pose or the receiver has a fresh position. A no-fix
message or more than 1.25 seconds without a new fix clears the live globe.

## What it does

The controller compares the implement working point against the selected pass,
including the pass offset and nudge on saved curves. It adjusts only the tractor
target. The Passive switch in Tool Configuration is a per-tool master. Off hides the T
wheel, stops calibration and clears correction. On shows the wheel without engaging it.
Profiles without a saved master setting show the wheel by default. Loading a profile
always starts with correction off. The implement lightbar remains available in both
states when the lightbar is enabled and a usable implement fix and pass are available.
Monitoring does not require AutoSteer. A displayed distance does not certify RTK quality.

## Drill simulator

With the passive feature enabled, `DrillMotionSource` creates a fresh drift model
each time SIM starts. The tool writer samples it once per update. The working point,
sections and simulated GPS use that displacement, and the map applies the same sample
when projecting from the latest hitch. The drawbar geometry stays independent of drift.
Stopping SIM invalidates the last sample immediately, even before the next tool update.

The virtual receiver uses the displayed section centre, drawbar heading and antenna offsets.
Level ground adds zero drift. A bend can still pull the trailing drill inside the tractor path.
The magenta pass stays fixed while the tractor follows a separate steering target.

With SIM enabled and hardware steering disabled, open **Drill**. Select Level, Left, Right
or Rolling, then **Apply drift**. Positive drift is implement-right. Variation adds a sine
wave with one cycle per selected travel distance. Response is the time to reach about 63%
of a step in drift. These are simulated lateral displacements, not a soil or force model.
The injected displacement affects section coverage. Use a test field. Level clears the
disturbance immediately. Switching off simulation clears the settings.

Engage AutoSteer and Passive and drive above 0.7 m/s. The 30-second graph plots signed
implement error with right above zero. RMS uses only valid samples while the panel is open.
Clear the graph between runs. Stopping clears passive correction. Live operation requires
a separate UDP receiver and never reads a virtual fix.

### Passive tab and driving controls

Open **Tool Configuration → Passive**. Tap the T wheel to toggle Passive. Hold it for
about half a second to adjust Aggressiveness without toggling guidance. The popup closes
after six seconds or a tap outside. Both sets of − and + buttons adjust the same tool
setting in 5-point steps from 50% to 150%. This scales predictive feedback gain.
The maximum correction and antenna measurements are under **Antenna and correction limits**.

**Curve Compensation** adds a calculated tractor path to predictive feedback.
With it off, feedback remains active on curves when armed. Live prediction requires
a matching live calibration. The software simulator can use a 1.2 second estimate.
Inside trim adds up to 5 cm outward, limited to 25% of geometric offset.

To measure the delay, select a trailing implement with hitch-to-wheel distance above
0.5 m. Disable simulator control of real steering. Apply Level in SIM → Drill and drive
a straight AB pass at steady working speed with AutoSteer engaged, the master on and the T wheel off. When centered,
tap **Calibrate Implement** on the Passive tab. The simulator briefly introduces 25 cm of
right drift, clears it, waits for two seconds of centered travel, then applies 25 cm of
left drift. Hold steady speed throughout. Each test times tractor motion opposite the
drift to 63% of a fixed 5 cm simulator step. Both must succeed. Curve preview
uses the mean delay. The host saves both times for comparison.

### Live Implement Response Calibration

**Experimental and unverified on machinery.** Use only in a controlled test area with a
qualified operator at the controls, clear of people, equipment, edges and obstacles.
Confirm the physical steering override works first. A target of 10 cm each way does
not bound actual travel. Disengage AutoSteer immediately for unexpected movement.
Cancel removes the test target and allows ordinary guidance to continue.

With SIM off, select the tractor and trailing tool profiles and verify antenna and hitch
measurements. Both receivers must have RTK fix. On a clear straight AB pass with
AutoSteer engaged, the master on and the T wheel off, maintain 0.7–3 m/s. Start centered, select **Calibrate
Implement** on the Passive tab and review the steering confirmation.

1. After two seconds centered, the tractor target moves 10 cm right of its normal
   position. The implement pass stays fixed. Feedback pauses during this maneuver.
2. The test times the tractor to 63.2% of the requested movement. Before commanding
   a return, the tractor and implement must both be 9–11 cm out, within 1 cm of each
   other. Each left displacement must match its right counterpart within 1 cm.
   Tractor heading must be within about 0.51° of the pass. For at least one second,
   each position must span at most 8 mm with net lateral speed at most 5 mm/s.
   This checks implement travel from GPS positions and does not measure implement yaw.
3. Recovery time ends when the implement returns within 2.5 cm and stays there.
   Both tractor and implement must settle for two seconds before the left test or completion.
4. A speed change over 15%, a turn, a different pass, invalid RTK, disengagement or a
   timeout interrupts the test. An incomplete run leaves the last saved result intact.

The tractor must reach 63.2% of the step within five seconds. On each side,
the outward time limit is the measured tractor response plus the time to travel
2.6 drawbar lengths at the starting speed plus two seconds, bounded to 10–30 seconds.
After ten seconds the tractor must be at least 7.5 cm out and the implement at least
5 cm out. From ten seconds onward, two-second progress checks require at least
2 mm of movement toward the target while the implement is short of 9 cm.
Recovery must occur within 15 seconds and settling must finish within 17 seconds.
Plan clear straight travel for up to 109 seconds plus stopping room. Side draft or
noisy GPS can prevent a match. Cancel if the rig cannot settle safely.

The display lists right and left tractor and recovery times in seconds. The host saves
them per equipment pair in `Calibrations/live-response.json`. Repeat after changing steering or geometry.

### Predictive feedback

This is an experimental live steering option for trailing implements. No simulator is
required. Verify the physical steering override and both receiver positions before
testing in a clear area. Keep the operator at the controls. The tractor may steer
off the implement pass or steer back toward it immediately when correction clears.
Disengage AutoSteer if motion is unexpected. A target limit does not guarantee clearance.

1. With SIM off, select the correct equipment pair. Complete the two-sided live
   calibration above. A simulated result cannot enable this mode.
2. With AutoSteer engaged and the T wheel off, enable the master in **Tool Configuration → Passive**.
   Enable **Curve Compensation** for a calculated tractor path on saved curves.
3. Tap the **T wheel** once. Check for **Predictive live ·
   calculated path**. With Curve Compensation off the display says **feedback only**.
   The aggressiveness buttons adjust feedback strength while driving.
4. Tapping **T** again returns the passive target to zero. Tractor AutoSteer
   may stay engaged and steer toward its nominal pass. There is no fallback controller.

Predictive feedback updates on fresh implement fixes. It estimates movement still
in progress using tractor displacement, speed, drawbar length and the mean tractor
and implement recovery times. It has no four-second wait. It uses a 6 mm predicted
error deadband. On curves, the preview follows a tangent to the fixed pass and uses
an equivalent drawbar length for hitch and working-point offsets. This approximation
needs field validation, especially with an offset hitch or on reversing curves.

In live and virtual predictive mode, straight-line corrections soften near the pass.
The feedback multiplier rises from 40% at 15 mm predicted error to 125% at 60 mm,
relative to the selected aggressiveness. Position and velocity filtering respond
faster as the previous filtered error grows from 8 to 33 mm. On curves with Curve
Compensation enabled, this adaptation fades out as either the calculated or applied
preview reaches 25 mm in magnitude. It returns as both fall toward zero. With Curve
Compensation off, curved tracks retain the original feedback. Repeated implement
fixes do not trigger extra corrections. The T wheel toggles predictive correction.

**Predictive correction limits** apply in live and virtual predictive mode. Check
**Maximum tractor correction** and clearance before arming. A previous setup with a
1 m maximum now allows the calculated path alone to request that full metre.

| Component | Limit in either direction |
|---|---|
| Calculated path including inside trim | Smaller of 1 m and the configured maximum |
| Feedback correction | Available distance to the combined limit in the requested direction |
| Combined target | Maximum tractor correction |
| Combined target change during normal tracking | 20 cm/s, at most 2 cm per fix |

The target limits describe commands, not actual tractor travel. A smaller configured maximum
takes effect immediately. Disengagement or a fault can remove the target immediately.


On a straight pass, feedback can use the entire configured maximum. With a 1 m
maximum and a 35 cm calculated target to the right, feedback can add up to 65 cm
to the right. Leftward feedback first cancels that 35 cm, then can move the target
up to 1 m left of the nominal tractor position. The implement pass remains fixed.
The 1 m calculated path ceiling still applies even if the configured maximum is higher.
If draft exceeds the available correction, tracking error can persist. Monitor the
implement and disengage AutoSteer if tracking is unacceptable.

The predictive selection lasts for one T-wheel engagement. Live loss of eligibility
(including a turn, reverse, AutoSteer disengagement, speed below 0.7 m/s, invalid
RTK, an implement fix older than 0.5 seconds or changed calibration geometry)
clears the target and disarms Passive. Resolve the issue and tap the T wheel again when safe. Normal tractor guidance may continue.

The T wheel in software SIM estimates implement lag from drawbar
length and speed. It uses the matching simulator tractor calibration or a 1.2 s
default. The selection clears on mode changes. It is unavailable when SIM drives
a steering module.

### Calibration storage

For simulation, select the tractor and implement profiles before starting calibration. The host keeps
both response times and their mean in `Calibrations/passive.json` under the tools
directory. Each pair has a separate record. For example, calibrating Tractor B with
the drill leaves Tractor A's drill calibration intact.

- **Not calibrated** means the selected pair has no saved result.
- **Recalibration recommended** means the current steering method, response settings
  or measured geometry differ from the saved values. Curve prediction uses the
  1.2-second default until a matching result is available. Recalibrate after changing
  tractor steering response. Adjusting Passive aggressiveness alone is fine.
- **Single side** identifies an older result. Repeat the test to measure both directions.

Aggressiveness and Curve Compensation stay in the tool profile. A legacy calibration
embedded there keeps its original tractor association and moves to separate storage
on the next save. Back up the calibration file alongside the profiles when moving to
another display. Exporting the tool profile alone excludes the new records.

### Curve prediction

Curve Compensation uses the nominal pass tangent, measured tractor response and
implement geometry. The combined target stays within Maximum tractor correction.
Sharp transitions, articulation and soil dynamics can differ from this model.

The automated S-course comparison uses a 55 m radius, a 1.2 s first-order tractor model
and a constrained trailer. Its exit RMS covers 10 seconds per exit. These results are
model tests and do not establish real tractor performance.

## GPS connection

With Passive Guidance enabled, Data quality lists the implement GPS separately from the tractor. It checks arrival gaps, position rate, fix timestamps and rejected sentences on UDP 9990. Both receivers use the configured GPS update rate. A slower implement receiver can therefore trigger a rate warning. The shared monitor reports faults in the status frame, log and diagnostic dump. These live checks are idle in simulation.

Warnings alone do not disengage steering. The separate signal safety check drops Passive on loss of a usable implement fix. Tractor guidance remains available. Once the signal recovers, tap the T wheel to resume Passive.

The implement receiver has its own UDP listener on port **9990**. On the drill-side AiO,
select **Module role → Implement**, save, and restart; Renato's [v4.5 AiO Teensy firmware](https://github.com/renatorgr/Boards/tree/main/Firmware/v4.5_AiO_WEB)
sends the implement receiver's GPS to UDP 9990. For Passive with a dual UM982,
use the matched drill firmware with the `D0/D1` attitude flag described below. The tractor AiO remains in Tractor role and
continues to send tractor GPS to its normal port. Standard GGA/GNS + VTG + HPR streams can
also be sent directly to UDP 9990.

This uses Renato's firmware as a separately licensed hardware component; its source is
not copied into this AgOpenWeb branch. The separate-port arrangement follows the approach in
[Renato's AgOpenWeb PR 484](https://github.com/renatorgr/AgOpenWeb/pull/484), with independent
GPS receive/routing code here.

If the UM982 stream is sent directly to the AgOpenWeb computer, target UDP 9990. The
tractor's ordinary GPS stream alone does not supply implement position.

### RTK corrections for both receivers

The tractor receiver and drill UM982 both need RTK corrections. On a shared two-AiO subnet,
open **Network IO → Broadcast corrections** so RTCM is sent to the subnet broadcast address
on UDP 2233 and both AiO boards can forward it to their attached receivers. With this option
off, AgOpenWeb normally unicasts RTCM to the most recent tractor GPS source; that would not
feed both receivers. Confirm both AiO boards are configured to accept and forward RTCM on
UDP 2233.

The receiver accepts these formats:

| Receiver output | Expected sentence(s) | Behavior |
|---|---|---|
| AiO single antenna and IMU | `$PANDA` | Position, speed, fix quality, IMU heading and roll; no dual heading |
| AiO dual GNSS | `$PAOGI` | Position, speed, fix quality, dual heading and roll, and a required `D1` attitude flag |
| UM982 / Bynav dual GNSS | `$KSXT` | Single sentence containing position, speed, fix and dual heading; roll is used when heading quality is fixed |
| UM982 standard output | `$GGA` or `$GNS` + `$VTG` + `$HPR` | Joined by UTC epoch; HPR provides dual heading and fixed-solution roll |

The standard set can arrive in one datagram or as separate whole-line datagrams. All
sentences need valid checksums. An incomplete standard set does not produce a fresh fix.
The implement listener does not currently decode UM981 `INSPVAX` logs, raw serial data,
RTCM, or arbitrary proprietary outputs.

For a direct UM982 feed, send native `KSXT` or the standard `GGA` + `VTG` + `HPR`
set to UDP 9990, never to the tractor's GPS input. The receiver must have a valid RTK
correction source. See [GPS receiver setup](GPS_RECEIVERS.md) for heading offset and
bridge details.

In Implement mode the modified v4.5 AiO appends work switch, GPS and attitude
ages in milliseconds, then the attitude flag. Examples are `W1,G10,A20,D1`
for PAOGI and `W0,G10,A5,I1` for PANDA. The age fields must both be under
300 ms. D1 requires raw fixed dual heading and usable roll. I1 requires fresh,
unfrozen IMU data and usable heading. Check alignment manually before enabling tilt.

Live loss of implement RTK, stale packets (over 1.25 s), D0, I0, or unusable
required attitude switches Passive off. Check the drill and tap the T wheel once
the signal is healthy. Loading a profile leaves Passive off. Normal tractor
guidance continues on the original pass if its own steering checks pass.
The tractor may steer back toward the pass as soon as its offset clears.

Legacy drill firmware that sends `$PAOGI` without the flag needs an update before
Passive can use that feed. This requirement is limited to the implement listener;
tractor GPS firmware and input are unchanged.

## Measuring offsets

With the implement straight and level, identify the midpoint of the working width.
Measure right and left while facing the direction of travel.

| Setting | How to measure it | Example |
|---|---|---|
| Physical tool offset | From the tractor centerline to the working center when aligned | 6 in right |
| Passive antenna offset | From the working center to the antenna | 12 in right |
| Maximum tractor correction | Limit on the additional correction Passive may request | Choose a limit appropriate for the available clearance |

If the working center is on the pass, the antenna in this example is 12 inches right of
the pass. The tractor would normally be 6 inches left. If steady drift carries the drill
another 4 inches right on a straight pass, the ideal tractor position is 10 inches left.
The antenna measurement tells the software where the working center is. Adding it again
to the tractor target would put the drill off the pass.

Enter the actual geometry once. Leave hillside drift out of the physical offset.
Turning off Passive restores ordinary tractor guidance with the configured tool offset.

## Settings

Open **Tool Config → Passive**:

| Setting | Meaning | Default / range |
|---|---|---|
| Passive implement guidance | Show or hide the T wheel. Turning the master off clears correction | Visible by default, correction off |
| Aggressiveness | Strength of implement correction | 100% by default, 50% to 150% in whole percentages |
| Antenna forward / rearward | Signed distance from implement working point to antenna; forward is positive | −20 m to +20 m |
| Antenna right / left | Signed distance; right is positive | −10 m to +10 m |
| Height above working point | Vertical distance from working point to antenna; set to zero to disable tilt projection | 0 m to 10 m; default 0 |
| Maximum tractor correction | Maximum additional tractor steering offset | Default 1.0 m; 0.1 m to 3.0 m |

Enter antenna offsets from the implement's working point, not from the hitch. Measure with
the tool level. A nonzero height requires heading and roll from the same fix. By default
only dual-GNSS attitude qualifies (`$PAOGI`, `$KSXT`, or fixed `$HPR`).

For a single implement antenna, **Tool Config → Passive → Antenna and correction limits → Use calibrated PANDA IMU for tilt**
allows `$PANDA` heading and roll for that implement profile. This option defaults off.
Verify the IMU reports true heading in both directions and positive roll when the antenna
leans right. Raw yaw relative to startup is unsuitable. Some boards send zeros when the
IMU is missing. Legacy PANDA without the I flag cannot distinguish those from a level implement pointing north.
Leave the option off if the source cannot guarantee calibrated attitude and signal loss
with missing or invalid values. The option does not override dual receiver validity flags.
Changing tilt source clears learned correction.

## Lightbars

The normal, wider lightbar reports tractor cross-track error. When Passive is enabled and
a fresh implement GPS error is available, a second, narrower nine-segment bar appears just
below the pass label. The lower bar shows the implement working point's error from the selected pass;
it is not derived from the tractor GPS or the modeled hitch/tool position. It uses the
configured lightbar centimetres-per-cell setting, with the same left/right steering
direction convention as the main bar. The lower bar is hidden when Passive is off or the
implement fix is unavailable or stale. Both bars follow the existing Guidance Bar and
Light Bar display settings.

## When correction runs

Correction is applied only when all of these are true:

- AutoSteer, the master and the T wheel are on for this trailing tool.
- Live prediction requires matching live calibration and a fix no older than 0.5 seconds.
- The tractor is moving forward on an AB line or supported saved curve.
- The tractor and implement are moving at least 0.7 m/s.
- In live operation the tractor must be RTK fixed and pass its configured GPS quality checks.
- The implement fix is quality 4 (RTK fixed) and was received within 1.25 seconds.
- The implement working point can be projected from the antenna position using the
  configured lever arm and available heading/roll.
- Tractor and implement positions are within 100 m of one another.
- The pipeline is not in reverse or a headland/YouTurn.

Reverse, turns, pass changes, stale or invalid GPS, disabled correction, and unsupported
tracks clear the learned correction. Tractor guidance continues using its normal target line
when passive correction is unavailable.

## Controller behavior

Predictive feedback is the sole passive controller. It estimates steady draft from the
implement error, its rate of change and the previous hitch position. Two 0.35-second
filters smooth the bounded draft estimate. During near-line disturbances,
the target accounts for lateral tractor motion and displacement from the
estimated steady position. As motion subsides near the pass,
it holds fine correction below 3 mm of estimated residual and resumes above 12 mm.
The calculated curve path can still change while fine correction holds.
The maximum additional tractor correction is adjustable in Tool Configuration.

The implement GPS is projected from antenna position to the working point using the
heading-based forward/right lever arm. If antenna height is nonzero, roll also projects that
height laterally. Positive roll follows the implement-right convention used by the receiver
protocol. Confirm heading direction, antenna offsets, and roll sign before field use.

## Tests and current validation

The [local regression checks](TESTING.md#passive-guidance-checks) exercise signal loss,
offsets, profile storage and operation with Passive disabled. The complete upstream
harness comparison and field validation remain outstanding.

### Combined offset test

In the earlier baseline simulation, the planter was 6 inches right of center with its antenna another 12 inches
right. A 6 m drawbar followed a tractor moving at 2 m/s with a modeled 1.2 s response.
The table shows mean working-center error during the final 30 seconds with 4 inches
of right drift. Left and right are relative to travel.

| Course | Passive off | Passive on |
|---|---:|---:|
| Straight, either direction | 4.00 in right | 0.12 in right |
| 100 m radius arc, A to B | 11.31 in right | 0.08 in right |
| Same arc, B to A | 3.33 in left | 0.14 in right |

Moving the simulated antenna to the center and updating its setting produced the same
mean errors to six decimal places. The test uses production feedback and models the
tractor response. It does not exercise a steering motor. The remaining straight error
and the difference between turns are open tuning questions.

### Historical simulated hillside results

These results predate predictive-only operation.

The simulator met the provisional RMS tracking goals in 16 of 19 scenarios. The three motor models missed the one-inch goal during an abrupt reversal. Each used a 6 m drawbar at 2 m/s. Times below measure how long the drill took to return within one inch and stay there.

| Simulated steering | Reversal RMS (in) | Peak (in) | After reversal (s) | After load removal (s) |
|---|---:|---:|---:|---:|
| Keya | 1.73 | 6.31 | 7.0 | 4.4 |
| Cytron | 1.74 | 6.35 | 7.0 | 4.4 |
| Danfoss | 1.75 | 6.42 | 6.9 | 4.4 |

### Reproduce the checks

Run the focused draft compensation and disabled-feature tests from the repository root.
`DisabledPassiveTests` drives the synchronous GPS pipeline twice with the master switch off.
The second drive leaves Passive armed in the configuration with simulated drift, a lost
receiver and an offset antenna. Each pair must produce identical steering, tractor and
tool positions, pass selection, displayed track points, goal points and section states.
The six cases cover AB and curved passes with physical offsets of zero and six inches
in either direction. These are simulated northbound drives with a trailing tool.

```bash
dotnet test Tests/AgOpenWeb.Services.Tests/AgOpenWeb.Services.Tests.csproj \
  --filter 'FullyQualifiedName~DraftCompensation|FullyQualifiedName~DisabledPassiveTests'
```

Run the [Vehicle and Tool passive course](../Tests/AgOpenWeb.VehicleToolScenarios.Tests/README.md#passive-guidance-course) to compare tracking with and without Passive. Check the findings as well as the test exit code. The motor trials model wheel response and hitch motion on AB lines with a separate pure pursuit test driver. They do not establish live performance or validate steering hardware. The virtual straight-pass trim is excluded when receiver faults are injected, so those cases exercise fallback feedback.

These checks use generated fixes, captured field definitions, and simulated paths. They do
not verify your specific UM982 configuration, bridge/Teensy wiring, radio/network delivery,
field sign conventions, or actual tractor/drill response. No on-tractor test has been
reported for this implementation.

## Licensing notes

The AgOpenWeb repository's [LICENSE.md](../LICENSE.md) is Apache-2.0, which GitHub uses to
display the repository license. Historical controller attribution is preserved in
[NOTICE](../NOTICE). The implement GPS receiver,
working-point projection, curve handling, and AgOpenWeb integration are maintained in this
repository under its Apache-2.0 license. Renato's separate firmware remains separately licensed
and is not copied into this repository.
