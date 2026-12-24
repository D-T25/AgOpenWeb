# Passive Implement Guidance

**Last updated: December 16, 2026**

Experimental passive implement draft correction for AgOpenWeb. This document describes
the current branch implementation, its GPS connection, settings, operating gates, tests, and
known limits.

## What it does

The implement's GNSS receiver measures the implement working point relative to the selected
guidance pass. AgOpenWeb continuously adjusts the tractor's guidance line to reduce that
error. The controller does not steer the implement directly or change its geometry model.
Correction is off by default and shares the Tool Config **Passive** switch.

The map's right-side toolbar also has a **PASSIVE TOOL** button directly below the
AutoSteer button. It toggles the same setting as Tool Config → Passive and is green when
enabled. Like the other toolbar controls, it only accepts input from the client holding
control.

The feature supports straight AB passes and supported saved curves. Curve correction
compares against the selected parallel curve, including pass offset and nudge. The current
work has not been validated on a tractor or drill.

The built-in simulator generates a virtual RTK-fixed fix with dual heading. A single trailing
tool uses the simulated working centre and heading, including the lateral section offset.
It waits for the tool pose to be ready. Other mounts retain the synthetic 20 cm right drift.
Live guidance rejects simulator fixes and switching source clears the correction.

## GPS connection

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

For a drill AiO running the matched firmware, `$PAOGI` ends in `...,W0,D1*hh` or
`...,W1,D1*hh` when the dual-antenna attitude is fresh and fixed. The `W` field
still describes the work switch. `D0` means the drill's heading or roll is unavailable;
the position may stay RTK fixed. Missing, invalid or duplicate `D` flags also pause
Passive and clear its correction. The lightbar reports the pause; normal tractor
guidance stays on the original pass. Genuine zero roll with `D1` is valid.
Legacy drill firmware that sends `$PAOGI` without the flag needs an update before
Passive can use that feed. This requirement is limited to the implement listener;
tractor GPS firmware and input are unchanged.

## Settings

Open **Tool Config → Passive**:

| Setting | Meaning | Default / range |
|---|---|---|
| Passive implement guidance | Master enable | Off by default |
| Antenna forward / rearward | Signed distance from implement working point to antenna; forward is positive | −20 m to +20 m |
| Antenna right / left | Signed distance; right is positive | −10 m to +10 m |
| Height above working point | Vertical distance from working point to antenna; set to zero to disable tilt projection | 0 m to 10 m; default 0 |
| Trailing tool aggressiveness | Blends approach and tracking gains for single trailing tools | 0 to 100%, default 50% |
| Maximum line correction | Maximum additional offset to the guidance line | Default 1.0 m; 0.1 m to 3.0 m |

Enter antenna offsets from the implement's working point, not from the hitch. Measure with
the tool level. Use the configured display units. When height is nonzero, the same fix must
provide valid dual-GNSS heading and roll (`$PAOGI`, `$KSXT`, or fixed `$HPR`); otherwise the
controller clears its learned correction and waits for a suitable fix. `$PANDA` alone is
not enough for height/roll compensation.

## Lightbars

The normal, wider lightbar reports tractor cross-track error. When Passive is enabled and
a fresh implement GPS error is available, a second, narrower nine-segment bar appears just
below it. The lower bar shows the implement working point's error from the selected pass;
it is not derived from the tractor GPS or the modeled hitch/tool position. It uses the
configured lightbar centimetres-per-cell setting, with the same left/right steering
direction convention as the main bar. The lower bar is hidden when Passive is off or the
implement fix is unavailable or stale. Both bars follow the existing Guidance Bar and
Light Bar display settings.

## When correction runs

Correction is applied only when all of these are true:

- The feature is enabled and autosteer is engaged.
- The tractor is moving forward on an AB line or supported saved curve.
- The tractor and implement are moving at least 0.7 m/s.
- The implement fix is quality 4 (RTK fixed) and was received within 1.25 seconds.
- The implement working point can be projected from the antenna position using the
  configured lever arm and available heading/roll.
- Tractor and implement positions are within 100 m of one another.
- The pipeline is not in reverse or a headland/YouTurn.

Reverse, turns, pass changes, stale or invalid GPS, disabled correction, and unsupported
tracks clear the learned correction. Tractor guidance continues using its normal target line
when passive correction is unavailable.

## Controller behavior

The implement follows the selected pass and nudge. The tractor target separately accounts
for lateral tool offset. For a single trailing implement the controller uses the configured
hitch, wheel pivot and working point. It samples the saved curve ahead, estimates outward
displacement from the tangent and allows 0.8 seconds for tractor response. Near open ends
without enough path it falls back to feedback. This is a local approximation.

One aggressiveness setting adjusts both phases. Larger errors use an absolute correction
that tapers as the tool approaches the pass. Near the line the controller estimates persistent
side draft from implement motion and tractor displacement relative to the curve.
It holds the learned trim when predicted error falls below 3 mm and releases it at
12 mm. The curve target continues updating during a hold. These thresholds apply
to the filtered prediction, not a guarantee of measured accuracy. The response estimate includes tow length divided by speed. Corrections
are limited to 0.10–0.20 m/s and the configured maximum. Changing geometry or tuning clears
the learned state. Fixed and tank-between tools retain Twol interval feedback.

The operator gets one notice when the offset stays at the limit for two seconds with at
least 2 cm of error in the direction requiring more correction. Check the geometry and
available clearance. A limit warning does not establish that a larger offset is safe.

The predictor changes the line target only. It does not solve a full tractor trajectory,
measure steering rate limits or calibrate response from field data. Test in simulation
before considering use on machinery.

The implement GPS is projected from antenna position to the working point using the
heading-based forward/right lever arm. If antenna height is nonzero, roll also projects that
height laterally. Positive roll follows the implement-right convention used by the receiver
protocol. Confirm heading direction, antenna offsets, and roll sign before field use.

## Tests and current validation

The focused draft compensation test command is:

```bash
dotnet test Tests/AgOpenWeb.Services.Tests/AgOpenWeb.Services.Tests.csproj \
  --filter 'FullyQualifiedName~DraftCompensation'
```

These checks use generated fixes, captured field definitions, and simulated paths. They do
not verify your specific UM982 configuration, bridge/Teensy wiring, radio/network delivery,
field sign conventions, or actual tractor/drill response. No on-tractor test has been
reported for this implementation.

## Licensing notes

The AgOpenWeb repository's [LICENSE.md](../LICENSE.md) is Apache-2.0, which GitHub uses to
display the repository license. The fallback feedback controller is adapted from Brian
Tischler's Twol project, commit
[`cce4944`](https://github.com/D-T25/Twol/commit/cce4944fd60676525e8b802750510c757520c188),
under Apache-2.0, as confirmed by Brian. Attribution and the source-license discrepancy are
recorded in the repository [NOTICE](../NOTICE). The controller source also keeps its
attribution. The implement GPS receiver,
working-point projection, curve handling, and AgOpenWeb integration are maintained in this
repository under its Apache-2.0 license. Renato's separate firmware remains separately licensed
and is not copied into this repository.
