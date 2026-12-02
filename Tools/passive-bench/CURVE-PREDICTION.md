# Experimental passive curve prediction

Branch: `experiment/passive-curve-prediction`.
Reference controller: `d5ba94c289db7089b98a451cfecfecc2c1400232` (same driving
code as the Windows straight-improvements build `b70a00e`).

## Behavior

Continuous now adds short-horizon working-bar prediction during curve entry,
exit and changing-radius bends. Tractor look-ahead is unchanged. Old remains the
default, with its existing behavior. The existing Windows ZIP is not replaced.

The prediction rolls tractor pure-pursuit motion and a single rear drawbar forward
using measured tractor/tool heading, speed, wheelbase, steering limit, hitch,
drawbar and axle-to-working-bar lengths. It evaluates the nominal target and a
10 cm perturbation, then computes a regularized least-squares correction from
predicted working-bar errors. The horizon is hitch-to-working-bar travel time,
bounded to 1–10 s, with integration steps no larger than 250 ms.

The retained draft bias supplies an equivalent steady lateral disturbance. This
keeps the idealized no-slip model from undoing the tractor offset already opposing
soil draft. It does not fit soil parameters or introduce calibration.

Prediction fades with curvature differences between tractor, preview and tool:
a 0.001 /m dead zone rejects sampled-track curvature ripple; full weight occurs
at 0.01 /m difference. The addition is capped at ±30 cm and the combined target
stays within the existing offset limit. Existing Correction Strength still limits
applied-offset slew. Prediction has no retained state of its own.

It runs only for Continuous, geometry enabled, Curve Response above zero, usable
heading and a supported single rear drawbar. No heading, reverse, mounted tools,
front tools or tow-between geometry use the existing behavior. Existing steering,
GPS freshness, minimum-speed, acquisition, profile-reset and U-turn gates remain.
This does not change U-turn planning or implement active steering.

Curve Response still scales the steady geometry term; zero also disables the
predictive addition. The new addition is not a direct multiplier of that slider.
No new settings are introduced. The existing curve component in telemetry includes
geometry plus prediction, keeping the component sum equal to target offset.
`PredictionOffset` and CSV `curve_prediction_m` expose the addition separately;
do not add it a second time to `curve_offset_m` when reconstructing the target.

## Matched transition results

Both reference and candidate use **Curve Response 50**, the same tractor look-ahead,
1 m limits, sensor/plant settings and noise seed. Conditions remain those in
CURVE-TRANSITIONS.md: both directions, 40/80 m radii, 3.6/10.8 km/h,
8/12 m drawbars, flat ground with/without asymmetric draft, three matched seeds.

| Window | Reference mean RMS cm | Prediction mean RMS cm | Pairs improved |
| --- | ---: | ---: | ---: |
| Entry | 10.88 | 8.86 | 65/96 |
| Established arc | 7.06 | 6.74 | 65/96 |
| Exit | 8.88 | 7.39 | 75/96 |
| Settled straight | 2.95 | 2.30 | 81/96 |

These are averages of per-run truth working-bar RMS, not receiver noise or claimed
field accuracy. See CURVE-PREDICTION-RESULTS.csv for every condition. The two exit
pairs worse by more than 2 cm are the left 40 m curve, 12 m drawbar, draft on,
10.8 km/h: seeds 1 and 3 worsen by 3.27 and 2.72 cm respectively.

This is not a universal gain-independent fix. At **Curve Response 100**, the
one-seed comparison gives entry 17.15→15.62 cm, exit 13.27→13.55 cm and settled
4.03→4.44 cm. Use 50 for the intended simulator comparison; saved settings are
not changed automatically. Long-hitch/tight-curve saturation remains a limitation.

The harness now measures tractor distance from the original reference separately
from working-bar error, using the same spatial phase windows. Tractor reference
distance is intentionally nonzero when passive guidance offsets the tractor; it
is not an accuracy target to minimize alongside working-bar error. Trace column
names are included in new JSON output.

## Other validation

- Three-seed broad comparison: 192 trajectories per build. All Old/OFF runs and
  every straight Continuous run match exactly, including traces and metrics.
  Constant-radius curved cases also retain their reference results. The S-curve
  with GPS outage improves mean Continuous RMS from 12.31 to 10.58 cm.
- Finer 5 ms integration, one seed: entry 11.23→9.45 cm; exit 9.05→7.70 cm.
- Heading probe: 42 trajectories per build, 47/47 checks per build. Left/right
  entry curves with dual, GNSS-anchored IMU and position heading all complete.
  Dual left/right RMS 7.92→6.09 / 11.69→9.31 cm; IMU 10.33→9.53 / 11.56→9.30;
  position 11.03→11.08 / 11.90→9.95. Position-only left curve slightly worsens.
- 1,596 service tests pass, 2 skipped; 74/74 existing harness checks pass.
  New tests cover direction/symmetry, draft equilibrium, bounds/fallback behavior,
  and zero Curve Response disabling the prediction.
- Shared desktop build, JavaScript syntax and translation checks pass.
- Segment-bound caching gives identical trajectory metrics and reduces an
  illustrative 1,200-point prediction benchmark from 12.4 to 3.1 ms mean on
  this host (cached P95 8.9 ms). Embedded-device performance is unverified.

Main matched validation: 192 transition, 384 broad, 64 fine-step,
64 response-100 and 84 heading-probe trajectories = 788, excluding pilots and
instrumentation/cache-equivalence reruns. All complete within model bounds.
Model-domain success is distinct from acceptable tracking accuracy.

## Reproduce

Build the harness in reference/candidate checkouts with the same instrumentation:

```sh
dotnet build Simulators/AgOpenWeb.PassiveHarness -c Release -m:1 -nr:false -p:NuGetAudit=false
dotnet Simulators/AgOpenWeb.PassiveHarness/bin/Release/net10.0/AgOpenWeb.PassiveHarness.dll --curve-transitions --seeds 3 --curve-response 50 --output transitions
dotnet Simulators/AgOpenWeb.PassiveHarness/bin/Release/net10.0/AgOpenWeb.PassiveHarness.dll --continuous-compare --broad --seeds 3 --output broad
dotnet Simulators/AgOpenWeb.PassiveHarness/bin/Release/net10.0/AgOpenWeb.PassiveHarness.dll --draft --config Tools/passive-bench/CURVE-PREDICTION-SENSORS.json --output sensors
```

Use `--seeds 1 --step .005` for the fine-step transition comparison and
`--seeds 1 --curve-response 100` for the gain check. The instrumented reference
was also replayed to verify its existing working-bar metrics were unchanged;
cached and uncached candidate metrics matched exactly.

The prediction is an approximate kinematic model with a learned-bias disturbance,
not the independent force-based test plant. No actual implement parameters were
fitted. Native Windows launch and hardware/field operation are not tested here.
