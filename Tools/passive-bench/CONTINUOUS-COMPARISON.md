# Experimental continuous passive controller comparison

> Reference: the first continuous law in Windows trial commit `9633440`.
> The straight-improvements branch changes that law; see `STRAIGHT-IMPROVEMENTS.md`.

The experiment is opt-in through `PassiveGuidanceInput.ExperimentalContinuous`.
The initial comparison used only that bench flag. The Windows trial now also
exposes `PassiveGuidanceConfig.Continuous` through the tool-profile Controller selector.
Legacy guidance remains the default; firmware is unchanged. All gates, geometry, antenna transform, curve offset,
Pure Pursuit and final offset slew remain shared. Experimental reverse travel
is blocked; legacy reverse behaviour is unchanged. No U-turn/calibration work.

## Run

```powershell
dotnet build Simulators/AgOpenWeb.PassiveHarness -m:1 -nr:false -p:NuGetAudit=false
dotnet Simulators/AgOpenWeb.PassiveHarness/bin/Debug/net10.0/AgOpenWeb.PassiveHarness.dll --continuous-compare --broad --seeds 5 --output continuous-results
```

Open `Continuous-Comparison.html`. CSV/JSON retain all per-seed metrics and
seed-1 traces. `--step 0.005 --seeds 3` repeats the primary seven scenarios at
half the physics timestep. `--timing-check --seeds 3` tests straight rows and
both curve directions at 3.6/10.8 km/h. `--duration` supports 120–600 seconds.
Exit 1 means a domain/experiment check failed, not an accuracy pass/fail;
exit 2 means runtime/argument failure. Existing tracking acceptance targets
remain unchanged and are described in the report. Do not call domain passes
successful tracking. The original regression suite runs without a mode flag.

## Prototype law (fixed before the validation runs)

Feedback target is `bias - Kp*filteredError - Kd*filteredErrorRate`.
The slowly integrated bias survives zero error. Curve compensation is separate.

- Response estimate: absolute hitch-to-bar length / absolute speed, bounded
  1–12 s. This is a starting estimate, not system identification.
- Kp = 0.8 × Tracking/100; Ki = Kp/(2 × response time).
- Kd = 0.6 × response time × Motion/100.
- Error filter: 0.5 s; rate filter: 1 s; clamped rate ±0.5 m/s.
- Integral input is capped at ±0.25 m, with a 5 mm error deadband.
- Integration stops when it would push farther into the combined curve/offset
  saturation. Bias is bounded to twice the offset limit to allow cancellation
  of curve feed-forward. Actual combined command remains within the limit.
- Existing Strength controls final applied slew (default 0.2 m/s).
- Acquire, Interval, Look-ahead and EarlyRetry do not enter the experimental law.
- All state resets with the shared disengagement/invalid-fix/context gates.
  A controller-mode change also resets state. A >2 s or backwards clock gap
  resets the controller's bias/filter state.

No gain sweep or optimization was performed on this controller. An initial
single-seed pilot was retained, followed by unchanged gains across five-seed
validation and separate fine-step/speed checks. Adverse cases are retained.

## Comparison design

Every seed uses identical plant parameters, sensor/noise sequence, speed,
geometry and offset limits for OFF, legacy 4 s, legacy 0 s and continuous modes.
Mass varies ±10% and implement cornering resistance ±20% per seed. Baseline
controls 100, geometry on, both offset limits 1 m, old interval 4 s. Primary
seven conditions: no draft, constant draft, draft reversal, alternating draft,
engagement from 1 m away, right and left 40 m curves, all level. Broad validation
also includes opposite 3° slopes, 12 m drawbar, 2 Hz delayed noisy GNSS,
position-derived heading, IMU heading, soft 25 m curves and a GNSS outage.

The illustrative default plant is 8 m wide / 2,500 kg / 8 m hitch-to-axle with
bar 1.5 m behind axle at 7.2 km/h. It does not represent measured Great Plains,
Monosem or Harriston equipment. Do not infer field accuracy from its centimetres.

Metrics use truth at 10 Hz from 30 s onward. Late RMS is the final 30 s. Initial
peak uses the first 30 s; inspect traces because the 1 m starting error itself
is included. Standard deviation includes responses to imposed draft changes,
not just autonomous oscillation. First-seed chart data are sampled every 0.5 s;
metrics use all 0.1 s samples. JSON records effective physical inputs per seed,
controller reasons, cap/engagement time, steering activity and every failure.

Unit contracts verify retention of draft bias at zero error, conditional
integration at curve saturation, resets, reverse blocking and stale-fix gating.
The full services suite and legacy kinematic/replay suite validate regression.
