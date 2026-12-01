# Continuous passive: straight-row improvements

Branch: `experiment/continuous-passive-straight-improvements`.
Base/reference: `96334404bcd826b1a1f645b53413a57060c955b0` (the downloadable Windows trial).
The reference branch and previously delivered Windows ZIP are not replaced.
These changes affect the selected Continuous controller; Old remains the default.

## Changes

1. **Noise rejection while preserving counter-draft offset.** Tracking enters a
   quiet state only after filtered error stays within 12 mm and error rate within
   8 mm/s for 0.8 s. The wider exit thresholds are 25 mm or 20 mm/s, confirmed for
   0.3 s. Quiet tracking retains the draft bias instead of repeatedly pulling the
   tractor toward zero offset. Proportional/rate dead zones of 8 mm / 4 mm/s also
   reduce noise chasing outside the quiet state. These are fixed experimental
   thresholds, not a claim that measurements are accurate to those distances.
2. **Confirmed draft adaptation.** Integration runs every cycle. When an existing
   bias pushes the wrong way against persistent error, or the implement continues
   moving away, evidence is confirmed for 0.8 s before increasing the integral
   rate. Wrong-way bias uses 3× baseline integration; sustained departure uses 2×.
   Confirmation is not a correction hold. Integration remains conditional on the
   combined curve/feedback limit; the existing applied-offset slew cap remains.
3. **Separate acquisition correction.** Initial error above 15 cm starts capture.
   A temporary proportional addition is capped at 30 cm and fades to zero as
   filtered error approaches 5 cm. Capture reduces draft learning to half rate,
   with a ±10 cm integral input cap, to avoid learning the whole approach as soil
   draft. Once captured, normal tracking retains the learned bias. Reset is still
   required to start a new acquisition phase; this is not an automatic gain fit.
4. **Telemetry.** Acquisition is separate from tracking in the UI/CSV. CSV adds
   acquisition correction, quiet-state and draft-adaptation multiplier. Draft +
   tracking + acquisition + curve equals the limited target; applied offset may
   lag due to the slew limit. The old Acquire slider remains inactive in Continuous.

The hitch-to-working-bar / speed response estimate, bounded 1–12 s, already
existed and is retained. Actual implement dimensions still need verification.
No calibration wizard, U-turn changes, new profile defaults or reverse capability
were introduced. Continuous remains forward-only. Bias/state resets are retained.

## Matched comparison

Reference and revised builds ran the same 16 conditions × 5 seeds × 4 modes =
320 trajectories each. Every paired setup object matches exactly, including
physical parameters, sensor settings, limits, gains, speed and seed. The 240
OFF/Old-4-s/Old-0-s trajectories matched numerically to 1e-12 across audited
metrics. Only Continuous changed. No plant or acceptance limits were retuned.

An initial 3-seed/7-condition pilot (84 revised trajectories) was followed by the
unchanged candidate across the broad comparison, 84 finer-step trajectories and
48 speed checks. Total 856 trajectories across reference, pilot, validation and
follow-up checks. All completed within the model domain; domain checks are not
tracking acceptance or field validation. The CSV is a generated summary of the
matched broad comparison; its columns are metres unless explicitly stated.

Five-seed averages (RMS/SD in centimetres):

| Scenario | Reference RMS cm | Revised RMS cm | Reference SD cm | Revised SD cm | Seeds with lower RMS |
|---|---:|---:|---:|---:|---:|
| Flat straight / no draft | 0.85 | 0.22 | 0.84 | 0.17 | 5/5 |
| Flat straight / steady draft | 3.27 | 2.26 | 2.95 | 2.13 | 5/5 |
| Flat straight / draft changes sides | 9.26 | 7.50 | 8.69 | 7.24 | 5/5 |
| Flat straight / alternating draft | 12.62 | 11.26 | 12.61 | 11.25 | 5/5 |
| Flat straight / engage 1 m off line | 2.46 | 2.31 | 2.33 | 2.20 | 4/5 |
| Flat right curve / 40 m radius | 3.01 | 1.89 | 2.94 | 1.84 | 5/5 |
| Flat left curve / 40 m radius | 4.96 | 3.41 | 4.67 | 3.25 | 5/5 |
| Straight / 3 deg slope | 13.12 | 10.17 | 11.38 | 9.23 | 5/5 |
| Straight / opposite slope | 13.40 | 10.44 | 11.65 | 9.57 | 5/5 |
| Straight / 12 m hitch | 5.81 | 4.89 | 4.81 | 3.99 | 5/5 |
| Straight / 2 Hz delayed noisy fixes | 4.35 | 3.31 | 4.08 | 3.09 | 5/5 |
| Straight / position heading | 6.48 | 6.01 | 2.55 | 2.17 | 5/5 |
| Flat curve / IMU | 2.85 | 2.21 | 2.57 | 1.57 | 5/5 |
| Soft right curve / 25 m | 53.12 | 53.55 | 44.03 | 43.38 | 0/5 |
| Soft left curve / 25 m | 64.80 | 63.61 | 56.65 | 55.64 | 5/5 |
| S-curve / GPS outage | 12.58 | 12.33 | 12.05 | 11.74 | 5/5 |


Mean RMS improved in 15/16 conditions, and in 74/80 individual Continuous
seed-condition pairs. One acquisition seed was slightly worse; all five soft-soil
right-curve seeds were worse. Do not claim universal improvement. Soft 25 m curves
still have roughly 54–64 cm RMS, above the unchanged 30 cm curve target. The
existing ≤20 cm straight / ≤30 cm curve plus ≥30% improvement versus passive OFF
criterion is not relaxed; near-perfect no-draft OFF remains a negative control.

The raw primary metrics start at t=30 s. This includes adaptation/transitions;
variation SD is not a pure self-generated oscillation score. Inspect the first
30 s/complete traces for initial acquisition. A smaller acquisition-window RMS
does not by itself prove a better initial capture, since the reference metrics
mostly describe the period after capture.

The maximum same-seed revised RMS difference between 10 ms and 5 ms physics on
primary cases was 0.00578 m (0.58 cm). Speed checks at 3.6 and 10.8 km/h completed
within bounds. These numerical checks do not identify the true field dynamics.

## Verification

- Services tests: **1,590 passed, 2 skipped**, including 41 passive tests.
- Old kinematic/replay harness: **74/74**.
- Actual backend + web UI: **13/13**, including saved selector, real correction,
  offset-component accounting, CSV fields, observer rejection, mode reset and
  GPS-off reset. Tests use an isolated temporary data directory.
- Desktop build, JavaScript syntax and translation extraction checks pass.
- Unit contracts cover quiet-band bias retention/noise rejection, persistent
  reversal adaptation, acquisition fade, anti-windup, stale/reset and profile
  selection. No field hardware or native Windows launching was tested here.

## Reproduce

Build the reference from the pinned commit into its own output directory before
switching source to this branch. Run both binaries with:

```powershell
dotnet AgOpenWeb.PassiveHarness.dll --continuous-compare --broad --seeds 5 --output RESULTS
```

Use separate output directories for the reference and revised runs. Compare:

```bash
python3 Tools/passive-bench/compare-continuous-branches.py reference/comparison.json revised/comparison.json --csv results.csv
```

The comparator rejects unmatched inputs, domain failures and changes in OFF/Old
metrics. Additional revised checks:

```powershell
dotnet AgOpenWeb.PassiveHarness.dll --continuous-compare --seeds 3 --step 0.005 --output fine
dotnet AgOpenWeb.PassiveHarness.dll --continuous-compare --timing-check --seeds 3 --output speed
```

Build using .NET 10 and the harness project, `-m:1 -nr:false -p:NuGetAudit=false`.
For live UI checks, use `continuous-app.cjs` as documented in the passive-bench
README. The harness uses independent reduced trailer physics, not the interactive
app's simplified side-pull demo model.

## Limits

This is still an experimental source branch. No new Windows ZIP is delivered by
this branch-only change. The existing downloaded trial stays on the reference
law. The test implement/soil coefficients are illustrative, not measured profiles
of the Great Plains drill, custom Monosem bar or Harriston planter. Controls are
100 and offset caps 1 m in the comparison; different gains and short/fast tools
need additional checks. Field logs and measured geometry remain necessary.
