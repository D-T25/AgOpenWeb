# Passive curve entry and exit investigation

Reference application: `b70a00ee72b121611702f2e15bdd82fb88596383`.
This investigation adds an offline transition harness. It does not change the
production controller, defaults, user settings, display, reverse or U-turn behavior.

## Finding

In the independent draft simulation, reducing the existing **Curve Response (%)**
from 100 to 50 helped more than the tested timing changes. This is a manual setting
comparison, not a new control algorithm or automatic calibration.

| Window | Response 100, mean RMS cm | Response 50, mean RMS cm |
| --- | ---: | ---: |
| Entry | 16.89 | 10.88 |
| Established arc | 8.33 | 7.06 |
| Exit | 13.04 | 8.88 |
| Settled straight | 3.88 | 2.95 |

These are averages of per-run RMS across 96 matched trajectories per setting.
Entry improves in 80/96 pairs; exit in 78/96. Some conditions worsen: averaged
across radii, directions, draft and seeds, a 12 m drawbar at 3.6 km/h has exit RMS
12.97 cm at 100 versus 13.52 cm at 50. Inspect the companion CSV rather than assuming
50 is universally better. The 1 m limit can constrain long-hitch/tight-curve cases.
No field validation or universal equipment recommendation is claimed.

For an operator using Continuous, try 50 as a controlled comparison if the current
setting is 100. Keep other settings unchanged and watch entry, exit and settled
tracking separately. Do not copy demo hitch measurements into a real tool profile.
The simulated tests use illustrative parameters, not measurements from the Great
Plains, Monosem/Meisenhelder or Harriston implements.

## Rejected experiments

One-seed, 32-condition pilots compared the reference with:

| Candidate at response 100 | Entry / exit mean RMS cm |
| --- | ---: |
| Reference | 17.15 / 13.27 |
| Freeze draft learning while curvature differs along the hitch/preview | 18.78 / 14.32 |
| Trailing curvature average plus that freeze | 17.02 / 19.73 |
| Trailing curvature average, normal learning | 16.19 / 20.39 |
| Local curvature only | 17.67 / 16.37 |
| Half local-curvature feed-forward | 11.47 / 9.47 |
| Hitch/speed-scaled smoothing, 0.4–2 s | 16.53 / 13.03 |
| Existing response setting 50, reference timing | 11.02 / 9.02 |

The half-strength candidate was beaten by the existing 50 setting. Slower smoothing
slightly helped the pilot transition average but worsened established/settled
tracking. None of these candidate changes is retained in production. Future work
needs a transient path model, evaluated against these separate windows, rather
than just more delay or freezing the draft bias.

## Test design and reproduction

Use the actual TrackGuidanceService and Continuous controller against the existing,
independent force-based DraftPlant. The plant, sensors and controller gains other
than Curve Response stay identical between each matched pair. Conditions:

- Left/right 40 m and 80 m radius quarter-turns, straight before and after.
- 3.6 and 10.8 km/h, 8 m and 12 m drawbars, 1.5 m axle-to-working-bar distance.
- Flat ground, zero or 2% asymmetric soil draft, 1 m straight/curve offset caps.
- Existing 5 Hz GNSS, 150 ms implement delay, 100 ms tractor delay and noise defaults.
- Three matched seeds: mass ±10%, cornering stiffness ±20% around existing defaults.

Measurements use truth working-bar position projected onto the reference path.
Station zero is the start of the turn; arc length A is radius × pi/2:
entry −10..25 m, arc 25..A−15 m, exit A−15..A+30 m, settled A+30..A+65 m.
This prevents an entire-curve average from hiding transition trouble. Raw output
includes phase sample counts, RMS, peak, bias, cap usage and seed-1 traces.
A completed/bounded trajectory is a model-domain check, not an accuracy pass.

```sh
dotnet build Simulators/AgOpenWeb.PassiveHarness -c Release -m:1 -nr:false -p:NuGetAudit=false
dotnet Simulators/AgOpenWeb.PassiveHarness/bin/Release/net10.0/AgOpenWeb.PassiveHarness.dll --curve-transitions --seeds 3 --curve-response 100 --output curve100
dotnet Simulators/AgOpenWeb.PassiveHarness/bin/Release/net10.0/AgOpenWeb.PassiveHarness.dll --curve-transitions --seeds 3 --curve-response 50 --output curve50
```

A finer integration check uses `--seeds 1 --step .005` for both settings.
Validation: 192 matched main trajectories plus 64 finer-step trajectories completed
without domain failures; the existing harness also passed 74/74 checks. Native
Windows execution and real hardware were not tested in this investigation.
