# Passive guidance experiment

This .NET 10 console project runs synthetic steering trials offline. It cannot steer a tractor. It has no connection to GPS, the cab display or a hardware module. It uses a local copy of the predictive controller for comparisons while the application keeps its existing controller.

Run from this directory with the repository SDK.

```sh
dotnet build -c Release
dotnet run -c Release --no-build -- --check
dotnet run -c Release --no-build > results.txt 2> warnings.txt
```

The check exercises warning onset, interruption, release, reversal and invalid data in both directions. The 432 scenarios exercise offset limits. Each row of results repeats the input followed by the metrics below. Warnings go to stderr. To compare another set, pass its file name after `--`.

## Controller

The tractor follows a geometry-based offset. Every 165 ms the experiment estimates sideways slip from the axle position and projects the tractor, hitch, axle and working point along the known curve. It estimates the remaining error if the current correction is held relative to the geometric path. The forecast uses the longer of calibrated response plus two seconds and travel time for the pursuit distance plus half the drawbar.

The adaptive target rate starts from a 0.762 m travel budget divided by the longer of calibrated response and drawbar transit time. It increases by up to 65% for persistent or growing error and returns to baseline as the implement converges. The experimental ceiling is 0.35 m/s. The budget stays fixed across the offset sweep to separate the two effects.

The warning requires a full second at the target limit with forecast demand more than 1 cm farther in the same direction. It clears after half a second without that condition or immediately on direction reversal or invalid input. It never increases the configured limit. A target limit cannot bound the tractor's actual lateral excursion.

## Input columns

Space-separated numbers use decimal points. Use the provided paths and ranges. The model assumes sufficient path ahead and does not handle field ends.

1. Controller mode. 0 is the original bend correction, 1 adds implement feedback, 2 fades it for opening curves, 3 averages geometry, 4 matches tractor lookahead, 5 blends preview distances, 6–10 compare preview timing, 11 blends forecasts and 12 uses full prediction.
2. Pursuit distance in metres
3. Slip coefficient, multiplied by speed and divided by drawbar length for lateral speed
4. Calibrated response in seconds
5. Slip ends at nominal second 100 (persistent), 55 or reverses at 35 for code -1
6. Curvature-dependent pursuit bias in metres
7. Shape, from 0 to 4 in order of opposing arcs, tightening, opening, sinusoidal S and constant radius
8. Turn sign
9. Yaw lag in seconds
10. Drawbar length in metres
11. Speed in metres per second
12. Rate policy. 0 fixed at 0.20 m/s, 1 calculated, 2 calculated capped at 0.20, 3 adaptive with extra braking, 4 adaptive
13. Forecast minimum distance. 0 disables the minimum, 1 adds half the drawbar to pursuit distance, 2 adds a full drawbar
14. Target offset cap in metres

## Output and limitations

Curve peak and RMS cover nominal seconds 10–60. Next come exit RMS (60–75), straight RMS (75 onward), mid-bend RMS (21–28 and 46–58), crossings of opposite sides of a ±1 inch band after 10, startup peak (before 9.6), entry peak (9.6–21), peak from 20–60 and nominal time of curve peak. Errors are inches. Multiply nominal times by 2.0833333333 divided by speed for elapsed seconds.

The remaining fields give maximum permitted and applied rate in m/s, forecast duration in seconds, elapsed seconds at the cap during the curve, first nominal cap contact, maximum absolute target, signed target at peak and maximum absolute tractor displacement in metres, then alert count, total seconds displayed and first alert in elapsed seconds. Missing first events use -1.

The plant and predictor share geometry and ideal positions. Offset saturation explains much of the steady-drift error on tight curves with an 8 m drawbar. Sudden reversals still produced peaks around 9.5 inches at 4.5 mph even with a larger cap. These synthetic results do not establish safe field settings. GPS faults, uncommanded pass changes and steering disconnects are outside this study.
