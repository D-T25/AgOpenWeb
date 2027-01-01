# Implement steering comparison

Offline only. Use .NET 10 and this branch of D-T25/AgOpenWeb. Build from this folder. The project references the real steering service using its existing friend assembly identity. It does not talk to equipment. The command examples use a POSIX shell.

    dotnet build
    app=bin/Debug/net10.0/AgOpenWeb.Services.Tests.dll
    dotnet "$app" off baseline > base
    dotnet "$app" combined wheel geometry integral seed > trial
    dotnet "$app" refit > refit.csv
    CHANGE_FIELD=1 dotnet "$app" baseline combined > stress.csv
    dotnet "$app" app untrained > app.csv
    CHANGE_FIELD=1 dotnet "$app" app untrained > changed.csv

Inputs are synthetic. Calibration values print to stderr. All rows assume a lowered, engaged drill on a fresh pass. No hardware, UI, section, headland, acquisition from large error, dropout or disconnect tests.

## Plant and scoring
The plant integrates hitch velocity and the implement yaw constraint at 100 Hz with midpoint steps, a 300 ms wheel delay, yaw gain 0.82/0.85/0.87 and assumed tyre relaxation lengths 0.35/0.70/1 m. A simplified Pure Pursuit tracker runs at 10 Hz with noisy position. Baseline invokes PredictivePath. The app mode invokes CombinedPath. Neither runs the full application stack. Geometry, pass, speed and matched fix times are known. No GPS timestamp errors. Tool and tractor rolls differ. Correct tool roll compensation is assumed in the main set. No source logs or external paper data were imported.

Rig 0 approximates the supplied research with 4.15 m wheels, 3.19 m working pivot and 2.55 m working point at 7 km/h. Rig 1 is hypothetical with 6.096 m wheels, 5.20 m working pivot and 7.01 m working point at 4.5 mph. Both use 2.65 m wheelbase and 1.7 m setback. Fields vary level bias (-5 or -3.5 cm) and roll response (0.83, 1.39, 1.19 cm per degree). The model converts these offsets to a lateral velocity at the working pivot. Steering and slope sign are paired. Reversal is a discontinuous change from +6 to -6 degrees or vice versa at 100 m. Changed trials vary pivot by +0.4/-0.25/+0.18 m, yaw gain to 0.90/0.78/0.83, speed to 1.6/2.3/2.05 m/s and increase tyre relaxation by 0.25 m. They include a 0.4 degree equivalent implement tilt bias and 0.5 degree tractor roll bias. These are assumptions.

Report the mean of equal-weight run RMS values, measured on true working-point displacement between 25 and 170 m by nominal distance travelled. Startup covers 0–25 m, exit 170–200 m. Curves occupy 40–160 m. Crossings count changes across both sides of a one-inch band. Two response settings may yield identical output, particularly with steering off. Rows are deterministic comparisons, not independent field observations.

## Modes
- off keeps tractor guidance with zero passive target.
- baseline calls the fork controller with the wheel position.
- refit calls the same controller with fitted turning length and preserves the physical working point.
- combined uses separate curve geometry and tractor curvature bias, level/roll feedforward, and integral trim over three effective lengths held for the first 15 m. It uses bounded target movement. It replaces the forecast for this experiment.
- wheel substitutes wheel length in combined. geometry omits tractor bias. integral omits roll and level feedforward. seed omits integral.
Calibration drives two straight slopes and two opposite 50 m arcs in field 0 with zero passive shift. Steady lateral offsets estimate level, roll sensitivity, tractor tracking bias per curvature and turning length. The fit is specific to steady motion with known geometry. It is not an automatic calibration for field use. The comparison benefits from calibration unavailable to baseline and an idealized roll model. Test on new recorded data before drawing field conclusions.


## Integrated modes

The app mode calls the same CombinedPath.Step used by the GPS worker, including the initial acquisition term and polyline curvature. It first collects one pair of opposite straight slopes and one pair of steady turns per rig in observation mode. The untrained mode calls that same controller with profile geometry and no fit, for comparison with immediate SIM use. The live service falls back to PredictivePath when the required fit is missing. This harness bypasses that selection and the live receiver. It uses no private GPS files.
