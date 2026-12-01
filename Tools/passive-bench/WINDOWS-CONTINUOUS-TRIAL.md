# Windows continuous passive trial

> These instructions describe the reference Windows ZIP built from `9633440`.
> This source branch has additional controller changes documented in `STRAIGHT-IMPROVEMENTS.md`;
> it does not replace that already-downloaded ZIP.

This is the normal AgOpenWeb application with an explicit **Old / Continuous**
controller selector. It is not just a replay or console harness. The continuous
law is the same fixed-gain prototype tested in the earlier comparison. No noise
band, adaptive gain or other proposed algorithm improvement has been added here.

## Start with the separate simulator demo

1. Close any existing AgOpenWeb window/backend, then extract the entire ZIP into
   a writable folder. Run **Start-Simulator.cmd**.
2. If no field is open, open **Continuous trial demo** from the Fields menu.
   Select its saved AB line if necessary. Demo profiles are **Continuous demo
   tractor** and **Continuous demo tool**.
3. Turn **SIM** on if needed, then turn **Tool GPS** on in the simulator bar.
   Increase speed to a normal working speed (e.g. 4–5 mph / 6–8 km/h).
4. In Tool settings → Passive, verify **Enable passive mode** and choose
   **Continuous (experimental)**. The demo profile already has both set.
5. Engage tractor autosteer, then press **Passive on**. Both must be on, with
   the tractor near the line (within 10 cm and 1.5 degrees) for initial capture.
   The status tells you why engagement is waiting. Sections do not arm guidance.
6. Under **Simulator side pull**, try **+50 cm**. Watch the cyan tool-GPS working
   point, tool error, tractor offset and draft/tracking/curve components. Let it
   respond for at least 30–60 seconds. The silhouette remains the base kinematic
   tool model; the cyan working point includes the simulated side pull/noise.
7. Use **Reverse pull** to apply −50 cm, or **Clear pull** to remove it. Pull
   changes build/decay gradually. Tool GPS noise defaults to 1.5 cm; compare 0
   and 3 cm if you want to see measurement effects.
8. Turn passive off before changing controllers for a deliberate comparison.
   Choose **Old**, leave its interval at 4 seconds, then repeat. The old-only
   Acquire/Interval/Look-ahead/Early retry controls are disabled in Continuous.
9. Press **Start passive log**, drive a comparison, then **Stop passive log**
   and **Download CSV**. Download before closing the page. Each new Start clears
   the previous capture; recording stops at 18,000 received samples.

Start-Simulator.cmd sets a separate `AGOPENWEB_DATA` folder under the extracted
package (DemoData). It does not copy over your existing fields/profiles. The demo
starts stopped, with no steering request or saved side pull. Simulator Tool GPS
must be turned on each session. Close this app before starting another copy.

## Your normal setup and later field checks

Run **Start-AgOpenWeb.cmd** for your normal AgOpenWeb data. The application’s
standard data resolver is used; no demo environment override is set. Your existing
profiles default to Old until you select Continuous and **Save tool profile**.
Copy/back up your normal data before updating software, as with other trial builds.

Use your measured tractor hitch, hitch-to-axle, axle-to-working-bar and antenna
measurements. Demo dimensions are examples only (6 m width, 8 m drawbar, working
bar 1.5 m behind axle, tractor hitch 1.8 m, wheelbase 2.5 m). They are not the
Great Plains, custom Monosem bar or Harriston measurements.

For actual GNSS, turn SIM and Tool GPS off; configure your real receiver and
implement UDP input (19999) as usual. Simulator pull and noise never modify real
implement GPS. Start with a flat straight pass, normal working speed and depth,
controls at 100, 1 m offset cap and look-ahead 0. The continuous controller ignores
the old hold settings. Compare controller behaviour with logs and measured rows.
Continuous remains experimental, forward-travel only; reverse is blocked in that
mode. Use Old to retain the earlier controller behaviour. Tight curves and rapidly
changing draft still need work; the existing safety/RTK/steering gates remain.
No U-turn or automatic-calibration feature was added.

## Readouts and recording

- **Draft offset**: retained integral bias; it need not return to zero on the line.
- **Tracking correction**: temporary feedback after limit handling.
- **Curve offset**: geometric feed-forward.
- **Target**: their combined limited target. **Tractor offset** is the currently
  applied value, which may lag the target because of the slew limit.
- Changing mode, disengaging, stale GPS or a profile/context change resets bias.
- CSV contains received UTC/fix times, controller/source, request/engagement,
  tool error/position, all offset components, reason and simulator controls.
  It is a browser telemetry capture, not a complete raw GNSS/IMU packet log.
  Background throttling, a closed page or lost connection can leave gaps.

## Simulator model and validation

The interactive demo uses the existing kinematic implement path plus a delayed
lateral working-point displacement. Its response estimate is hitch-to-bar length
/ speed (1–12 s). Tool fixes are 5 Hz with approximately 150 ms observation delay,
and configurable Gaussian position noise. It is a simple response/setup aid, not
the independent force-based plant in the comparison harness or a field-calibrated
soil model. Do not equate screen centimetres with expected field accuracy.

Backend/UI tests exercise real correction through the selector, disabled old
controls, reversible pull/noise, CSV download, profile persistence, section
independence, authority rejection, mode reset and GPS-off reset. The current
services and legacy harness results are packaged in BUILD-INFO.json.

The Windows x64 app is self-contained (.NET and Visual Studio are not needed).
The embedded window uses Microsoft WebView2; current Windows normally has it.
**Start-in-browser.cmd** can run the same app headless and open your browser.
Windows native launching is not available on the Linux test host; backend and
web UI are tested there. Source changes are all Shared except test/package files.
