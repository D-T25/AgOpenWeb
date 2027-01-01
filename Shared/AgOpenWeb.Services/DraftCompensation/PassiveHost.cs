// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Models.State;
using AgOpenWeb.Services.Interfaces;
using System;
using System.Globalization;

namespace AgOpenWeb.Services.DraftCompensation;

/// <summary>Host-loop commands and results for passive guidance. Never called by the GPS worker.</summary>
public static class PassiveHost
{
    public static void FitCommand(ConfigurationStore config, string action)
    {
        var sim = config.Simulator;
        if (config.Tool.ContinuousDraftEnabled || !config.Tool.PassiveMaster ||
            sim.Preview is { Seconds: < 0 } || sim.LiveTest is { Seconds: < 0 }) return;
        if (action == "clearFit")
        {
            sim.LearningFit = false;
            sim.WorkingFitSession = null;
        }
        else if (action == "learnFit")
        {
            sim.WorkingFitSession = new object();
            sim.LearningFit = true;
        }
        else if (action == "holdFit") sim.LearningFit = false;
    }

    public static void WheelOff(ConfigurationStore config)
    {
        config.Tool.ContinuousDraftEnabled = false;
        config.Simulator.ClearLiveSession();
        config.Simulator.Preview = null;
    }

    // A single explicit wheel tap creates the engagement and predictive session.
    // Never retain a pending request if calibration or geometry is missing.
    public static void WheelOn(ConfigurationStore config, bool live)
    {
        var sim = config.Simulator;
        var tool = config.Tool;
        if (!tool.PassiveMaster || live == sim.Enabled || tool.ContinuousDraftEnabled ||
            sim.LiveTest is { Seconds: < 0 } || sim.Preview is { Seconds: < 0 }) return;
        sim.LearningFit = false;
        tool.ContinuousDraftEnabled = true;
        SelectPredictive(config, live);
        if (sim.Predictive is not { } session || !ReferenceEquals(session.Arm, tool.CapturePassiveArm()))
            WheelOff(config);
    }

    // RemoteServerWiring posts commands to the host before dispatching here.
    public static void ApplyDrillCommand(ConfigurationStore config, bool simulatorEnabled,
        bool drivingSteering, string cmd, string arg)
    {
        if (!simulatorEnabled || drivingSteering) return;
        var sim = config.Simulator;
        switch (cmd)
        {
            case "sim.receiver":
                if (sim.Preview is { Seconds: < 0 }) return;
                if (Enum.TryParse<SimulatorConfig.ReceiverTest>(arg, out var mode) && Enum.IsDefined(mode))
                {
                    sim.DrillReceiver = mode;
                    if (mode == SimulatorConfig.ReceiverTest.Lost)
                    {
                        config.Tool.ContinuousDraftEnabled = false;
                        sim.Preview = null;
                    }
                }
                break;
            case "sim.preview":
                if (!config.Tool.PassiveMaster) return;
                if (arg == "wheel") { WheelOn(config, false); return; }
                if (arg == "calibrate") config.Tool.ContinuousDraftEnabled = true;
                if (arg == "predict" && sim.Preview is not { Seconds: < 0 })
                    SelectPredictive(config, false);
                else if (arg == "off" || arg == "calibrate")
                {
                    sim.Predictive = null;
                    DrillCalibration.Request(config, arg);
                    if (sim.Preview is not { Seconds: < 0 }) config.Tool.ContinuousDraftEnabled = false;
                }
                else DrillCalibration.Request(config, arg);
                break;
            case "sim.drill":
                if (arg == "slope")
                {
                    sim.Drill = new(-5,6,100,2,true);
                    return;
                }
                static bool Number(string text, out double value) =>
                    double.TryParse(text, NumberStyles.Float, CultureInfo.InvariantCulture, out value)
                    && double.IsFinite(value);
                var values = arg.Split(',');
                if (values.Length == 4 && Number(values[0], out var bias)
                    && Number(values[1], out var wave) && Number(values[2], out var period)
                    && Number(values[3], out var lag) && Math.Abs(bias) <= 100
                    && wave is >= 0 and <= 100 && period is >= 10 and <= 500 && lag is >= 0 and <= 20)
                    sim.Drill = bias == 0 && wave == 0 ? null : new(bias, wave, period, lag);
                break;
        }
    }

    private static void SelectPredictive(ConfigurationStore config, bool live)
    {
        var tool = config.Tool;
        var sim = config.Simulator;
        var arm = tool.CapturePassiveArm();
        if (arm == null || live == sim.Enabled || tool.TrailingHitchLength <= .5 ||
            Models.Tool.RigGeometry.Mount(tool) != Models.Tool.ToolMount.Trailing) return;
        var saved = live ? sim.LiveCalibration : sim.ForProfile(config);
        if (live && (!sim.LiveReady(config) || saved == null || !ReferenceEquals(sim.LiveCalibration, saved))) return;
        if (!live && saved?.Matches(config) != true) saved = null;
        sim.LiveTest = null;
        if (!live) sim.Preview = null;
        sim.Predictive = new(arm, live, saved, Models.Tool.RigGeometry.Stamp(config.Vehicle, tool),
            tool.ImplementGpsAntennaRight, tool.ImplementGpsAntennaForeAft, tool.ImplementGpsAntennaHeight, tool.AllowPandaTilt);
    }

    public static void LiveCommand(ConfigurationStore config, string action)
    {
        var sim = config.Simulator;
        if (sim.Enabled) return;
        if (action == "wheel") { WheelOn(config, true); return; }
        if (action == "off") { WheelOff(config); return; }
        if (!config.Tool.PassiveMaster) return;
        if (action == "measure" && sim.Predictive != null) return;
        if (action == "measure" &&
            Models.Tool.RigGeometry.Mount(config.Tool) == Models.Tool.ToolMount.Trailing &&
            config.Tool.TrailingHitchLength > .5) config.Tool.ContinuousDraftEnabled = true;
        var arm = config.Tool.CapturePassiveArm();
        if (arm == null || Models.Tool.RigGeometry.Mount(config.Tool) != Models.Tool.ToolMount.Trailing
            || config.Tool.TrailingHitchLength <= .5) return;
        if (action == "predict" && sim.LiveTest is not { Seconds: < 0 })
            SelectPredictive(config, true);
        if (action == "measure" && sim.LiveTest is not { Seconds: < 0 })
        {
            sim.ClearLiveSession();
            sim.LiveTest = new(-1, Models.Tool.RigGeometry.Stamp(config.Vehicle, config.Tool),
                "Testing right and left · hold speed", SimulatorConfig.ResponseSettings.Capture(config),
                Engagement: arm, RequestedAt: System.Diagnostics.Stopwatch.GetTimestamp() / (double)System.Diagnostics.Stopwatch.Frequency);
        }
    }

    public static string? ApplyChange(ConfigurationStore config, IConfigurationService profiles,
        PassiveSettingsChange change)
    {
        if (change.Disarm != null && ReferenceEquals(change.Disarm, config.Tool.CapturePassiveArm()))
        {
            config.Tool.ContinuousDraftEnabled = false;
            config.Simulator.ClearLiveSession();
        }

        // Ignore repeated results and sessions cancelled or replaced since this fix.
        if (change.Expected == null) return null;
        bool live = change.Expected.Engagement != null;
        var sim = config.Simulator;
        if (!ReferenceEquals(change.Expected, live ? sim.LiveTest : sim.Preview)) return null;
        if (live && (sim.Enabled || !ReferenceEquals(change.Expected.Engagement, config.Tool.CapturePassiveArm())))
        {
            sim.ClearLiveSession();
            return null;
        }
        if (change.Next is not { Seconds: < 0 } && sim.Predictive == null)
            config.Tool.ContinuousDraftEnabled = false;
        if (change.Next is not { Seconds: > 0, Baseline: { } baseline } completed)
        {
            if (live) sim.LiveTest = change.Next;
            else sim.Preview = change.Next;
            return null;
        }
        if (live) sim.ClearLiveSession();
        else sim.Preview = null;
        if (baseline != SimulatorConfig.ResponseSettings.Capture(config)
            || completed.Rig != Models.Tool.RigGeometry.Stamp(config.Vehicle, config.Tool)) return null;
        try
        {
            Profile.PassiveCalibrationStore.Save(profiles.ToolsDirectory, config,
                new(completed.Seconds, baseline, completed.RightDriftSeconds, completed.LeftDriftSeconds,
                    completed.RightRecovery, completed.LeftRecovery), live);
        }
        catch (Exception ex) when (ex is System.IO.IOException or UnauthorizedAccessException or System.IO.InvalidDataException)
        {
            return $"Could not save implement calibration. {ex.Message}";
        }
        return null;
    }
}
