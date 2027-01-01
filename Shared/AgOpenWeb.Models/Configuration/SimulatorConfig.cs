// AgOpenWeb
// Copyright (C) 2024-2025 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using CommunityToolkit.Mvvm.ComponentModel;

namespace AgOpenWeb.Models.Configuration;

/// <summary>
/// Simulator configuration - ONE place only.
/// Replaces: simulator fields previously scattered across AppSettings and profile DTOs
/// </summary>
public class SimulatorConfig : SettingsObject
{
    // Persist the actual settings, since hash codes are not stable across restarts.
    public sealed record ResponseSettings(string Vehicle, double Wheelbase, double Hitch,
        double Tow, double Behind, double Offset, bool Stanley, double Gain, double Damping,
        double Acquire, double Minimum, string? Tool = null)
    {
        public static ResponseSettings Capture(ConfigurationStore c)
        {
            var g = c.Guidance;
            return new(c.ActiveVehicleProfileName, c.Vehicle.Wheelbase, c.Vehicle.HitchLength,
                c.Tool.TrailingHitchLength, c.Tool.TrailingToolToPivotLength, c.Tool.Offset, g.IsStanley,
                g.IsStanley ? g.StanleyDistanceErrorGain : g.GoalPointLookAheadHold,
                g.IsStanley ? g.StanleyHeadingErrorGain : g.GoalPointLookAheadMult,
                g.IsStanley ? 0 : g.GoalPointAcquireFactor, g.IsStanley ? 0 : g.MinLookAheadDistance,
                c.ActiveToolProfileName);
        }
    }
    public sealed record Calibration(double Seconds, ResponseSettings Settings, double RightDriftSeconds = 0, double LeftDriftSeconds = 0, double RightRecovery = 0, double LeftRecovery = 0)
    {
        public bool Matches(ConfigurationStore store) => Seconds is >= .1 and <= 5
            && Settings == ResponseSettings.Capture(store);
    }

    // Host publishes the selected immutable record. GPS never reads files.
    public volatile Calibration? SavedCalibration;
    // Live measurements have a separate file and never drive simulator disturbances.
    public volatile Calibration? LiveCalibration;
    public volatile PreviewSetting? LiveTest;
    public sealed record PathSession(object Arm, bool Live, Calibration? Calibration, int Rig,
        double AntennaRight, double AntennaForward, double Height, bool Tilt);
    public volatile PathSession? Predictive;

    public void ClearLiveSession()
    {
        Predictive = null;
        LiveTest = null;
    }

    public bool LiveReady(ConfigurationStore config) =>
        LiveCalibration is { RightDriftSeconds: >= .1 and <= 5, LeftDriftSeconds: >= .1 and <= 5 } c
        && c.RightRecovery is >= .1 and <= 15 && c.LeftRecovery is >= .1 and <= 15
        && c.Matches(config) && Math.Abs(c.Seconds - (c.RightDriftSeconds+c.LeftDriftSeconds)/2) < .0001;

    public Calibration? LegacyCalibration;

    public Calibration? ForProfile(ConfigurationStore store)
    {
        var saved = SavedCalibration;
        return saved?.Settings.Vehicle == store.ActiveVehicleProfileName
            && saved?.Settings.Tool == store.ActiveToolProfileName ? saved : null;
    }

    // Session-only, read as one immutable snapshot by the tool position writer.
    public sealed record DrillScenario(double BiasCm, double WaveCm, double PeriodMeters, double ResponseSeconds, bool SlopeTest = false);
    public volatile DrillScenario? Drill;
    public volatile float DrillRollDegrees;
    public volatile object? WorkingFitSession;
    public volatile bool LearningFit;
    public enum ReceiverTest { Normal, Noise, Delay, Lost }
    public volatile ReceiverTest DrillReceiver;
    public const int TestRight = -2, Recentering = -3, TestLeft = -4;
    public sealed record PreviewSetting(double Seconds, int Rig, string Status, SimulatorConfig.ResponseSettings? Baseline = null, double RightDriftSeconds = 0, double LeftDriftSeconds = 0, object? Engagement = null, double RequestedAt = 0, double RightRecovery = 0, double LeftRecovery = 0);
    public volatile PreviewSetting? Preview;
    public void ResetDrill()
    {
        Predictive = null;
        DrillReceiver = ReceiverTest.Normal;
        Drill = null;
        Preview = null;
    }

    private bool _enabled;
    public bool Enabled
    {
        get => _enabled;
        set
        {
            if (value != _enabled)
            {
                ClearLiveSession();
                WorkingFitSession = null;
                LearningFit = false;
                DrillRollDegrees = 0;
            }
            if (!value) ResetDrill();
            SetProperty(ref _enabled, value);
        }
    }

    // NOTE: the last simulator POSITION (Latitude/Longitude/Speed/SteerAngle)
    // is persistent state → PersistentAppState. Only the Enabled preference
    // (and the transient Heading) remain here.

    private double _heading;
    public double Heading
    {
        get => _heading;
        set => Set(ref _heading, value);
    }
}
