// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0
using System.Diagnostics;
using AgOpenWeb.Models;
using AgOpenWeb.Models.Base;
using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Models.State;
using AgOpenWeb.Models.Tool;
using AgOpenWeb.Services.Interfaces;
using AgOpenWeb.Services.Pipeline;
using Microsoft.Extensions.Logging;

namespace AgOpenWeb.Services.DraftCompensation;

/// <summary>
/// The GPS worker thread owns correction and calibration steps. The host thread
/// owns the receiver lifetime and profile writes. UI readers take a snapshot.
/// The only output into tractor steering is the bounded lateral target offset.
/// </summary>
public sealed class PassiveGuidanceService : IDisposable
{
    private readonly ConfigurationStore _config;
    internal PassiveSettingsChange Change { get; private set; }
    internal bool Active { get; private set; }
    private readonly Func<DateTime> _clock;
    private readonly ContinuousDraftGuidance _draftGuidance;
    private readonly ImplementGpsSimulator _simulator = new();
    private readonly DrillCalibration _calibration = new();
    private readonly Func<double> _seconds;
    private SimulatorConfig.PreviewSetting? _stopped;
    private readonly LiveResponse _response = new();
    private readonly PredictivePath _path = new();
    private object? _failedPathArm;
    private bool _pathRunning;
    private readonly LiveCurveLimit _curveLimit = new();
    private readonly object _snapshotGate = new();
    private PassiveDiagnostics _last;
    public PassiveDiagnostics Diagnostics { get { lock (_snapshotGate) return _last with { RecordingStatus = Recorder.Status, Recording = Recorder.Recording }; } }
    internal IReadOnlyList<DataQuality.IDataSensor> DataSensors { get; }
    internal ContinuousDraftGuidance Feedback => _draftGuidance;

    public PassiveGuidanceService(ConfigurationStore config) : this(config, () => DateTime.UtcNow) { }

    internal PassiveGuidanceService(ConfigurationStore config, Func<DateTime> clock, Func<double>? seconds = null)
    {
        _config = config;
        _clock = clock;
        _seconds = seconds ?? (() => Stopwatch.GetTimestamp() / (double)Stopwatch.Frequency);
        var receiver = new ImplementGpsUdpReceiver(() => config.Connections.GpsUpdateRate);
        DataSensors = receiver.DataSensors;
        _draftGuidance = new(receiver, clock);
    }

    internal void Start(ILogger logger)
    {
        _draftGuidance.Start();
        if (_draftGuidance.StartupError.Length > 0)
            logger.LogWarning("{Message}", _draftGuidance.StartupError);
    }

    internal void Stop()
    {
        Recorder.Stop();
        _draftGuidance.Stop();
        lock (_snapshotGate) _last = default;
    }

    public void Dispose()
    {
        Stop();
        Recorder.Completion.Wait(TimeSpan.FromSeconds(2));
    }

    public GuidanceRecorder Recorder { get; } = new();
    private ImplementGpsFix? _recordFix;
    private string _mode = "Off";

    internal void RecordCycle(GpsCycleResult result, int cycle, bool sim, double headingRad,
        double? actualSteer, double nudge)
    {
        var t = _config.Tool;
        var s = _config.Simulator;
        var calibration = sim ? s.ForProfile(_config) : s.LiveCalibration;
        var phase = sim ? s.Preview : s.LiveTest;
        Recorder.Offer(new GuidanceRecorder.Sample(_clock(), cycle, result, _recordFix, _last,
            sim, Active, _mode, actualSteer, headingRad * 180 / Math.PI,
            t.TrailingHitchLength, _config.Vehicle.HitchLength, t.TrailingToolToPivotLength,
            t.Offset, t.ImplementGpsAntennaForeAft, t.ImplementGpsAntennaRight, t.ImplementGpsAntennaHeight,
            t.PassiveAggressiveness, t.DraftMaximumOffsetMeters, t.CurveCompensation,
            calibration, calibration?.Matches(_config) == true, phase?.Seconds, nudge));
    }

    internal double Update(GuidanceStep guidance, Position pos, Models.Track.Track? track,
        LocalPlane? headingPlane, int passNumber, double nudgeOffset, double driftedEasting,
        double driftedNorthing, double headingRad, Vec3 toolPos, double toolHeading,
        bool supportedPass, bool tractorFixed, bool simulatorEnabled, bool virtualOnly,
        bool hasToolPosition, bool isToolReady, bool autoSteerEngaged, bool reverse,
        bool isInYouTurn, bool isYouTurnTriggered, Vec3 hitch)
    {
        var config = _config;
        var started = Stopwatch.GetTimestamp();
        double prediction = 0;
        bool usedTrim = false;
        ImplementGpsFix? simulatedFix = null;
        IReadOnlyList<Vec3>? nominalCurve = null;
        var arm = config.Tool.CapturePassiveArm();
        var sim = config.Simulator;
        var preview = sim.Preview;
        var liveTest = sim.LiveTest;
        bool testing = !simulatorEnabled && liveTest is { Seconds: < 0 };
        var receiverMode = virtualOnly ? sim.DrillReceiver : SimulatorConfig.ReceiverTest.Normal;
        bool lost = receiverMode == SimulatorConfig.ReceiverTest.Lost;
        Active = _draftGuidance.CheckLiveSignal(config.Tool, simulatorEnabled, arm) && !lost
            && !ReferenceEquals(_failedPathArm, arm);
        Change = new(Active ? null : arm, lost ? preview : null, null);
        var session = sim.Predictive;
        bool selected = session != null && ReferenceEquals(session.Arm, arm)
            && (session.Live ? !simulatorEnabled && !sim.Enabled : simulatorEnabled && virtualOnly && sim.Enabled);
        if (_pathRunning && !selected) _draftGuidance.Reset();
        _pathRunning = selected;
        double nominalOffset = 0;
        double draftOffset = 0;
        // Passive feedback needs both receivers RTK fixed, even if ordinary steering accepts float.
        if (Active && supportedPass && track != null && (simulatorEnabled ? hasToolPosition && (!config.Tool.IsToolTrailing || isToolReady) : tractorFixed))
        {
            var tool = config.Tool;
            nominalOffset = Models.Track.PassGeometry.Offset(track!, passNumber,
                config.ActualToolWidth - tool.Overlap, nudgeOffset);
            simulatedFix = simulatorEnabled
                ? _simulator.Sample(_clock(), pos, toolPos, toolHeading, tool, receiverMode)
                : null;
            nominalCurve = guidance.NominalCurvePass(track, passNumber, nudgeOffset);
            draftOffset = _draftGuidance.Update(pos.Speed, driftedEasting, driftedNorthing,
                track!, headingPlane, nominalOffset, Active, autoSteerEngaged,
                reverse, isInYouTurn, tool.ImplementGpsAntennaForeAft,
                tool.ImplementGpsAntennaRight, tool.DraftMaximumOffsetMeters,
                tool.ImplementGpsAntennaHeight, nominalCurve, tool.AllowPandaTilt, simulatedFix, tool.PassiveAggressiveness, testing || selected);
        }
        else
        {
            _simulator.Reset();
            _draftGuidance.Reset();
        }
        if (!simulatorEnabled) _simulator.Reset();
        double feedback = draftOffset;
        bool liveValid = !simulatorEnabled && !sim.Enabled && Active && tractorFixed && supportedPass
            && track != null && autoSteerEngaged && !reverse && !isInYouTurn && !isYouTurnTriggered
            && _draftGuidance.HasValidImplementError && RigGeometry.Mount(config.Tool) == ToolMount.Trailing
            && config.Tool.TrailingHitchLength > .5 && double.IsFinite(pos.Speed+headingRad+feedback)
            && _draftGuidance.LiveFix is { } liveFix && (_clock()-liveFix.ReceivedUtc).TotalSeconds is >= 0 and <= .5;
        var measured = sim.LiveCalibration;
        bool liveCurve = liveValid && arm != null && track is { IsABLine: false } && measured != null && liveTest == null && ReferenceEquals(sim.LiveArm, arm)
            && config.Tool.CurveCompensation && sim.LiveReady(config) && ReferenceEquals(measured, sim.LiveCalibration) && nominalCurve != null;
        if (!liveCurve) _curveLimit.Reset();
        if (testing && liveTest != null)
        {
            bool measuring = !ReferenceEquals(_stopped, liveTest) && liveValid && arm != null && config.Tool.DraftMaximumOffsetMeters >= .1 && track!.IsABLine && ReferenceEquals(liveTest.Engagement, arm)
                && liveTest.Rig == RigGeometry.Stamp(config.Vehicle, config.Tool)
                && liveTest.Baseline == SimulatorConfig.ResponseSettings.Capture(config);
            draftOffset = 0;
            var next = measuring
                ? _response.Step(liveTest, track!, Models.Track.PassGeometry.Offset(track, passNumber,
                    config.ActualToolWidth-config.Tool.Overlap, nudgeOffset), driftedEasting, driftedNorthing,
                    headingRad, pos.Speed, feedback, _draftGuidance.ImplementCrossTrackErrorMeters,
                    _seconds(), out draftOffset, config.Tool.Offset, Feedback.ProcessedUtc)
                : liveTest with { Seconds = 0, Status = "Measurement stopped. Check RTK, straight pass and engagement." };
            if (!ReferenceEquals(next, liveTest))
            {
                if (next.Seconds == 0) _stopped = liveTest;
                Change = new(Change.Disarm, liveTest, next);
                _draftGuidance.Reset();
            }
            if (!ReferenceEquals(sim.LiveTest, liveTest) || !ReferenceEquals(arm, config.Tool.CapturePassiveArm()))
                draftOffset = 0;
        }
        if (selected && session != null)
        {
            var tool = config.Tool;
            bool eligible = session.Live
                ? liveValid && !testing && sim.LiveReady(config) && ReferenceEquals(session.Calibration, measured)
                : Active && !lost && preview is not { Seconds: < 0 } && !isInYouTurn && !isYouTurnTriggered;
            if (eligible && !ReferenceEquals(_failedPathArm, arm) && track != null &&
                Feedback.HasValidImplementError && session.Rig == RigGeometry.Stamp(config.Vehicle, tool) &&
                session.AntennaRight == tool.ImplementGpsAntennaRight && session.AntennaForward == tool.ImplementGpsAntennaForeAft &&
                session.Height == tool.ImplementGpsAntennaHeight && session.Tilt == tool.AllowPandaTilt &&
                _path.TryStep(session, config, track, passNumber, nominalOffset, nominalCurve,
                    Feedback.ProjectedSegment, driftedEasting, driftedNorthing, headingRad, pos.Speed,
                    Feedback.ImplementCrossTrackErrorMeters, Feedback.ProcessedUtc, feedback,
                    out draftOffset, out prediction))
            {
                feedback = draftOffset - prediction;
            }
            else
            {
                _path.Reset();
                draftOffset = prediction = feedback = 0;
                if (session.Live)
                {
                    _failedPathArm = arm;
                    Active = false;
                    Change = new(arm, null, null);
                }
            }
            if (!ReferenceEquals(session, sim.Predictive) || !ReferenceEquals(arm, tool.CapturePassiveArm()))
                draftOffset = prediction = feedback = 0;
        }
        else _path.Reset();
        if (!selected && (liveCurve || (simulatorEnabled && virtualOnly && !lost && (Active || preview != null))))
        {
            var tool = config.Tool;
            if (liveCurve) preview = null;
            bool sameRig = RigGeometry.Mount(tool) == ToolMount.Trailing && tool.TrailingHitchLength > .5
                && (preview == null || preview.Rig == RigGeometry.Stamp(config.Vehicle, tool));
            bool valid = sameRig && _draftGuidance.HasValidImplementError && !isInYouTurn && !isYouTurnTriggered;
            if (preview is { Seconds: < 0 })
            {
                var next = _calibration.Step(sim, preview, valid && track!.IsABLine && preview.Baseline == SimulatorConfig.ResponseSettings.Capture(config), _draftGuidance.ImplementCrossTrackErrorMeters,
                    draftOffset, driftedEasting, driftedNorthing, headingRad, pos.Speed);
                if (!ReferenceEquals(preview, next))
                {
                    Change = new(Change.Disarm, preview, next);
                    _draftGuidance.Reset();
                    draftOffset = 0;
                }
            }
            else if (!sameRig)
                Change = new(Change.Disarm, preview, null);
            else if (valid && track!.IsABLine)
            {
                double cap = tool.DraftMaximumOffsetMeters;
                double error = _draftGuidance.FilteredError, rate = _draftGuidance.ErrorRate;
                draftOffset = Math.Clamp(draftOffset + CurvePreview.StraightDamping(error, rate), -cap, cap);
                // Avoid extrapolating stale fixes or amplifying deliberately injected receiver noise.
                if (receiverMode == SimulatorConfig.ReceiverTest.Normal)
                {
                    usedTrim = true;
                    double drawbar = Math.Atan2(hitch.Easting - toolPos.Easting, hitch.Northing - toolPos.Northing);
                    prediction = _draftGuidance.SimulatorTrim.Step(simulatedFix!.ReceivedUtc, toolPos, drawbar,
                        track.Points[0], track.Points[^1],
                        tool.PassiveAggressiveness, tool.TrailingHitchLength, pos.Speed, feedback, error, rate, headingRad);
                    draftOffset = Math.Clamp(draftOffset + prediction, -cap, cap);
                }
            }
            else if (valid && tool.CurveCompensation && !track!.IsABLine)
            {
                var path = nominalCurve;
                if (path != null)
                {
                    double feed = CurvePreview.Offset(path, track.IsClosed, driftedEasting, driftedNorthing,
                        headingRad, pos.Speed, guidance.GoalLookAhead(pos.Speed * 3.6),
                        liveCurve ? measured!.Seconds :
                        sim.ForProfile(config) is { } saved && saved.Matches(config) ? saved.Seconds : 1.2,
                        tool.TrailingHitchLength, RigGeometry.AttachX(config.Vehicle, tool), tool.TrailingToolToPivotLength,
                        Feedback.ProjectedSegment);
                    double cap = tool.DraftMaximumOffsetMeters;
                    double trim = CurvePreview.InsideTrim(feed, _draftGuidance.FilteredError, _draftGuidance.ErrorRate);
                    prediction = liveCurve
                        ? _curveLimit.Apply(arm!, track, passNumber, feed + trim, _seconds())
                        : feed + trim;
                    draftOffset = Math.Clamp(draftOffset + prediction, -cap, cap);
                }
            }
        }
        if (!usedTrim) _draftGuidance.SimulatorTrim = default;
        var fix = simulatorEnabled ? simulatedFix : Feedback.LiveFix;
        _recordFix = Feedback.HasValidImplementError ? Feedback.ObservedFix : fix;
        _mode = !Active ? "Off" : testing || simulatorEnabled && preview is { Seconds: < 0 }
            ? "Calibration" : selected ? "Predictive" : liveCurve ? "TwolCurve" : "Twol";
        var snapshot = new PassiveDiagnostics(feedback, prediction, draftOffset,
            fix == null || fix.FixQuality == 0 ? -1 : Math.Max(0, (_clock() - fix.ReceivedUtc).TotalMilliseconds),
            fix?.RollDegrees, Stopwatch.GetElapsedTime(started).TotalMilliseconds);
        lock (_snapshotGate) _last = snapshot;
        return draftOffset;
    }
}

public readonly record struct PassiveDiagnostics(double Feedback, double Prediction, double Target,
    double AgeMs, double? Roll, double ElapsedMs, string? RecordingStatus = null, bool Recording = false);
