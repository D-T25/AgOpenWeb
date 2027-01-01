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
    private readonly CombinedPath _path = new();
    private readonly PredictivePath _baseline = new();
    private object? _failedPathArm;
    private bool _pathRunning;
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
        bool isInYouTurn, bool isYouTurnTriggered, Vec3 hitch, double tractorRoll = 0)
    {
        var config = _config;
        var started = Stopwatch.GetTimestamp();
        double prediction = 0;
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
        if (supportedPass && track != null && !lost &&
            (!simulatorEnabled || (hasToolPosition && (!config.Tool.IsToolTrailing || isToolReady))))
        {
            var tool = config.Tool;
            nominalOffset = Models.Track.PassGeometry.Offset(track!, passNumber,
                config.ActualToolWidth - tool.Overlap, nudgeOffset);
            simulatedFix = simulatorEnabled
                ? _simulator.Sample(_clock(), pos, toolPos, toolHeading, tool, receiverMode)
                : null;
            nominalCurve = guidance.NominalCurvePass(track, passNumber, nudgeOffset);
            draftOffset = _draftGuidance.Update(pos.Speed, driftedEasting, driftedNorthing,
                track!, headingPlane, nominalOffset, !simulatorEnabled || simulatedFix != null, autoSteerEngaged,
                reverse, isInYouTurn, tool.ImplementGpsAntennaForeAft,
                tool.ImplementGpsAntennaRight, tool.DraftMaximumOffsetMeters,
                tool.ImplementGpsAntennaHeight, nominalCurve, tool.AllowPandaTilt, simulatedFix, monitorOnly: !Active);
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
        _path.Context(config, !simulatorEnabled);
        double roll = simulatorEnabled ? (sim.Drill is { SlopeTest: true } ? sim.DrillRollDegrees : 0) : tractorRoll;
        double look = guidance.GoalLookAhead(pos.Speed * 3.6);
        // Uncalibrated curved passes did worse in the independent trials. Never
        // apply the untrained comparison law to a physical implement.
        bool fallback = selected && session is { Live: true } &&
            !_path.Ready(track?.IsABLine == true);
        if (!fallback) _baseline.Reset();
        else _path.Reset();
        if (selected && session != null)
        {
            var tool = config.Tool;
            bool eligible = session.Live
                ? liveValid && !testing && sim.LiveReady(config) && ReferenceEquals(session.Calibration, measured)
                : Active && autoSteerEngaged && !reverse && !lost && preview is not { Seconds: < 0 } && !isInYouTurn && !isYouTurnTriggered;
            if (eligible && !ReferenceEquals(_failedPathArm, arm) && track != null &&
                Feedback.HasValidImplementError && session.Rig == RigGeometry.Stamp(config.Vehicle, tool) &&
                session.AntennaRight == tool.ImplementGpsAntennaRight && session.AntennaForward == tool.ImplementGpsAntennaForeAft &&
                session.Height == tool.ImplementGpsAntennaHeight && session.Tilt == tool.AllowPandaTilt &&
                (fallback
                    ? _baseline.TryStep(session,config,track,passNumber,nominalOffset,nominalCurve,
                        Feedback.ProjectedSegment,driftedEasting,driftedNorthing,headingRad,pos.Speed,
                        Feedback.ImplementCrossTrackErrorMeters,Feedback.ProcessedUtc,feedback,
                        out draftOffset,out prediction,Feedback.WorkingPoint)
                    : _path.Step(session, false, config, track, passNumber, nominalOffset, nominalCurve,
                    Feedback.ProjectedSegment, driftedEasting, driftedNorthing, headingRad, pos.Speed,
                    Feedback.ImplementCrossTrackErrorMeters, Feedback.ProcessedUtc, roll, look, out draftOffset, out prediction)))
            {
                feedback = draftOffset - prediction;
            }
            else
            {
                _path.Reset();
                _baseline.Reset();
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
        else if (!(sim.LearningFit && sim.WorkingFitSession is { } learning && config.Tool.PassiveMaster &&
            !Active && !testing && !reverse && !isInYouTurn && !isYouTurnTriggered && autoSteerEngaged &&
            supportedPass && track != null && Feedback.HasValidImplementError &&
            RigGeometry.Mount(config.Tool) == ToolMount.Trailing &&
            (simulatorEnabled ? virtualOnly && sim.Enabled && receiverMode == SimulatorConfig.ReceiverTest.Normal :
                !sim.Enabled && tractorFixed && Feedback.LiveFix is { FixQuality: 4 } observed &&
                (_clock()-observed.ReceivedUtc).TotalSeconds is >= 0 and <= .5) &&
            _path.Step(learning, true, config, track, passNumber, nominalOffset, nominalCurve,
                Feedback.ProjectedSegment, driftedEasting, driftedNorthing, headingRad, pos.Speed,
                Feedback.ImplementCrossTrackErrorMeters, Feedback.ProcessedUtc, roll, look, out _, out _)))
            _path.Reset();
        // Calibration is the only simulator movement outside a predictive session.
        if (!selected && simulatorEnabled && virtualOnly && !lost && preview is { Seconds: < 0 })
        {
            var tool = config.Tool;
            bool valid = Active && autoSteerEngaged && track is { IsABLine: true } && Feedback.HasValidImplementError
                && !isInYouTurn && !isYouTurnTriggered && tool.DraftMaximumOffsetMeters >= .1
                && RigGeometry.Mount(tool) == ToolMount.Trailing && tool.TrailingHitchLength > .5
                && preview.Rig == RigGeometry.Stamp(config.Vehicle, tool)
                && preview.Baseline == SimulatorConfig.ResponseSettings.Capture(config);
            if (valid)
            {
                // Test a fixed 5 cm step opposite the injected drift, in pass coordinates.
                double direction = GuidanceStep.IsHeadingSameWayOn(track!, driftedEasting, driftedNorthing, headingRad) ? 1 : -1;
                draftOffset = direction * (preview.Seconds switch
                {
                    SimulatorConfig.TestRight => -.05,
                    SimulatorConfig.TestLeft => .05,
                    _ => 0
                });
            }
            var next = _calibration.Step(sim, preview, valid, Feedback.ImplementCrossTrackErrorMeters,
                draftOffset, driftedEasting, driftedNorthing, headingRad, pos.Speed);
            if (!ReferenceEquals(preview, next))
            {
                Change = new(Change.Disarm, preview, next);
                _draftGuidance.Reset();
                draftOffset = 0;
            }
            if (!ReferenceEquals(preview, sim.Preview) || !ReferenceEquals(arm, tool.CapturePassiveArm()))
                draftOffset = 0;
        }
        var fix = simulatorEnabled ? simulatedFix : Feedback.LiveFix;
        _recordFix = Feedback.HasValidImplementError ? Feedback.ObservedFix : fix;
        _mode = !Active ? (Feedback.HasValidImplementError ? "Monitoring" : "Off") : testing || simulatorEnabled && preview is { Seconds: < 0 }
            ? "Calibration" : fallback ? "Predictive" : selected ? "Combined" : "Monitoring";
        var snapshot = new PassiveDiagnostics(feedback, prediction, draftOffset,
            fix == null || fix.FixQuality == 0 ? -1 : Math.Max(0, (_clock() - fix.ReceivedUtc).TotalMilliseconds),
            fix?.RollDegrees, Stopwatch.GetElapsedTime(started).TotalMilliseconds,
            OffsetLimited: selected && Active && draftOffset != 0 && (fallback ? _baseline.OffsetLimited : _path.OffsetLimited),
            Learn: sim.LearningFit, Pivot: _path.Fit.Pivot, Level: _path.Fit.Level, Slope: _path.Fit.Slope,
            Tracking: _path.Fit.Tracking, Rate: fallback ? _baseline.CurrentRate : _path.Rate, FitRoll: roll, Baseline: fallback,
            HasLevel: _path.Fit.HasLevel, HasSlope: _path.Fit.HasSlope);
        lock (_snapshotGate) _last = snapshot;
        return draftOffset;
    }
}

public readonly record struct PassiveDiagnostics(double Feedback, double Prediction, double Target,
    double AgeMs, double? Roll, double ElapsedMs, string? RecordingStatus = null, bool Recording = false, bool OffsetLimited = false,
    bool Learn = false, double Pivot = 0, double Level = 0, double Slope = 0, double Tracking = 0,
    double Rate = 0, double FitRoll = 0, bool HasLevel = false, bool HasSlope = false, bool Baseline = false);
