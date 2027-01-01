// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0
using System.Globalization;
using System.Threading.Channels;
using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Models.State;

namespace AgOpenWeb.Services.DraftCompensation;

/// <summary>One host-controlled CSV per test. GPS only offers immutable samples to a bounded queue.</summary>
public sealed class GuidanceRecorder
{
    internal readonly record struct Sample(DateTime Utc, int Cycle, GpsCycleResult Result,
        ImplementGpsFix? Implement, PassiveDiagnostics Diagnostics, bool Sim, bool Active,
        string Controller, double? ActualSteer, double TractorHeading, double Tow, double Hitch,
        double Behind, double Offset, double AntennaForward, double AntennaRight, double AntennaHeight,
        int Gain, double Maximum, bool Curves, SimulatorConfig.Calibration? Calibration,
        bool CalibrationMatches, double? CalibrationPhase, double Nudge);

    private sealed class Session
    {
        internal readonly Channel<Sample> Queue = Channel.CreateBounded<Sample>(
            new BoundedChannelOptions(128) { SingleReader = true, AllowSynchronousContinuations = false });
        internal int Overflow;
    }

    private volatile Session? _current;
    private readonly object _gate = new();
    private volatile string _status = "";
    private Task _writing = Task.CompletedTask;
    internal string Status => _status;
    internal bool Recording => _current != null;
    internal Task Completion => _writing;

    public void Command(string action)
    {
        if (action == "start") Start(Path.Combine(AppDataRoot.Documents,"GuidanceTests"));
        else if (action == "stop") Stop();
    }

    internal void Start(string directory)
    {
        lock (_gate)
        {
            if (!_writing.IsCompleted) return;
            var run = new Session();
            _status = "Starting guidance recording";
            _current = run;
            _writing = Task.Run(() => WriteAsync(run,directory));
        }
    }

    internal void Stop()
    {
        lock (_gate)
        {
            if (_current is not { } run) return;
            _current = null;
            run.Queue.Writer.TryComplete();
        }
    }

    internal void Offer(in Sample sample)
    {
        var run = _current;
        if (run == null || run.Queue.Writer.TryWrite(sample)) return;
        if (ReferenceEquals(run,_current))
        {
            Interlocked.Exchange(ref run.Overflow,1);
            run.Queue.Writer.TryComplete();
        }
    }

    private async Task WriteAsync(Session run,string directory)
    {
        string file = $"Guidance-{DateTime.UtcNow:yyyyMMdd-HHmmss}-{Guid.NewGuid().ToString("N")[..6]}.csv";
        int count = 0;
        try
        {
            Directory.CreateDirectory(directory);
            using var expiry = new CancellationTokenSource(TimeSpan.FromHours(1));
            using var registration = expiry.Token.Register(() => run.Queue.Writer.TryComplete());
            using (var writer = new StreamWriter(new FileStream(Path.Combine(directory,file),
                FileMode.CreateNew,FileAccess.Write,FileShare.Read)))
            {
                // Keep the last samples readable even if the application closes unexpectedly.
                writer.AutoFlush = true;
                writer.WriteLine(Header);
                _status = $"Recording · {file}";
                await foreach (var row in run.Queue.Reader.ReadAllAsync().ConfigureAwait(false))
                {
                    writer.WriteLine(Csv(row));
                    if (++count % 10 == 0) _status = $"Recording · {count} fixes · {file}";
                }
            }
            string result = run.Overflow != 0 ? "Partial · disk fell behind" :
                expiry.IsCancellationRequested ? "Saved at 1 hour" : count == 0 ? "No GPS samples" : "Saved";
            _status = $"{result} · {count} fixes · {file}";
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException or ArgumentException or NotSupportedException)
        {
            _status = $"Recording failed · check space and write access · {file}";
        }
        finally
        {
            run.Queue.Writer.TryComplete();
            lock (_gate) if (ReferenceEquals(_current,run)) _current = null;
        }
    }

    internal const string Header =
        "utc,cycle,source,controller,autosteer,passive,reverse,turn,pass,nudge_m," +
        "tractor_lat,tractor_lon,tractor_e_m,tractor_n_m,tractor_heading_deg,speed_mps,tractor_roll_deg,tractor_fix,tractor_valid," +
        "implement_utc,implement_lat,implement_lon,implement_heading_deg,implement_speed_mps,implement_roll_deg,implement_fix,implement_age_ms,hitch_angle_deg," +
        "model_tool_e_m,model_tool_n_m,hitch_e_m,hitch_n_m,tractor_xte_m,implement_xte_m,implement_valid," +
        "steer_command_deg,steer_actual_deg,feedback_m,preview_m,target_m,passive_ms," +
        "drawbar_m,hitch_length_m,behind_m,tool_offset_m,antenna_forward_m,antenna_right_m,antenna_height_m," +
        "aggressiveness_pct,max_correction_m,curve_compensation,calibration_matches,tractor_response_s,tractor_right_s,tractor_left_s,recovery_right_s,recovery_left_s,calibration_phase," +
        "learning,pivot_fit_m,level_fit_m,slope_fit_m_per_deg,tracking_fit_m2,target_rate_mps,fit_roll_deg,offset_limited";

    internal static string Csv(in Sample row)
    {
        var r = row.Result;
        var g = r.Guidance;
        var d = row.Diagnostics;
        var f = row.Implement;
        var c = row.Calibration;
        double? articulation = f?.HeadingDegrees is double h && f.FixQuality > 0
            ? Math.IEEERemainder(h-row.TractorHeading,360) : null;
        // All strings are generated internally. No free-form field or profile names.
        object?[] values = {
            row.Utc.ToString("O",CultureInfo.InvariantCulture),row.Cycle,row.Sim ? "SIM" : "LIVE",row.Controller,
            r.IsAutoSteerEngaged,row.Active,r.IsReverse,r.YouTurn?.IsExecuting,g?.HowManyPathsAway,row.Nudge,
            r.Latitude,r.Longitude,r.Easting,r.Northing,row.TractorHeading,r.Speed,r.RollDegrees,r.FixQuality,r.GpsValid,
            f?.ReceivedUtc.ToString("O",CultureInfo.InvariantCulture),row.Sim ? null : f?.Latitude,row.Sim ? null : f?.Longitude,
            f?.HeadingDegrees,f?.SpeedMetersPerSecond,f?.RollDegrees,f?.FixQuality,d.AgeMs < 0 ? null : d.AgeMs,articulation,
            r.ToolEasting,r.ToolNorthing,r.HitchEasting,r.HitchNorthing,g?.HasGuidance == true ? g.CrossTrackError : null,
            r.ImplementGpsErrorValid ? r.ImplementCrossTrackError : null,r.ImplementGpsErrorValid,
            g?.SteerAngle,row.ActualSteer,d.Feedback,d.Prediction,d.Target,d.ElapsedMs,
            row.Tow,row.Hitch,row.Behind,row.Offset,row.AntennaForward,row.AntennaRight,row.AntennaHeight,
            row.Gain,row.Maximum,row.Curves,row.CalibrationMatches,c?.Seconds,c?.RightDriftSeconds,c?.LeftDriftSeconds,
            c?.RightRecovery,c?.LeftRecovery,row.CalibrationPhase,d.Learn,d.Pivot>0?d.Pivot:null,d.HasLevel?d.Level:null,
            d.HasSlope?d.Slope:null,d.Pivot>0?d.Tracking:null,d.Rate,d.FitRoll,d.OffsetLimited
        };
        return string.Join(",",values.Select(v => v is double n && !double.IsFinite(n)
            ? "" : Convert.ToString(v,CultureInfo.InvariantCulture)));
    }
}
