// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0
using AgOpenWeb.Models.Base;
using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Models.Tool;
using TrackModel = AgOpenWeb.Models.Track.Track;
using static System.Math;

namespace AgOpenWeb.Services.DraftCompensation;
// GPS worker only. Learn on unshifted passes and freeze the fit on engagement.
internal sealed class CombinedPath
{
    private WorkingFit _fit = new();
    private readonly OffsetWarning _warning = new();
    private object? _session, _track, _learning;
    private SimulatorConfig.ResponseSettings? _settings;
    private (bool live, double right, double forward, double height, bool tilt, int rig) _rig;
    private int _pass, _dir;
    private double _station, _travel, _trim, _target, _preview, _previousK, _steady;
    private DateTime _last;
    internal bool OffsetLimited => _session != null && _warning.Active;
    internal double Rate { get; private set; }
    internal WorkingFit Fit => _fit;
    internal bool Ready(bool straight) => _fit.HasLevel && (straight || _fit.Pivot > 0);

    internal void Reset()
    {
        _session = _track = null;
        _target = _preview = _travel = _trim = _steady = Rate = 0;
        _warning.Reset();
    }

    internal void Context(ConfigurationStore config, bool live)
    {
        var tool = config.Tool;
        var rig = (live,tool.ImplementGpsAntennaRight,tool.ImplementGpsAntennaForeAft,
            tool.ImplementGpsAntennaHeight,tool.AllowPandaTilt,RigGeometry.Stamp(config.Vehicle,tool));
        var learn = config.Simulator.WorkingFitSession;
        if (_rig == rig && _settings == SimulatorConfig.ResponseSettings.Capture(config)
            && ReferenceEquals(_learning,learn)) return;
        Reset();
        _rig = rig;
        _settings = SimulatorConfig.ResponseSettings.Capture(config);
        _learning = learn;
        _fit = new();
    }

    internal bool Step(object session, bool training, ConfigurationStore config, TrackModel track,
        int pass, double station, IReadOnlyList<Vec3>? curve, int segment,
        double east, double north, double heading, double speed, double error, DateTime fix,
        double roll, double look, out double target, out double preview)
    {
        target = preview = 0;
        var tool = config.Tool;
        double cap = tool.DraftMaximumOffsetMeters, nominal = tool.TrailingHitchLength;
        double hitch = RigGeometry.AttachX(config.Vehicle,tool);
        double point = nominal + tool.TrailingToolToPivotLength;
        if (!double.IsFinite(cap+nominal+hitch+point+speed+error+station+look+heading+east+north) ||
            speed < .7 || nominal <= .5 || cap < .1 || look <= 0) return false;
        var path = track.IsABLine ? track.Points : curve;
        if (track.IsABLine) segment = 0;
        if (path == null || segment < 0 || path.Count < 2 || segment >= path.Count) return false;
        var a = path[segment];
        var b = track.IsABLine ? path[^1] : path[(segment+1)%path.Count];
        double dx = b.Easting-a.Easting, dy = b.Northing-a.Northing;
        double len = Sqrt(dx*dx+dy*dy);
        double dot = (dx*Sin(heading)+dy*Cos(heading))/len;
        if (!double.IsFinite(dot) || Abs(dot) < .5) return false;
        int dir = Sign(dot);
        bool start = !ReferenceEquals(session,_session) || !ReferenceEquals(track,_track)
            || pass != _pass || station != _station;
        if (!start && _dir != dir) return false;
        if (start)
        {
            double prior = ReferenceEquals(_session,session) ? _target : 0;
            Reset();
            _session = session;
            _track = track;
            _pass = pass;
            _station = station;
            _dir = dir;
            _last = fix;
            _target = prior;
        }
        double dt = (fix-_last).TotalSeconds;
        if (dt < 0 || dt > .5) return false;
        _target = Clamp(_target,-cap,cap);
        if (dt == 0) { target = _target; preview = _preview; return true; }
        _last = fix;
        double ds = speed*dt;
        _travel += ds;
        double tow = _fit.Pivot > 0 ? _fit.Pivot : nominal;
        double tractor = ((east-a.Easting)*dy-(north-a.Northing)*dx)/len
            - (track.IsABLine ? station : 0) + dir*tool.Offset;
        double k = track.IsABLine ? 0 : CurvePreview.Curvature(path,track.IsClosed,east,north,
            heading,tow,look,training ? 0 : look-.5*tow,segment);
        if (!double.IsFinite(k+tractor)) return false;
        if (training)
        {
            if (Abs(k-_previousK) > .002) { _steady = 0; _previousK = k; }
            _steady += ds;
            if (_travel >= 15 && _steady >= Max(10,3*nominal))
                _fit.Add(ds,roll,dir*(error-tractor),dir*k,dir*tractor,point,hitch,nominal);
            return true;
        }
        double response = (session as SimulatorConfig.PathSession)?.Calibration?.Seconds ?? 1.2;
        if (!double.IsFinite(response) || response <= 0) return false;
        Rate = Min(.35,.762/Max(response,tow/speed));
        double step = Rate*Min(dt,.1);
        double geometry = tool.CurveCompensation ?
            CurvePreview.Geometry(k,tow,hitch,point-tow)-Clamp(_fit.Tracking*k,-.35,.35) : 0;
        _preview = Clamp(geometry,-Min(1,cap),Min(1,cap));
        double slope = double.IsFinite(roll) ? _fit.Slope*Clamp(roll,-12,12) : 0;
        double plan = _preview - dir*Clamp(_fit.Level+slope,-.35,.35);
        // Keep the persistent trim frozen during acquisition. Fade temporary
        // feedback rather than learning the initial swing as permanent draft.
        double gain = Clamp(tool.PassiveAggressiveness/100d,.5,1.5);
        double acquire = Clamp(Max(1-_travel/15,(Abs(error)-.2)/.15),0,1);
        double transient = -acquire*gain*Clamp(error,-.35,.35);
        double requested = plan + _trim + transient;
        bool blocked = Abs(requested) >= cap && requested*error < 0;
        if (_travel >= 15 && Abs(error)<.35 && !blocked && Abs(tractor-_target)<.5)
            _trim = Clamp(_trim + Clamp(-gain*error*ds/(3*tow),-.03*dt,.03*dt),-.25,.25);
        requested = plan + _trim + transient;
        target = _target += Clamp(Clamp(requested,-cap,cap)-_target,-step,step);
        preview = _preview;
        // A frozen integral still has demand when the error calls for more offset.
        double demand = blocked && _travel >= 15 ? requested - error : requested;
        _warning.Update(target,demand,cap,dt);
        return double.IsFinite(target);
    }
}
