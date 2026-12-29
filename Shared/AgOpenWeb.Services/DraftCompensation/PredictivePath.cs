// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0
using AgOpenWeb.Models.Base;
using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Models.Tool;
using TrackModel = AgOpenWeb.Models.Track.Track;
using static System.Math;

namespace AgOpenWeb.Services.DraftCompensation;

/// <summary>GPS worker only. All signed lateral distances use stored pass order.</summary>
internal sealed class PredictivePath
{
    // Geometry has a separate envelope. Feedback and geometry share the
    // operator's combined offset limit and target slew budget.
    internal const double PathLimit = 1.0;
    private const double FallbackRate = .20;
    internal double CurrentRate => _rate;
    private readonly ImplementForecast _forecast = new();
    private readonly OffsetWarning _warning = new();
    internal bool OffsetLimited => _session != null && _warning.Active;
    private double _target, _rate;
    private SimulatorConfig.PathSession? _session;
    private TrackModel? _track;
    private double _stationOffset, _filtered, _velocity, _preview;
    private double _lastError, _lastResidual, _draft, _slowDraft, _elapsed;
    private bool _holding;
    private BendCorrection _bend;
    private double _sideDraft, _axleEast, _axleNorth;
    private DateTime _last;
    private int _direction, _pass;

    internal void Reset() => _session = null;

    internal bool TryStep(SimulatorConfig.PathSession session, ConfigurationStore config,
        TrackModel track, int pass, double stationOffset, IReadOnlyList<Vec3>? curve, int segment,
        double east, double north, double heading, double speed, double error, DateTime fix,
        double initialTarget, out double target, out double preview, Vec3? workingPoint = null)
    {
        target = preview = 0;
        var tool = config.Tool;
        double cap = tool.DraftMaximumOffsetMeters;
        double tow = tool.TrailingHitchLength;
        double response = session.Calibration?.Seconds ?? 1.2;
        bool start = !ReferenceEquals(session, _session) || !ReferenceEquals(_track, track)
            || pass != _pass || stationOffset != _stationOffset;
        double dt = start ? 0 : (fix - _last).TotalSeconds;
        if (!double.IsFinite(speed+heading+east+north+error+cap+tow+stationOffset+response+initialTarget)
            || speed < .7 || tow <= .5 || cap < .1 || dt < 0 || dt > .5) return false;
        if (!start)
        {
            // Apply reduced limits even between implement fixes. Discard any
            // stored correction that no longer fits before the next update.
            _preview = Clamp(_preview, -cap, cap);
            _target = Clamp(_target, -cap, cap);
            _sideDraft = Clamp(_sideDraft, -cap, cap);
            _draft = Clamp(_draft, -cap, cap);
            _slowDraft = Clamp(_slowDraft, -cap, cap);
            if (dt == 0)
            {
                preview = _preview;
                target = _target;
                return true;
            }
        }

        var path = track.IsABLine ? track.Points : curve;
        if (track.IsABLine) segment = 0;
        if (path == null || segment < 0 || segment >= path.Count || path.Count < 2) return false;
        Vec3 a = path[segment], b = track.IsABLine ? path[^1] : path[(segment+1)%path.Count];
        double dx = b.Easting-a.Easting, dy = b.Northing-a.Northing;
        double len = Sqrt(dx*dx+dy*dy);
        double dot = (dx*Sin(heading)+dy*Cos(heading))/len;
        if (!double.IsFinite(dot) || Abs(dot) < .5) return false;
        int direction = Sign(dot);
        if (!start && direction != _direction) return false;
        double tractor = ((east-a.Easting)*dy-(north-a.Northing)*dx)/len
            - (track.IsABLine ? stationOffset : 0) + direction*tool.Offset;
        double feed = 0, along = 0, lengthAhead = 0;
        bool forecast = !track.IsABLine && tool.CurveCompensation && response >= 2.2 &&
            workingPoint.HasValue && tool.Offset == 0 && Abs(error) < .5;
        double look = forecast ? Pipeline.GoalLookAheadDistance.For(config, speed * 3.6, tractor - (start ? initialTarget : _target)) : speed * response;
        if (!double.IsFinite(look)) return false;
        if (!track.IsABLine && tool.CurveCompensation)
        {
            along = Clamp(((east-a.Easting)*dx+(north-a.Northing)*dy)/len,0,len);
            double hitch = RigGeometry.AttachX(config.Vehicle,tool), behind = tool.TrailingToolToPivotLength;
            // Equivalent tangent length matches the steady-radius hitch geometry.
            // Nonzero hitch and working-point offsets are approximate in transitions.
            double squared = tow*tow-hitch*hitch-behind*behind;
            if (squared <= 0) return false;
            lengthAhead = Sqrt(squared);
            feed = Tangent(path,track.IsClosed,segment,along,direction,look,lengthAhead);
        }
        if (!double.IsFinite(tractor+feed)) return false;
        if (start)
        {
            // A pass change restarts prediction without jumping to a dormant
            // feedback correction. Tightening the operator limit takes precedence.
            _target = Clamp(ReferenceEquals(session, _session) ? _target : initialTarget, -cap, cap);
            _session = session;
            _track = track;
            _pass = pass;
            _stationOffset = stationOffset;
            _direction = direction;
            _velocity = _preview = 0;
            _filtered = error;
            _forecast.Reset();
            _warning.Reset();
            _rate = FallbackRate;
            _bend = default;
            _sideDraft = _elapsed = _draft = _slowDraft = 0;
            _holding = false;
        }
        _last = fix;
        // A fading geometric offset signals the straight beyond a bend. Keep the
        // calibrated curve filters while either the requested or applied preview
        // is substantial, including during a reversal of curvature.
        double adaptive = track.IsABLine ? 1 : !tool.CurveCompensation ? 0 :
            Clamp(1 - Max(Abs(feed), Abs(_preview)) / .025, 0, 1);
        double old = _filtered;
        // Only shorten the filters after measured error has built up. A single
        // noisy fix cannot select the fast filters for its own update.
        double urgency = adaptive * Clamp((Abs(old) - .008) / .025, 0, 1);
        _filtered += (error-_filtered)*dt/(.35 - .17 * urgency + dt);
        if (dt > 0) _velocity += ((_filtered-old)/dt-_velocity)*dt/(.7 - .25 * urgency + dt);
        double previous = _target;
        // Only carry forward the correction actually applied. This prevents
        // accumulated demand while the combined target is at its limit.
        double feedback = previous - _preview;
        double trim = CurvePreview.InsideTrim(feed,_filtered,_velocity);
        double rate = forecast ? ImplementForecast.Rate(response, tow / speed, _filtered, _velocity) : FallbackRate;
        _rate = start || !forecast ? rate : _rate + (rate - _rate) * dt / (.25 + dt);
        double step = _rate * Min(dt,.1);
        double plan = 0, demandOffset = 0;
        if (!forecast) _forecast.Reset();
        bool planned = forecast && _forecast.TryPlan(path, track.IsClosed, segment, direction, along,
            lengthAhead, look, RigGeometry.AttachX(config.Vehicle, tool), tow, tool.TrailingToolToPivotLength,
            speed, response, dt, east, north, heading, workingPoint.GetValueOrDefault(), previous,
            feed, cap, _rate, out plan, out demandOffset);
        double allowance = Min(PathLimit,cap);
        _preview = Clamp(_preview,-allowance,allowance);
        _preview += Clamp(Clamp(feed+trim,-allowance,allowance)-_preview,-step,step);

        // Predict the motion already commanded through the tractor and trailing axle.
        double lag = tow/speed;
        if (session.Live && session.Calibration is { } measured)
        {
            double recovery = (measured.LeftRecovery+measured.RightRecovery)/2;
            lag = .65*lag+.35*Max(.5,recovery-response);
        }
        lag = Clamp(lag,.5,12);
        double horizon = Clamp(response+.55*lag,1,6);
        double ea = Exp(-horizon/response), eb = Exp(-horizon/lag);
        double fraction = Abs(response-lag)<.0001 ? 1-(1+horizon/response)*ea
            : 1-(lag*eb-response*ea)/(lag-response);
        double future = _filtered+_velocity*lag*(1-eb)+(previous-tractor)*fraction;
        if (!double.IsFinite(future)) return false;
        // Estimate steady side draft from the trailing axle response. Subtract
        // the tractor displacement that drove this interval, excluding the bend.
        // Never accumulate a second command for motion already in progress.
        if (dt > 0)
        {
            double observed = _lastError + lag*(error-_lastError)/dt - _lastResidual;
            if (!double.IsFinite(observed)) return false;
            // Two short filters follow a change in side load before the accumulated
            // offset drives the implement back across the line.
            const double filterSeconds = .35;
            _draft += (Clamp(observed,-cap,cap)-_draft)*dt/(filterSeconds+dt);
            _slowDraft += (_draft-_slowDraft)*dt/(filterSeconds+dt);
            _elapsed += dt;
        }
        _lastError = error;
        // In pass order the hitch trails the pivot even on a B-to-A pass.
        double across = (Sin(heading)*dy-Cos(heading)*dx)/len;
        double hitchFromPivot = RigGeometry.AttachX(config.Vehicle, tool);
        if (!double.IsFinite(hitchFromPivot)) return false;
        _lastResidual = tractor - feed + hitchFromPivot*across;

        // Keep calibrated acquisition for large errors and while the estimator
        // settles. Near the pass blend toward the final error at this target.
        double blend = Clamp((Abs(_filtered)-.08)/.52,0,1);
        blend *= blend*(3-2*blend);
        double weight = (1-blend)*Clamp((_elapsed-.1)/(response+lag),0,1);
        double settled = feedback + _slowDraft;
        _holding = Abs(settled) < (_holding ? .012 : .003);
        double fine = _holding ? 0 : settled;
        // Resume the faster response when the tool is escaping the pass.
        if (_filtered*_velocity > 0 && Abs(_velocity) > .01) weight = 0;
        double demand = CopySign(Max(0,Abs(future)-.006),future);
        double gain = .45*tool.PassiveAggressiveness/100;
        // Ease off as the predicted error closes, including the motion already
        // commanded. Leave the operator's offset and slew limits unchanged.
        double scale = .40 + .85 * Clamp((Abs(future) - .015) / .045, 0, 1);
        gain *= 1 + adaptive * (scale - 1);
        demand += weight*(fine-demand);
        // Opposing feedback can cancel the path before moving to the other side.
        double requested = feedback - Min(dt,.1)*Clamp(gain*demand,-_rate,_rate);
        // During a disturbance steer toward an absolute tractor position.
        // The steady target cancels draft. Subtract the tractor's remaining
        // displacement and one second of lateral travel to brake the return.
        // Keep the fine hold around zero and the original large-error acquisition.
        double displacement = tractor - feed + _slowDraft;
        double strength = Clamp(tool.PassiveAggressiveness/100d, .5, 1.5);
        double recoveryTarget = -_slowDraft - strength*(2*_filtered + 1.5*displacement) - speed*across;
        double motion = Abs(_filtered) + .5*Abs(_velocity);
        double mix = (1-blend)*Clamp((motion-.002)/.008,0,1)*Clamp((_elapsed-.1)/response,0,1);
        // A sudden large error can precede the filtered signal. Let acquisition
        // unwind a saturated target immediately in that case.
        mix *= Clamp((.60-Abs(error))/.30,0,1);
        double bounded = feedback + Clamp(recoveryTarget-feedback,-step,step);
        requested += mix*(bounded-requested);
        // With a slow tractor the implement can still be closing rapidly when
        // the tractor is already across the pass. Brake for both lateral speeds.
        // Blend over one second of additional calibrated response time.
        double damping = Clamp(response - 1.2, 0, 1);
        if (damping > 0)
        {
            double lateral = speed * across;
            const double positionGain = .4;
            double brake = positionGain * (tractor - feed) + .45 * Min(response, 3) * lateral;
            double closing = _filtered + Min(lag, 4) * _velocity;
            double correction = -.3 * strength * closing - brake;
            // Follow the hitch with a second, rigid drawbar. Its working point
            // cuts inside on bends even with no side load. Only the measured
            // displacement relative to this model belongs in persistent draft.
            if (workingPoint is { } work)
            {
                double hx = east + hitchFromPivot * Sin(heading);
                double hy = north + hitchFromPivot * Cos(heading);
                double length = tow + tool.TrailingToolToPivotLength;
                double angle = start
                    ? Atan2(hx - work.Easting, hy - work.Northing) + Atan2(tool.Offset, length)
                    : Atan2(hx - _axleEast, hy - _axleNorth);
                double sn = Sin(angle), cs = Cos(angle);
                _axleEast = hx - tow * sn;
                _axleNorth = hy - tow * cs;
                double slip = direction * ((work.Easting - hx) * cs - (work.Northing - hy) * sn - tool.Offset);
                if (!double.IsFinite(slip + _axleEast + _axleNorth)) return false;
                _sideDraft += (Clamp(slip, -cap, cap) - _sideDraft) * dt / (.65 + dt);
            }
            // Cancel the measured slip once and brake relative to the shifted
            // tractor position. Curve preview and InsideTrim remain independent.
            double damped = correction - (1 + positionGain) * _sideDraft;
            damped += _bend.Update(feed, _filtered, _velocity, previous - tractor,
                response, horizon, dt, Sign(feed) * previous < cap - step);
            if (planned) damped = plan;
            double next = feedback + Clamp(damped - feedback, -step, step);
            requested += damping * (next - requested);
        }
        double desired = Clamp(_preview + requested, -cap, cap);
        target = _target = Clamp(previous+Clamp(desired-previous,-step,step),-cap,cap);
        _warning.Update(target, planned ? demandOffset : _preview + requested, cap, dt);
        preview = _preview;
        return true;
    }

    // Intersect the hitch locus with the normal at the future tractor station.
    internal static double Tangent(IReadOnlyList<Vec3> path, bool closed, int segment,
        double along, int direction, double lead, double length)
    {
        int count = closed ? path.Count : path.Count-1;
        bool Sample(double distance, out double e, out double n)
        {
            e = n = 0;
            int i = segment;
            double s = along+distance;
            for (int j=0; j<=Min(count,512); j++)
            {
                if (s < 0)
                {
                    if (i==0 && !closed) return false;
                    i = (i+count-1)%count;
                }
                var a = path[i];
                var b = path[(i+1)%path.Count];
                double x = b.Easting-a.Easting, y = b.Northing-a.Northing;
                double span = Sqrt(x*x+y*y);
                if (s < 0) s += span;
                if (s < 0) continue;
                if (span > 1e-6 && s <= span)
                {
                    e = a.Easting+x*s/span;
                    n = a.Northing+y*s/span;
                    return true;
                }
                s -= span;
                if (++i == count && !closed) return false;
                i %= count;
            }
            return false;
        }
        bool Unit(double s, out double x, out double y)
        {
            x = y = 0;
            if (!Sample(s-.75,out double ae,out double an) ||
                !Sample(s+.75,out double be,out double bn)) return false;
            double len = Sqrt((be-ae)*(be-ae)+(bn-an)*(bn-an));
            if (len < 1.4) return false;
            x = (be-ae)/len;
            y = (bn-an)/len;
            return true;
        }
        double station = direction*lead;
        if (!Sample(station,out double te,out double tn) || !Unit(station,out double tx,out double ty)) return 0;
        double u = station-direction*length;
        for (int i=0; i<7; i++)
        {
            if (!Sample(u,out double e,out double n) || !Unit(u,out double x,out double y)
                || x*tx+y*ty < .5) return 0;
            double de = e+direction*length*x-te, dn = n+direction*length*y-tn;
            double residual = de*tx+dn*ty;
            if (Abs(residual)<.0001) return de*ty-dn*tx;
            u -= residual;
        }
        return 0;
    }
}

// An inside error during turn entry can be normal trailer lag. Learn only
// when the tractor also remains inside its commanded path for a response time.
// All signs are in stored pass order, including when driving B to A.
internal struct BendCorrection
{
    private double _trim, _insideTime, _shortfall;
    private int _direction;

    internal double Update(double feed, double error, double rate, double targetMinusTractor,
        double response, double horizon, double dt, bool hasRoom)
    {
        int direction = Sign(feed);
        double limit = Min(.075, .22 * Abs(feed));
        if (direction != _direction || limit < .01)
        {
            this = default;
            if (limit < .01) return 0;
            _direction = direction;
        }

        // Positive values below mean the tractor and implement are inside.
        double inside = -direction * error;
        double deficit = Clamp(direction * targetMinusTractor, -.15, .15);
        _shortfall = Max(0, _shortfall + (deficit - _shortfall) * dt / (response + dt));
        _insideTime = inside > .025 && deficit > .05 ? Min(response, _insideTime + dt) : 0;
        double wanted = Min(limit, Max(0, _shortfall - .04));
        double remaining = inside - Max(0, direction * rate) * horizon;
        if (_insideTime >= response && remaining > .012 && hasRoom && _trim < wanted)
            _trim += Min(wanted - _trim, dt * Min(.025, 2 * remaining / horizon));
        else if (inside < 0 || _trim > wanted)
            _trim *= response / (response + dt);
        _trim = Min(_trim, limit);
        return direction * _trim;
    }
}
