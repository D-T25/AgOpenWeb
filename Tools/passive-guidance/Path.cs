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
    internal double TargetRate { get; set; }
    private double _target;
    private SimulatorConfig.PathSession? _session;
    private TrackModel? _track;
    private double _stationOffset, _filtered, _velocity, _preview;
    private double _lastError, _lastResidual, _draft, _slowDraft, _elapsed;
    private bool _holding;
    public static double[] P;
    public double Plan;
    private Residual _res;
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
        double feed = 0, continuation = 1;
        if (!track.IsABLine && tool.CurveCompensation)
        {
            double along = Clamp(((east-a.Easting)*dx+(north-a.Northing)*dy)/len,0,len);
            double hitch = RigGeometry.AttachX(config.Vehicle,tool), behind = tool.TrailingToolToPivotLength;
            // Equivalent tangent length matches the steady-radius hitch geometry.
            // Nonzero hitch and working-point offsets are approximate in transitions.
            double squared = tow*tow-hitch*hitch-behind*behind;
            if (squared <= 0) return false;
            double lead = P[0]<4 ? speed*response : P[0]!=5 ? P[1] : .75*P[1]+.25*speed*response;
            lead += P[0] switch {6 => .5, 7 => 1, 8 => -.5, _ => 0};
            feed = Tangent(path,track.IsClosed,segment,along,direction,lead,Sqrt(squared));
            if (P[0]>=2)
            {
                double now = Tangent(path,track.IsClosed,segment,along,direction,0,Sqrt(squared));
                double later = Tangent(path,track.IsClosed,segment,along,direction,lead+tow,Sqrt(squared));
                if (P[0]==10) {
                    double ahead = Tangent(path,track.IsClosed,segment,along,direction,lead+.5,Sqrt(squared));
                    if (ahead*feed>=0 && Abs(ahead)>Abs(feed)) feed=ahead;
                }
                if (P[0]==9) {
                    double futureOffset = Tangent(path,track.IsClosed,segment,along,direction,lead+speed*1.5,Sqrt(squared));
                    feed = Clamp(feed, futureOffset-1.5*TargetRate, futureOffset+1.5*TargetRate);
                }
                // Fade learned correction as the required offset falls or reverses.
                continuation = Abs(feed) < .01 ? 0 : Clamp(later/feed,0,1);
                if (P[0]==3) feed = .25*now + .60*feed + .15*later;
            }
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
            _bend = default; _res=default;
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
        double step = TargetRate*Min(dt,.1);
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
        double requested = feedback - Min(dt,.1)*Clamp(gain*demand,-TargetRate,TargetRate);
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
            damped += P[0]>0 ? _res.Update(feed,_filtered,_velocity,response,horizon,dt,previous,cap,1.5,continuation,TargetRate) : _bend.Update(feed, _filtered, _velocity, previous - tractor,
                response, horizon, dt, Sign(feed) * previous < cap - step);
            if(P[0]>=11) damped += (P[0]==11?.5:1)*(Plan-damped);
            double next = feedback + Clamp(damped - feedback, -step, step);
            requested += damping * (next - requested);
        }
        double desired = Clamp(_preview + requested, -cap, cap);
        target = _target = Clamp(previous+Clamp(desired-previous,-step,step),-cap,cap);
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
internal struct Residual
{
    private double _trim, _duration;
    private int _bend, _side;
    public double Update(double feed, double error, double rate, double response, double horizon, double dt, double previous, double cap, double gain, double continuation, double targetRate)
    {
        double limit = Min(.075, .22 * Abs(feed)) * continuation;
        if (_bend != Sign(feed) || limit < .01)
        {
            this = default;
            if (limit < .01) return 0;
            _bend = Sign(feed);
        }
        int side = Sign(error);
        if (side != _side || Abs(error) < .005) _duration = 0;
        _side = side;
        _duration += dt;
        double remaining = Abs(error) + Min(0, side * rate) * horizon;
        if (_trim * error > 0) _trim *= response / (response + 2 * dt);
        if (_duration >= response && remaining > .005 && -side * previous < cap - targetRate*dt)
        {
            double away = Clamp(side * rate * horizon, 0, remaining);
            _trim -= side * dt * Min(.025, gain * (remaining - .005 + .5 * away) / horizon);
        }
        return _trim = Clamp(_trim, -limit, limit);
    }
}
