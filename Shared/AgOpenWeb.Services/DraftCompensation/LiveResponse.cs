// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0
using AgOpenWeb.Models.Configuration;
using TrackModel = AgOpenWeb.Models.Track.Track;
using Preview = AgOpenWeb.Models.Configuration.SimulatorConfig.PreviewSetting;

namespace AgOpenWeb.Services.DraftCompensation;

/// <summary>GPS worker only. Temporary targets are in the AB frame. Never edit the pass or GPS fixes.</summary>
internal sealed class LiveResponse
{
    private enum Phase { Center, Out, Return }
    private Phase _phase;
    private Preview? _session, _pending;
    private TrackModel? _track;
    private double _pass, _last, _speed, _since, _stable, _origin, _tractor, _right, _return;
    private double _implementCentered;
    private double _progressAt, _progressError, _outLimit;
    private bool _advancing;
    private int _direction, _side;
    private const double Excursion = .10;

    internal Preview Step(Preview state, TrackModel track, double pass, double east, double north,
        double heading, double speed, double feedback, double error, double now, out double target, double physicalOffset = 0)
    {
        target = 0;
        if (ReferenceEquals(state, _session) && _pending != null) return _pending;
        Preview Stop(string message) => _pending = state with { Seconds = 0, Status = message };
        var a = track.Points[0];
        var b = track.Points[^1];
        double dx = b.Easting-a.Easting, dy = b.Northing-a.Northing;
        double length = Math.Sqrt(dx*dx + dy*dy);
        double alignment = (Math.Sin(heading)*dx + Math.Cos(heading)*dy)/length;
        // Compare the tractor with its own physical working line, including asymmetric implements.
        double x = physicalOffset*Math.Sign(double.IsFinite(alignment) ? alignment : 0) + ((east-a.Easting)*dy - (north-a.Northing)*dx)/length - pass;
        if (!double.IsFinite(x+alignment+speed+feedback+error+now) || speed is < .7 or > 3 ||
            Math.Abs(alignment) < .995 || Math.Abs(x) > .20 || Math.Abs(error) > .20)
            return Stop("Stopped · check speed, position and heading");
        int direction = Math.Sign(alignment);
        bool centered = Math.Abs(error) <= .025 && Math.Abs(x) <= .025 && Math.Abs(alignment) >= .99996;
        if (!ReferenceEquals(_session, state))
        {
            _session = state;
            _pending = null;
            if (!centered || Math.Abs(feedback) > .025 || now-state.RequestedAt is < 0 or > 1)
                return Stop("Start centered on a straight pass");
            _phase = Phase.Center;
            _track = track;
            _pass = pass;
            _direction = direction;
            _side = 1;
            _speed = speed;
            _stable = _since = _last = now;
            return state;
        }
        if (!ReferenceEquals(track, _track) || pass != _pass || direction != _direction ||
            now-_last is <= 0 or > .5 || now-_since > 15 || Math.Abs(speed-_speed) > .15*_speed)
            return Stop("Stopped · pass, timing or speed changed");
        _last = now;
        int sign = _direction*_side;
        if (_phase == Phase.Out)
        {
            double elapsed = now-_since;
            if ((x-_origin)*sign < -.04 || error*sign < -.05)
                return Stop("Stopped · unexpected outward response");
            if (_tractor == 0 && elapsed > 5) return Stop("Tractor response timed out");
            if (_tractor == 0 && (x-_origin)*sign >= .632*(Excursion-_origin*sign))
            {
                if (elapsed is < .1 or > 5) return Stop("Tractor response out of range");
                _tractor = elapsed;
                // At 65% of a step an ideal trailing axle has travelled about 1.05
                // drawbar lengths. Allow extra distance for residual error after reversal.
                double tow = state.Baseline?.Tow ?? 0;
                if (double.IsFinite(tow))
                    _outLimit = Math.Clamp(_tractor + 1.25 * tow / _speed, 10, 13);
            }
            double progress = error * sign;
            if (now - _progressAt >= 2)
            {
                _advancing = progress - _progressError >= .003;
                _progressAt = now;
                _progressError = progress;
            }
            // Never extend a stalled test or one where the tractor lost its position.
            if (elapsed > _outLimit || (elapsed > 10 &&
                (!_advancing || progress < .05 || x * sign < .075)))
                return Stop("Implement outward response timed out");
            if (_tractor == 0 || error*sign < .065 || x*sign < .075)
            {
                target = sign*Excursion;
                return state;
            }
            _phase = Phase.Return;
            _since = now;
            _stable = _implementCentered = -1;
            return state;
        }
        if (_phase == Phase.Return)
        {
            if (Math.Abs(error) > .025) _implementCentered = -1;
            else if (_implementCentered < 0) _implementCentered = now;
        }
        if (!centered)
        {
            _stable = -1;
            return state;
        }
        if (_stable < 0) _stable = now;
        if (now-_stable < 2) return state;
        if (_phase == Phase.Return)
        {
            double recovery = _implementCentered-_since;
            if (recovery < .1) return Stop("Recovery too fast to measure");
            if (_side < 0)
                return _pending = state with { Seconds = (_right+_tractor)/2,
                    RightDriftSeconds = _right, LeftDriftSeconds = _tractor,
                    RightRecovery = _return, LeftRecovery = recovery, Status = "Calibrated" };
            _right = _tractor;
            _return = recovery;
            _side = -1;
        }
        _phase = Phase.Out;
        _since = now;
        _origin = x;
        _tractor = 0;
        _outLimit = 10;
        _progressAt = now;
        _progressError = error * _side * _direction;
        _advancing = false;
        target = _side*_direction*Excursion;
        return state;
    }
}

/// <summary>Limit only the extra curve term. Loss of eligibility removes it immediately.</summary>
internal sealed class LiveCurveLimit
{
    private double _last, _value;
    private object? _arm;
    private TrackModel? _track;
    private int _pass;

    internal void Reset() { _arm = null; _value = 0; }

    internal double Apply(object arm, TrackModel track, int pass, double desired, double now)
    {
        double dt = now-_last;
        if (!ReferenceEquals(_arm, arm) || !ReferenceEquals(_track, track) || _pass != pass ||
            dt <= 0 || dt > .5 || !double.IsFinite(desired+now))
        {
            _arm = arm;
            _track = track;
            _pass = pass;
            _last = now;
            return _value = 0;
        }
        _last = now;
        double step = .10*Math.Min(.1, dt);
        _value += Math.Clamp(Math.Clamp(desired, -.20, .20)-_value, -step, step);
        return _value;
    }
}
