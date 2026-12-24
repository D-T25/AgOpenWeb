// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0
using System;

namespace AgOpenWeb.Services.DraftCompensation;

/// <summary>Dimensions in metres. Zero tow length selects the legacy feedback path.</summary>
public readonly record struct DraftGeometry(double Tow, double Hitch, double BehindPivot,
    double ToolShift, bool SameWay, double Aggressiveness, bool Simulator);

/// <summary>Offsets are track-right positive, including when driving B to A.</summary>
internal sealed class PredictiveDraftController
{
    private double _filtered, _rate, _trim;
    private double _lastError, _lastResidual, _estimate, _slow;
    internal bool HoldingTrim { get; private set; }
    private bool _initialized;
    public double Offset { get; private set; }

    public void Reset()
    {
        HoldingTrim = _initialized = false;
        _lastError = _lastResidual = _estimate = _slow = 0;
        _filtered = _rate = _trim = Offset = 0;
    }

    public double Update(double dt, double error, double tractorError, double preview,
        double speed, DraftGeometry rig, double limit)
    {
        if (!_initialized || dt <= 0 || dt > 1.25)
        {
            Reset();
            _filtered = _lastError = error;
            _lastResidual = tractorError - preview;
            _estimate = _slow = Math.Clamp(error - _lastResidual, -limit, limit);
            _initialized = true;
            return 0;
        }

        double previous = _filtered;
        _filtered += (error - _filtered) * dt / (.35 + dt);
        _rate += ((_filtered - previous) / dt - _rate) * dt / (.8 + dt);

        // Blend acquisition into fine tracking. Count approach motion once, and never
        // use it to reverse the correction before the tool actually crosses.
        double gain = rig.Aggressiveness / 100;
        double blend = Math.Clamp((Math.Abs(_filtered) - .08) / .52, 0, 1);
        blend *= blend * (3 - 2 * blend);
        double response = .8 + rig.Tow / speed;
        double remaining = _filtered;
        if (_filtered * _rate < 0)
            remaining = Math.CopySign(Math.Max(0, Math.Abs(_filtered)
                - Math.Abs(_rate) * Math.Min(2, response * .35)), _filtered);

        // Estimate steady draft from tool motion minus tractor displacement relative
        // to the curve. Filter before deciding whether more trim is warranted.
        double observed = _lastError + rig.Tow / speed * (error - _lastError) / dt - _lastResidual;
        _lastError = error;
        _lastResidual = tractorError - preview;
        _estimate += (observed - _estimate) * dt / (2 + dt);
        _slow += (_estimate - _slow) * dt / (1.2 + dt);

        double predicted = _trim + _slow;
        HoldingTrim = Math.Abs(predicted) < (HoldingTrim ? .012 : .003);
        double step = Math.Min(.2, (.10 + .10 * gain) * dt);
        if (!HoldingTrim && blend < 1)
        {
            double change = -predicted * (.6 + 1.2 * gain) * dt * (1 - blend);
            _trim = Math.Clamp(_trim + Math.Clamp(change, -step, step), -limit, limit);
        }

        // Only the learned bias can freeze. Always follow the current curve and
        // taper the acquisition command independently as the drill closes in.
        double acquisition = (.25 + .65 * gain) * Math.Clamp(rig.Tow / 12, .5, 1.5) * remaining;
        double target = Math.Clamp(preview + _trim - blend * acquisition, -limit, limit);
        Offset += Math.Clamp(target - Offset, -step, step);
        return Offset;
    }
}
