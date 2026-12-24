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
    public double Offset { get; private set; }

    public void Reset()
    {
        _filtered = _rate = _trim = Offset = 0;
    }

    public double Update(double dt, double error, double tractorError, double preview,
        double speed, DraftGeometry rig, double limit)
    {
        if (dt <= 0 || dt > 1.25)
        {
            Reset();
            _filtered = error;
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

        // The target is absolute. Do not accumulate the acquisition correction.
        // Unfinished tractor motion also damps the slow integral term.
        double pending = Offset - tractorError;
        double proportional = (.25 + .9 * gain) * (1 - blend)
            + (.25 + .65 * gain) * Math.Clamp(rig.Tow / 12, .5, 1.5) * blend;
        double change = -(remaining + .5 * pending) * (.22 + .9 * gain)
            * dt / response * (1 - blend);
        if (Math.Abs(_filtered) < .003) change = 0;
        double demand = preview + _trim - proportional * remaining;
        double step = Math.Min(.2, (.10 + .10 * gain) * dt);
        if (Math.Abs(demand + change) <= limit && Math.Abs(demand + change - Offset) <= step
            || change * _trim < 0)
            _trim = Math.Clamp(_trim + change, -limit, limit);

        double target = Math.Clamp(preview + _trim - proportional * remaining, -limit, limit);
        Offset += Math.Clamp(target - Offset, -step, step);
        return Offset;
    }
}
