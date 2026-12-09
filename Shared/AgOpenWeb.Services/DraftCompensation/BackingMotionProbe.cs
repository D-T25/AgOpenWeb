// SPDX-License-Identifier: Apache-2.0
using System;
using AgOpenWeb.Models.State;

namespace AgOpenWeb.Services.DraftCompensation;

/// <summary>
/// Directly compares short GPS displacement with the facing heading for the
/// read-only preview. The regular steering reverse latch is not changed.
/// </summary>
internal sealed class BackingMotionProbe
{
    private double _east, _north;
    private long _lastFix;
    private bool _hasPoint;
    private int _direction;

    internal void Reset()
    {
        _hasPoint = false;
        _lastFix = 0;
        _direction = 0;
    }

    internal BackingObservation Apply(BackingObservation sample, double east, double north)
    {
        if (sample.Status != "ready" || !double.IsFinite(east) || !double.IsFinite(north))
        {
            Reset();
            return sample;
        }
        if (!_hasPoint || sample.TractorMs < _lastFix || sample.TractorMs - _lastFix > 600
            || sample.Speed <= .18)
        {
            _east = east;
            _north = north;
            _hasPoint = true;
            _direction = 0;
        }
        _lastFix = sample.TractorMs;
        double dx = east - _east, dy = north - _north;
        double length = Math.Sqrt(dx * dx + dy * dy);
        // Below this distance a normal RTK position wiggle could say forward.
        // Keep the mark locked and wait instead of treating unknown as forward.
        if (length >= .18)
        {
            double along = dx * Math.Sin(sample.TractorHeading) + dy * Math.Cos(sample.TractorHeading);
            _direction = Math.Abs(along) >= .8 * length ? Math.Sign(along) : 0;
            _east = east;
            _north = north;
        }

        return sample with
        {
            Reverse = _direction < 0,
            MotionPending = sample.Speed > .18 && _direction == 0
        };
    }
}
