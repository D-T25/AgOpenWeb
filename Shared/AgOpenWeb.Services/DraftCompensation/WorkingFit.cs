// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0
using static System.Math;

namespace AgOpenWeb.Services.DraftCompensation;

// Distance-weighted samples from settled, unshifted passes, positive to travel-right.
internal sealed class WorkingFit
{
    private struct Bin
    {
        public double Distance, Roll, Slip, Curve, Tractor;
        public void Add(double ds, double roll, double slip, double curve, double tractor)
        {
            Distance += ds;
            double w = ds / Distance;
            Roll += w * (roll - Roll);
            Slip += w * (slip - Slip);
            Curve += w * (curve - Curve);
            Tractor += w * (tractor - Tractor);
        }
    }
    private Bin _left, _right, _up, _down, _level;
    internal double Level { get; private set; }
    internal double Slope { get; private set; }
    internal double Pivot { get; private set; }
    internal double Tracking { get; private set; }
    internal bool HasSlope => _up.Distance >= 10 && _down.Distance >= 10;
    internal bool HasLevel => HasSlope || _level.Distance >= 10;

    internal void Add(double ds, double roll, double slip, double k, double tractor,
        double point, double hitch, double nominal)
    {
        if (!double.IsFinite(ds+roll+slip+k+tractor+point+hitch+nominal) ||
            ds <= 0 || Abs(tractor) > .4 || Abs(slip) > 1.2 || Abs(roll) > 15) return;
        if (Abs(k) < .001)
        {
            if (roll >= 2) _up.Add(ds,roll,slip,k,tractor);
            else if (roll <= -2) _down.Add(ds,roll,slip,k,tractor);
            else if (Abs(roll) <= .5) _level.Add(ds,roll,slip,k,tractor);
            if (HasSlope)
            {
                Slope = Clamp((_up.Slip-_down.Slip)/(_up.Roll-_down.Roll),-.05,.05);
                Level = Clamp(_up.Slip-Slope*_up.Roll,-.20,.20);
            }
            else if (HasLevel) Level = Clamp(_level.Slip,-.20,.20);
            return;
        }
        if (point < .5 || Abs(k) is < .008 or > .05 || (!HasSlope && Abs(roll) > .5)) return;
        double residual = slip - Slope*roll;
        if (k > 0) _right.Add(ds,roll,residual,k,tractor);
        else _left.Add(ds,roll,residual,k,tractor);
        if (_left.Distance < 10 || _right.Distance < 10) return;
        double dk = _right.Curve - _left.Curve;
        // At low curvature, 2*slip/k approximates b² - hitch² - (point-b)².
        double squared = 2*(_right.Slip-_left.Slip)/dk;
        double b = (squared + hitch*hitch + point*point)/(2*point);
        if (b < Max(.5,.55*nominal) || b > 1.4*nominal) return;
        Pivot = b;
        Tracking = Clamp((_right.Tractor-_left.Tractor)/dk,-10,10);
    }
}
