// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0
using AgOpenWeb.Models.Base;
using static System.Math;

namespace AgOpenWeb.Services.DraftCompensation;

// One instance per GPS worker. Predictions never write to the pass or the operator's limits.
internal sealed class ImplementForecast
{
    private double _axleE, _axleN, _slip, _age, _plan, _demand;
    private bool _ready;
    internal void Reset() { _ready = false; _slip = _age = 0; }

    internal static double Rate(double response, double transit, double error, double velocity)
    {
        double remaining = Abs(error) + Sign(error) * velocity * response;
        double urgency = Clamp((remaining - .008) / .12, 0, 1);
        // Reference travel budget from the rate study. Raising the operator offset
        // must not implicitly raise the speed of the target.
        return Min(.35, .762 / Max(response, transit) * (1 + .65 * urgency));
    }

    internal bool TryPlan(IReadOnlyList<Vec3> path, bool closed, int segment, int direction,
        double along, double length, double look, double hitch, double tow, double behind,
        double speed, double response, double dt, double east, double north, double heading,
        Vec3 work, double previous, double feed, double cap, double rate,
        out double plan, out double demand)
    {
        plan = demand = 0;
        double hx = east + hitch * Sin(heading), hy = north + hitch * Cos(heading);
        double angle = Atan2(hx - work.Easting, hy - work.Northing);
        double axleE = hx - tow * Sin(angle), axleN = hy - tow * Cos(angle);
        if (!double.IsFinite(angle + look + length) || look < .5 || look > 30 ||
            Cos(angle - heading) < .5 || dt <= 0) { Reset(); return false; }
        if (_ready)
        {
            double expected = Atan2(hx - _axleE, hy - _axleN);
            double observed = tow * Sin(expected - angle) / dt;
            _slip += (Clamp(observed, -.2, .2) - _slip) * dt / (.4 + dt);
        }
        _axleE = axleE;
        _axleN = axleN;
        _age += dt;
        if (_ready && _age < .165)
        {
            plan = _plan;
            demand = _demand;
            return true;
        }
        _age = 0;
        _ready = false;
        double duration = Max(response + 2, (look + tow * .5) / speed);
        const double step = .165;
        if (duration > 12) return false;
        double station = 0, offset = previous, delta = previous - feed;
        for (int i = 0; i < Round(duration / step); i++)
        {
            double lead = station + look;
            if (!Sample(lead, out double x, out double y, out double tx, out double ty)) return false;
            double geometry = PredictivePath.Tangent(path, closed, segment, along, direction, lead, length);
            offset += Clamp(Clamp(geometry + delta, -cap, cap) - offset, -rate * step, rate * step);
            double right = (x + offset * ty - east) * Cos(heading) - (y - offset * tx - north) * Sin(heading);
            double turn = step * 2 * speed * right / (look * look);
            east += speed * step * Sin(heading + turn / 2);
            north += speed * step * Cos(heading + turn / 2);
            heading += turn;
            hx = east + hitch * Sin(heading);
            hy = north + hitch * Cos(heading);
            angle = Atan2(hx - axleE - step * _slip * Cos(heading), hy - axleN + step * _slip * Sin(heading));
            axleE = hx - tow * Sin(angle);
            axleN = hy - tow * Cos(angle);
            station += speed * step;
            if (!Project(east, north, ref station, out _)) return false;
        }
        station -= tow + behind - hitch;
        if (!Project(axleE - behind * Sin(angle), axleN - behind * Cos(angle), ref station, out double predicted))
            return false;
        demand = _demand = previous - 1.25 * predicted;
        plan = _plan = delta - Clamp(1.25 * predicted, -.24, .24);
        return _ready = double.IsFinite(plan + demand);

        // Reproject locally in travel order. Error and offset stay in stored pass order.
        bool Project(double e, double n, ref double s, out double error)
        {
            error = 0;
            for (int i = 0; i < 4; i++)
            {
                if (!Sample(s, out double x, out double y, out double tx, out double ty)) return false;
                double ds = (e - x) * tx + (n - y) * ty;
                if (Abs(ds) < .02)
                {
                    error = (e - x) * ty - (n - y) * tx;
                    return true;
                }
                s += direction * ds;
            }
            return false;
        }
        bool Sample(double s, out double x, out double y, out double tx, out double ty)
        {
            x = y = tx = ty = 0;
            int count = closed ? path.Count : path.Count - 1;
            int j = segment;
            double d = along + direction * s;
            for (int k = 0; k < Min(512, count); k++)
            {
                bool back = d < 0;
                if (back && --j < 0) { if (!closed) return false; j = count - 1; }
                if (j >= count) { if (!closed) return false; j = 0; }
                var a = path[j];
                var b = path[(j + 1) % path.Count];
                tx = b.Easting - a.Easting;
                ty = b.Northing - a.Northing;
                double span = Sqrt(tx * tx + ty * ty);
                if (back) d += span;
                if (d >= 0 && d <= span && span > 1e-6)
                {
                    tx /= span;
                    ty /= span;
                    x = a.Easting + d * tx;
                    y = a.Northing + d * ty;
                    return true;
                }
                if (!back) { d -= span; j++; }
            }
            return false;
        }
    }
}
