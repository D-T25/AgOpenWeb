// SPDX-License-Identifier: Apache-2.0
using System;
using AgOpenWeb.Models;
using AgOpenWeb.Models.Base;
using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Models.State;
using AgOpenWeb.Services.Interfaces;
using TrackModel = AgOpenWeb.Models.Track.Track;

namespace AgOpenWeb.Services.DraftCompensation;

/// <summary>Side-effect-free construction of a live, timestamped backing observation.</summary>
internal static class BackingObservationBuilder
{
    internal static (string Status, string Source) TractorInput(GpsData data,
        ConnectionConfig config, IGpsHeadingFusionService heading, bool simulator)
    {
        if (simulator || !data.IsValid || data.FixQuality != 4) return ("tractor-rtk", "");
        if (config.IsDualGps)
            return data.HasDualHeading && !config.AutoDualFix ? ("ready", "dual") : ("tractor-heading", "");
        if (data.HasDualHeading || !data.ImuValid || !double.IsFinite(data.ImuHeading)
            || data.ImuHeading is < 0 or > 360)
            return ("tractor-heading", "");
        return heading.HasAnchoredImuHeading ? ("ready", "single-imu") : ("tractor-initialize", "");
    }

    internal static BackingObservation Create(long context, DateTime utcNow, DateTime tractorTime,
        TrackModel? track, LocalPlane? plane, bool hasField, int pass, double offset,
        double e, double n, double heading, double speed, bool reverse, bool busy, bool reliableTractor,
        ImplementGpsFix? fix, VehicleConfig vehicle, ToolConfig tool, double driftE, double driftN,
        string tractorError = "tractor-heading")
    {
        BackingObservation Empty(string code) =>
            new(code, context, 0, 0, "", pass, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, false, 0, 0, 0, 0);
        if (!hasField || plane is null || track?.IsABLine != true) return Empty("select-pass");
        if (busy) return Empty("manual-only");
        if (!tool.IsToolTrailing || tool.IsToolTBT || vehicle.Type != VehicleType.Tractor)
            return Empty("unsupported-tool");
        double h = Math.Abs(vehicle.HitchLength), l = tool.TrailingHitchLength;
        if (!Finite(e, n, heading, speed, h, l, offset, vehicle.Wheelbase, tool.TrailingToolToPivotLength)
            || vehicle.Wheelbase is < 1 or > 7 || h > 4 || l is < 2 or > 15
            || Math.Abs(tool.TrailingToolToPivotLength) >= l || speed < 0)
            return Empty("geometry");
        if (!reliableTractor) return Empty(tractorError);
        if (fix is not { FixQuality: 4, HasDualHeading: true, HeadingDegrees: double ih }
            || !Finite(ih))
            return Empty("implement-heading");
        DateTime tx = tractorTime.ToUniversalTime(), ix = fix.ReceivedUtc.ToUniversalTime();
        if (!Fresh(utcNow, tx) || !Fresh(utcNow, ix) || Math.Abs((tx - ix).TotalSeconds) > .25)
            return Empty("stale");
        var antenna = plane.ConvertWgs84ToGeoCoord(new Wgs84(fix.Latitude, fix.Longitude));
        if (!ImplementWorkingPoint.TryProject(antenna.Easting + driftE, antenna.Northing + driftN,
                tool.ImplementGpsAntennaForeAft, tool.ImplementGpsAntennaRight,
                tool.ImplementGpsAntennaHeight, ih, fix.RollDegrees, true, out double we, out double wn))
            return Empty("implement-heading");

        Vec3 a = track.Points[0], b = track.Points[1];
        double dx = b.Easting - a.Easting, dy = b.Northing - a.Northing;
        if (!Finite(a.Easting, a.Northing, dx, dy) || Math.Sqrt(dx * dx + dy * dy) < .01)
            return Empty("select-pass");
        double line = Math.Atan2(dx, dy), th = heading * Math.PI / 180, it = ih * Math.PI / 180;
        // Plausibility check: catches reversed body headings, wrong offsets, or a
        // receiver elsewhere in the yard. Not a replacement for physical calibration.
        double towToWork = l - tool.TrailingToolToPivotLength;
        if (Math.Cos(th - it) <= 0) return Empty("pose-mismatch");
        double de = we - (e - h * Math.Sin(th) - towToWork * Math.Sin(it));
        double dn = wn - (n - h * Math.Cos(th) - towToWork * Math.Cos(it));
        if (de * de + dn * dn > .85 * .85) return Empty("pose-mismatch");
        return new("ready", context, new DateTimeOffset(tx).ToUnixTimeMilliseconds(),
            new DateTimeOffset(ix).ToUnixTimeMilliseconds(), track.Name, pass,
            a.Easting + offset * Math.Cos(line), a.Northing - offset * Math.Sin(line), line,
            e, n, th, we, wn, it, speed, reverse, vehicle.Wheelbase, h, l,
            tool.TrailingToolToPivotLength);
    }

    internal static bool Fresh(DateTime now, DateTime t) => (now - t).TotalSeconds is >= -.05 and <= .45;
    private static bool Finite(params double[] values) => Array.TrueForAll(values, double.IsFinite);
}
