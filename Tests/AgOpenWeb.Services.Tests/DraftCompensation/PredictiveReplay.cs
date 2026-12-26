// SPDX-License-Identifier: Apache-2.0
using AgOpenWeb.Models.Base;
using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Services.DraftCompensation;
using NUnit.Framework;
using TrackModel = AgOpenWeb.Models.Track.Track;

namespace AgOpenWeb.Services.Tests.DraftCompensation;

// Run the measurement and predictive stages separately so a measurement
// accidentally commanding an offset fails even when prediction is valid.
internal sealed class PredictiveReplay
{
    private readonly PredictivePath _path = new();
    private readonly ConfigurationStore _config = new();
    private readonly SimulatorConfig.PathSession _session = new(new object(), false, null, 0, 0, 0, 0, false);

    public PredictiveReplay()
    {
        _config.Tool.SetToolType("trailing");
        _config.Tool.TrailingHitchLength = 6;
        _config.Tool.DraftMaximumOffsetMeters = 1;
        _config.Tool.CurveCompensation = false;
    }

    internal double Step(ContinuousDraftGuidance gps, TrackModel track, double zero,
        Vec3 tractor = default, double offset = 0, IReadOnlyList<Vec3>? curve = null)
    {
        Assert.That(zero, Is.Zero);
        if (!gps.HasValidImplementError) { _path.Reset(); return 0; }
        Assert.That(_path.TryStep(_session, _config, track, 0, offset, curve, gps.ProjectedSegment,
            tractor.Easting, tractor.Northing, tractor.Heading, curve == null ? 2 : 2.5,
            gps.ImplementCrossTrackErrorMeters, gps.ProcessedUtc, 0, out double target, out _), Is.True);
        return target;
    }
}
