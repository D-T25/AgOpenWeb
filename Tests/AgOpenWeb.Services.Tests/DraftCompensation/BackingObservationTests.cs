// SPDX-License-Identifier: Apache-2.0
using AgOpenWeb.Models;
using AgOpenWeb.Models.Base;
using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Services.DraftCompensation;
using NUnit.Framework;
using TrackModel = AgOpenWeb.Models.Track.Track;

namespace AgOpenWeb.Services.Tests.DraftCompensation;

public sealed class BackingObservationTests
{
    [TestCase("ready")]
    [TestCase("select-pass")]
    [TestCase("manual-only")]
    [TestCase("unsupported-tool")]
    [TestCase("tractor-heading")]
    [TestCase("implement-heading")]
    [TestCase("stale")]
    [TestCase("pose-mismatch")]
    public void ProjectsOnlyPairedAndPlausibleRtkWorkingPoint(string status)
    {
        var now = new DateTime(2026,1,1,0,0,0,DateTimeKind.Utc);
        var p = new LocalPlane(new Wgs84(48.4,-97.5), new SharedFieldProperties());
        var tr = TrackModel.FromABLine("North", new Vec3(0,-100,0), new Vec3(0,100,0));
        var v = new VehicleConfig { Wheelbase = 3, HitchLength = .65 };
        var cfg = new ToolConfig { IsToolTrailing = true, TrailingHitchLength = 6,
            TrailingToolToPivotLength = .25, ImplementGpsAntennaForeAft = 1,
            ImplementGpsAntennaRight = .2, IsToolTBT = status == "unsupported-tool" };
        var w = p.ConvertGeoCoordToWgs84(new GeoCoord(-5.4, status=="pose-mismatch"?4:.2));
        var fix = new ImplementGpsFix(now.AddMilliseconds(status == "stale" ? -400 : -30),
            w.Latitude, w.Longitude, 4, .4, 0, 0, status != "implement-heading");
        var b = BackingObservationBuilder.Create(8, now, now.AddMilliseconds(-20),
            tr,p,status!="select-pass",2,8,1,3,0,.4,true,status=="manual-only",
            status!="tractor-heading",fix,v,cfg,1,3);
        Assert.That(b.Status, Is.EqualTo(status));
        if (status != "ready") return;
        Assert.Multiple(() => {
            Assert.That(b.LineE, Is.EqualTo(8));
            Assert.That(b.ToolE, Is.EqualTo(1).Within(.001));
            Assert.That(b.ToolN, Is.EqualTo(-3.40).Within(.001));
            Assert.That(b.HitchToAxle, Is.EqualTo(6));
            Assert.That(b.Reverse, Is.True);
        });
    }

    [Test]
    public void ReceiptExpiryRejectsOldAndFutureTimestamps()
    {
        var now = DateTime.UtcNow;
        Assert.That(BackingObservationBuilder.Fresh(now,now.AddMilliseconds(-450)),Is.True);
        Assert.That(BackingObservationBuilder.Fresh(now,now.AddMilliseconds(-451)),Is.False);
        Assert.That(BackingObservationBuilder.Fresh(now,now.AddMilliseconds(60)),Is.False);
    }
}
