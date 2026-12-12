// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0
using System;
using AgOpenWeb.Models;
using AgOpenWeb.Models.Base;
using AgOpenWeb.Models.Track;
using AgOpenWeb.Services.DraftCompensation;
using NUnit.Framework;
using TrackModel = AgOpenWeb.Models.Track.Track;

namespace AgOpenWeb.Services.Tests.DraftCompensation;

[TestFixture]
public sealed class SimulatedImplementGpsTests
{
    private static readonly DateTime Epoch = new(2026, 1, 1, 0, 0, 0, DateTimeKind.Utc);

    [Test]
    public void SimulatedAntennaIncludesConfiguredLeverArmAndRightDraft()
    {
        var tractor = new Position { Latitude = 48, Longitude = -97, Heading = 0, Speed = 2 };
        var fix = SimulatedImplementGps.Create(Epoch, tractor, 10, 20,
            antennaForeAftMeters: 1, antennaRightMeters: 0.3, draftOffsetMeters: 0.2);

        Assert.Multiple(() =>
        {
            Assert.That(fix.LocalEastingMeters, Is.EqualTo(10.5).Within(1e-9));
            Assert.That(fix.LocalNorthingMeters, Is.EqualTo(21).Within(1e-9));
            Assert.That(fix.FixQuality, Is.EqualTo(4));
            Assert.That(fix.HasDualHeading, Is.True);
        });
    }

    [Test]
    public void SimulatedRightDraftMovesPassiveGuidanceLineLeft()
    {
        DateTime now = Epoch;
        using var receiver = new ImplementGpsUdpReceiver();
        using var guidance = new ContinuousDraftGuidance(receiver, () => now);
        var plane = new LocalPlane(new Wgs84(48, -97), new SharedFieldProperties());
        var track = TrackModel.FromABLine("A-B", new Vec3(0, -100, 0), new Vec3(0, 100, 0));
        var tractor = new Position { Latitude = 48, Longitude = -97, Heading = 0, Speed = 2 };
        double offset = 0;

        for (int i = 0; i < 30; i++)
        {
            now = Epoch.AddMilliseconds(i * 200);
            double north = i * 0.4;
            guidance.ProcessSimulatedFix(SimulatedImplementGps.Create(now, tractor,
                0, north, antennaForeAftMeters: 1.2, antennaRightMeters: 0.25));
            offset = guidance.Update(2, 0, north, track, plane, 0,
                enabled: true, autoSteerEngaged: true, reversing: false, inTurn: false,
                antennaForeAftMeters: 1.2, antennaRightMeters: 0.25, maximumOffsetMeters: 1);
        }

        Assert.That(offset, Is.LessThan(0), "a simulated implement right of the pass must shift guidance left");
    }
}
