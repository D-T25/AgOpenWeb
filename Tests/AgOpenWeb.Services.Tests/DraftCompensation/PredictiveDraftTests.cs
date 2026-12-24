// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0
using AgOpenWeb.Services.DraftCompensation;
using NUnit.Framework;

namespace AgOpenWeb.Services.Tests.DraftCompensation;

public sealed class PredictiveDraftTests
{
    [TestCase(1)]
    [TestCase(-1)]
    public void PersistentBiasSettlesAndGapClearsTrim(int side)
    {
        var controller = new PredictiveDraftController();
        var rig = new DraftGeometry(12, 1.8, 0, 0, true, 50, true);
        double tractor = 0, error = side * .05, previous = 0;
        for (int i = 0; i < 1200; i++)
        {
            double offset = controller.Update(i == 0 ? 0 : .1, error, tractor, 0, 2.5, rig, 1);
            Assert.That(Math.Abs(offset - previous), Is.LessThanOrEqualTo(.015001));
            previous = offset;
            tractor += (offset - tractor) * .12;
            error += (tractor + side * .05 - error) * .02;
        }
        Assert.That(Math.Abs(error), Is.LessThan(.005));
        Assert.That(controller.Update(2, error, tractor, 0, 2.5, rig, 1), Is.Zero);
    }

    [Test]
    public void AcquisitionDoesNotStackWhileTractorHasNotResponded()
    {
        var controller = new PredictiveDraftController();
        var rig = new DraftGeometry(12, 1.8, 0, 0, true, 50, false);
        controller.Update(0, 4, 4, 0, 2, rig, 1);
        for (int i = 0; i < 300; i++)
            controller.Update(.1, 4, 4, 0, 2, rig, 1);
        Assert.That(controller.Offset, Is.EqualTo(-1));
        controller.Reset();
        Assert.That(controller.Offset, Is.Zero);
    }

    [Test]
    public void HoldFollowsCurveAndReleasesWhenDraftChanges()
    {
        var c = new PredictiveDraftController();
        var rig = new DraftGeometry(12, 0, 0, 0, true, 50, true);
        c.Update(0, 0, 0, 0, 2, rig, 1);
        for (int i = 0; i < 30; i++)
            c.Update(.1, 0, i * .01, i * .01, 2, rig, 1);
        Assert.That(c.HoldingTrim, Is.True);
        Assert.That(c.Offset, Is.EqualTo(.29).Within(.001));
        for (int i = 0; i < 40; i++)
            c.Update(.1, .05, .29, .29, 2, rig, 1);
        Assert.That(c.Offset, Is.LessThan(.27));
        c.Reset();
        Assert.That(c.HoldingTrim, Is.False);
    }
}
