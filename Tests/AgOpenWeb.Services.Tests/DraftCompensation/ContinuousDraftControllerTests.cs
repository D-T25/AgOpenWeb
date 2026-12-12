// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0
using System;
using System.Globalization;
using AgOpenWeb.Services.DraftCompensation;
using NUnit.Framework;

namespace AgOpenWeb.Services.Tests.DraftCompensation;

[TestFixture]
public sealed class ContinuousDraftControllerTests
{
    private static readonly DateTime Epoch = new(2026, 1, 1, 0, 0, 0, DateTimeKind.Utc);

    [Test]
    public void SteadyRightSideErrorLearnsAndRetainsCounterDraftBias()
    {
        var controller = new ContinuousDraftController();
        double result = 0;
        for (int i = 0; i < 200; i++)
            result = controller.Update(Epoch.AddSeconds(i * 0.1), 0.1, 4, 1.0, true);

        Assert.That(result, Is.LessThan(0), "right-side error should shift the target left");
        Assert.That(controller.BiasMeters, Is.LessThan(-0.1));

        for (int i = 200; i < 800; i++)
            result = controller.Update(Epoch.AddSeconds(i * 0.1), 0, 4, 1.0, true);

        Assert.Multiple(() =>
        {
            Assert.That(controller.BiasMeters, Is.LessThan(-0.1));
            Assert.That(result, Is.EqualTo(controller.BiasMeters).Within(0.002));
        });
    }

    [Test]
    public void SaturationBlocksBiasWindupAndSlewIsLimited()
    {
        var controller = new ContinuousDraftController();
        double previous = controller.Update(Epoch, 10, 4, 1.0, true);
        double current = controller.Update(Epoch.AddMilliseconds(100), 10, 4, 1.0, true);

        Assert.That(current - previous, Is.LessThanOrEqualTo(0.0200001));
        for (int i = 2; i < 1000; i++)
            current = controller.Update(Epoch.AddMilliseconds(i * 100), 10, 4, 1.0, true);

        Assert.Multiple(() =>
        {
            Assert.That(current, Is.EqualTo(-1.0).Within(1e-9));
            Assert.That(controller.BiasMeters, Is.Zero);
        });
    }

    [Test]
    public void InvalidInputAndLongGpsGapClearLearnedState()
    {
        var controller = new ContinuousDraftController();
        for (int i = 0; i < 200; i++)
            controller.Update(Epoch.AddSeconds(i * 0.1), 0.1, 4, 1.0, true);

        Assert.That(controller.Update(Epoch.AddSeconds(30), 0, 4, 1.0, true), Is.Zero);
        Assert.That(controller.BiasMeters, Is.Zero);
        Assert.That(controller.Update(Epoch.AddSeconds(31), double.NaN, 4, 1.0, true), Is.Zero);
        Assert.That(controller.BiasMeters, Is.Zero);
    }

    [Test]
    public void WrongWayBiasUnwindsWithoutRaisingTheSlewCap()
    {
        var controller = new ContinuousDraftController();
        DateTime t = Epoch;
        double applied = 0;
        for (int i = 0; i < 100; i++, t = t.AddSeconds(0.2))
            applied = controller.Update(t, 0.12, 4, 1.0, true);
        double originalBias = controller.BiasMeters;
        Assert.That(originalBias, Is.LessThan(-0.30));

        // A few isolated noisy fixes of the opposite sign must not dump the
        // retained counter-draft. A sustained departure must let it unwind.
        applied = controller.Update(t, -0.12, 4, 1.0, true);
        Assert.That(controller.BiasMeters, Is.EqualTo(originalBias).Within(0.02));
        for (int i = 0; i < 20; i++)
        {
            t = t.AddSeconds(0.2);
            double next = controller.Update(t, -0.12, 4, 1.0, true);
            Assert.That(Math.Abs(next - applied), Is.LessThanOrEqualTo(0.0400001));
            Assert.That(Math.Abs(next), Is.LessThanOrEqualTo(1));
            applied = next;
        }
        Assert.That(controller.BiasMeters - originalBias, Is.GreaterThan(0.20));
    }

    [Test]
    public void DecoderReadsPaogiPositionAndRejectsBadChecksum()
    {
        string sentence = WithChecksum("PAOGI,123456.00,4807.038,N,01131.000,E,4,12,0.9,100,0,5.5,90.0,2.5,0,0,W1,D1");
        Assert.That(ImplementGpsUdpReceiver.TryDecode(sentence, Epoch, out var fix), Is.True);
        Assert.That(fix, Is.Not.Null);
        Assert.That(fix!.Latitude, Is.EqualTo(48.1173).Within(1e-6));
        Assert.That(fix.Longitude, Is.EqualTo(11.5166667).Within(1e-6));
        Assert.That(fix.FixQuality, Is.EqualTo(4));
        Assert.That(fix.SpeedMetersPerSecond, Is.EqualTo(5.5 * 0.514444).Within(1e-6));
        Assert.That(fix.HeadingDegrees, Is.EqualTo(90));
        Assert.That(fix.HasDualHeading, Is.True);

        char replacement = sentence[^1] == '0' ? '1' : '0';
        Assert.That(ImplementGpsUdpReceiver.TryDecode(sentence[..^1] + replacement, Epoch, out _), Is.False);
    }

    private static string WithChecksum(string body)
    {
        int checksum = 0;
        foreach (char c in body) checksum ^= c;
        return "$" + body + "*" + checksum.ToString("X2", CultureInfo.InvariantCulture);
    }
}
