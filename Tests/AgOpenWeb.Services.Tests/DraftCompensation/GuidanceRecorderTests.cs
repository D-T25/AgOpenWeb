// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0
using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Models.State;
using AgOpenWeb.Models.Pipeline;
using AgOpenWeb.Services.DraftCompensation;
using NUnit.Framework;

namespace AgOpenWeb.Services.Tests.DraftCompensation;

public class GuidanceRecorderTests
{
    [Test, SetCulture("de-DE")]
    public async Task RecordsBothSourcesAndDrainsBeforeSave()
    {
        var folder = Directory.CreateTempSubdirectory();
        try
        {
            var utc = DateTime.UtcNow;
            using var service = new PassiveGuidanceService(new ConfigurationStore(), () => utc);
            var recorder = service.Recorder;
            var result = new GpsCycleResult { Latitude = 49.1, Speed = 2.5,
                Guidance = new GuidanceSnapshot { HasGuidance = true, CrossTrackError = -.06, SteerAngle = 2 } };
            service.RecordCycle(result, 0, false, 0, null, 0);
            Assert.That(folder.GetFiles(), Is.Empty);
            recorder.Start(folder.FullName);
            recorder.Start(folder.FullName);
            Assert.That(service.Diagnostics.Recording, Is.True);
            service.RecordCycle(result, 1, false, Math.PI, 1.8, 0);
            recorder.Offer(new GuidanceRecorder.Sample(utc, 2, result with
                { ImplementGpsErrorValid = true, ImplementCrossTrackError = .125 },
                new ImplementGpsFix(utc, 48.1, 11, 4, 2, 1, 0, true), new(0, .05, .1, 0, 0, 1),
                false, true, "Monitoring", null, 359, 12, 1, 0, 0, 0, 0, 2, 100, .5, true, null, false, null, 0));
            service.RecordCycle(result, 3, true, 0, null, 0);
            recorder.Command("stop");
            service.RecordCycle(result, 4, false, 0, null, 0);
            await recorder.Completion.WaitAsync(TimeSpan.FromSeconds(5));
            Assert.That(service.Diagnostics.RecordingStatus, Does.StartWith("Saved · 3 fixes"));
            var lines = File.ReadAllLines(folder.GetFiles("*.csv").Single().FullName);
            Assert.That(lines, Has.Length.EqualTo(4));
            var names = lines[0].Split(',');
            var rows = lines.Skip(1).Select(line => line.Split(',')).ToArray();
            foreach (var row in rows) Assert.That(row, Has.Length.EqualTo(names.Length));
            string Read(int i, string key) => rows[i][Array.IndexOf(names, key)];
            Assert.That(Read(0,"speed_mps"), Is.EqualTo("2.5"));
            Assert.That(Read(0,"tractor_xte_m"), Is.EqualTo("-0.06"));
            Assert.That(Read(0,"steer_actual_deg"), Is.EqualTo("1.8"));
            Assert.That(Read(0,"implement_xte_m"), Is.Empty);
            Assert.That(Read(1,"implement_xte_m"), Is.EqualTo("0.125"));
            Assert.That(Read(1,"implement_lat"), Is.EqualTo("48.1"));
            Assert.That(Read(1,"hitch_angle_deg"), Is.EqualTo("2"));
            Assert.That(Read(2,"source"), Is.EqualTo("SIM"));
            Assert.That(Read(2,"steer_actual_deg"), Is.Empty);
            recorder.Start(folder.FullName);
            service.Stop();
            await recorder.Completion;
            Assert.That(recorder.Status, Does.StartWith("No GPS samples"));
            Assert.That(folder.GetFiles(), Has.Length.EqualTo(2));
        }
        finally { folder.Delete(true); }
    }

    [Test]
    public async Task WriteFailureEndsCapture()
    {
        var file = Path.GetTempFileName();
        try
        {
            var recorder = new GuidanceRecorder();
            recorder.Start(file);
            await recorder.Completion.WaitAsync(TimeSpan.FromSeconds(5));
            Assert.That(recorder.Recording, Is.False);
            Assert.That(recorder.Status, Does.StartWith("Recording failed"));
        }
        finally { File.Delete(file); }
    }
}
