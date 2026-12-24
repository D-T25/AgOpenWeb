// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0
using AgOpenWeb.Models.Base;
using AgOpenWeb.Models;
using AgOpenWeb.Models.State;
using AgOpenWeb.Services.Pipeline;
using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Services.DraftCompensation;
using AgOpenWeb.Services.Profile;
using NUnit.Framework;
using TrackModel = AgOpenWeb.Models.Track.Track;

namespace AgOpenWeb.Services.Tests.DraftCompensation;

public class LiveResponseTests
{
    private readonly TrackModel _line = TrackModel.FromABLine("AB", new Vec3(0,-100,0), new Vec3(0,100,0));

    [TestCase(1)]
    [TestCase(-1)]
    public void TwoReturnsRequireSettlingAndPreservePass(int direction)
    {
        var test = new LiveResponse();
        var state = new SimulatorConfig.PreviewSetting(-1,0,"");
        double Step(int tick, double x, double error)
        {
            state = test.Step(state,_line,3,3+direction*(x-.4),0,direction>0 ? 0 : Math.PI,2,0,
                direction*error,tick*.25,out double target,.4);
            return direction*target;
        }
        for (int i=0;i<8;i++) Assert.That(Step(i,0,0),Is.Zero);
        Assert.That(Step(8,0,0),Is.EqualTo(.1));
        Assert.That(Step(9,.04,.01),Is.EqualTo(.1));
        Assert.That(Step(10,.08,.04),Is.EqualTo(.1));
        Assert.That(Step(11,.1,.08),Is.EqualTo(.1));
        for(int i=12;i<16;i++) Assert.That(Step(i,.10,.092),Is.EqualTo(.1));
        Assert.That(Step(16,.10,.092),Is.Zero);
        for(int i=17;i<20;i++) Step(i,0,.05);
        for(int i=20;i<28;i++) Assert.That(Step(i,0,0),Is.Zero);
        Assert.That(Step(28,0,0),Is.EqualTo(-.1));
        Step(29,-.03,0);
        Step(30,-.05,-.02);
        Assert.That(Step(31,-.09,-.07),Is.EqualTo(-.1));
        // Both within the target band but the implement differs by 16 mm from the right run.
        for(int i=32;i<39;i++) Assert.That(Step(i,-.10,-.108),Is.EqualTo(-.1));
        for(int i=39;i<43;i++) Assert.That(Step(i,-.10,-.094),Is.EqualTo(-.1));
        Assert.That(Step(43,-.10,-.094),Is.Zero);
        Step(44,0,-.04);
        for(int i=45;i<=53;i++) Assert.That(Step(i,0,0),Is.Zero);
        Assert.That(state.Seconds,Is.EqualTo(.625));
        Assert.That(state.RightRecovery,Is.EqualTo(1));
        Assert.That(state.LeftRecovery,Is.EqualTo(.5));
        Assert.That(_line.Points[0].Easting,Is.Zero);
    }

    [TestCase("heading")]
    [TestCase("tool motion")]
    [TestCase("tractor motion")]
    [TestCase("repeated fix")]
    [TestCase("separation")]
    public void ReachingTheBandAloneDoesNotTriggerReturn(string reason)
    {
        var test = new LiveResponse();
        var state = Start(6);
        for (int i = 0; i <= 20; i++)
        {
            bool outside = i > 8;
            double swing = i % 2 == 0 ? .006 : -.006;
            double tractor = reason == "tractor motion" ? .1 + swing : reason == "separation" ? .094 : .1;
            double tool = reason == "tool motion" ? .1 + swing : reason == "separation" ? .106 : .1;
            var fix = DateTime.UnixEpoch.AddSeconds(reason == "repeated fix" ? 0 : i * .25);
            state = test.Step(state, _line, 0, outside ? tractor : 0, 0,
                outside && reason == "heading" ? .02 : 0, 2, 0, outside ? tool : 0,
                i * .25, out double target, implementFix: fix);
            Assert.That(state.Seconds, Is.Negative);
            if (i >= 8) Assert.That(target, Is.EqualTo(.1));
        }
    }

    [TestCase(3,2,0,0)]
    [TestCase(2.25,2.5,0,0)]
    [TestCase(2.25,2,1,0)]
    [TestCase(2.25,2,0,-.1)]
    public void GapSpeedPassOrWrongDirectionStops(double time,double speed,double pass,double x)
    {
        var test = new LiveResponse();
        var state = new SimulatorConfig.PreviewSetting(-1,0,"");
        for(int i=0;i<=8;i++) test.Step(state,_line,0,0,0,0,2,0,0,i*.25,out _);
        var next = test.Step(state,_line,pass,x,0,0,speed,0,0,time,out double target);
        Assert.That(next.Seconds,Is.Zero);
        Assert.That(target,Is.Zero);
    }

    [Test]
    public void LiveResultsRequireBothReturnsAndStaySeparate()
    {
        var root = Directory.CreateTempSubdirectory();
        try
        {
            var c = new ConfigurationStore { ActiveVehicleProfileName="A", ActiveToolProfileName="B" };
            var settings = SimulatorConfig.ResponseSettings.Capture(c);
            PassiveCalibrationStore.Save(root.FullName,c,new(1,settings,1,1));
            Assert.That(c.Simulator.LiveReady(c),Is.False);
            PassiveCalibrationStore.Save(root.FullName,c,new(2,settings,1,3,4,5),true);
            Assert.Throws<InvalidDataException>(()=> PassiveCalibrationStore.Save(root.FullName,c,new(1,settings,1,1),true));
            PassiveCalibrationStore.Load(root.FullName,c,null);
            Assert.That(c.Simulator.LiveReady(c),Is.True);
            Assert.That(c.Simulator.LiveCalibration!.LeftRecovery,Is.EqualTo(5));
            Assert.That(c.Simulator.SavedCalibration!.Seconds,Is.EqualTo(1));
            c.ActiveVehicleProfileName = "Other";
            Assert.That(c.Simulator.LiveReady(c),Is.False);
        }
        finally { root.Delete(true); }
    }

    [Test]
    public void CurveTermRampsAndResets()
    {
        var limit = new LiveCurveLimit();
        var arm = new object();
        Assert.That(limit.Apply(arm,_line,0,1,0),Is.Zero);
        Assert.That(limit.Apply(arm,_line,0,1,.1),Is.EqualTo(.01).Within(1e-8));
        for(int i=2;i<40;i++) limit.Apply(arm,_line,0,1,i*.1);
        Assert.That(limit.Apply(arm,_line,0,1,4),Is.EqualTo(.2));
        Assert.That(limit.Apply(new object(),_line,0,1,4.1),Is.Zero);
    }

    [TestCase("curve")]
    [TestCase("cancel")]
    [TestCase("rtk")]
    [TestCase("steering")]
    [TestCase("loss")]
    public void LiveManeuverDropsTargetOnInterruption(string cause)
    {
        var config = new ConfigurationStore();
        config.Simulator.Enabled = false;
        config.Tool.SetToolType("trailing");
        config.Tool.TrailingHitchLength = 6;
        config.Tool.ContinuousDraftEnabled = true;
        _line.NoPassOffset = true;
        var plane = new LocalPlane(new Wgs84(48.1173,11.516666666666667),new SharedFieldProperties());
        var guidance = new GuidanceStep(config,null!,null!,null!,null!);
        var track = _line;
        if (cause=="curve")
        {
            track = TrackModel.FromCurve("arc", Enumerable.Range(-100,201).Select(i =>
                new Vec3(100*(1-Math.Cos(i/100d)),100*Math.Sin(i/100d),i/100d)).ToList(),false);
            track.NoPassOffset = true;
            config.Tool.CurveCompensation = true;
            config.Simulator.LiveCalibration = new(1,SimulatorConfig.ResponseSettings.Capture(config),1,1,2,2);
        }
        else PassiveHost.LiveCommand(config,"measure");
        double start = config.Simulator.LiveTest?.RequestedAt ?? 0;
        double elapsed = 0;
        var now = DateTime.UtcNow;
        using var service = new PassiveGuidanceService(config,()=>now,()=>start+elapsed);
        double Fix(bool interrupt)
        {
            now = now.AddMilliseconds(250);
            if (interrupt && cause=="cancel") PassiveHost.LiveCommand(config,"off");
            if (interrupt && cause=="loss") now = now.AddSeconds(2);
            else
            {
                const string body = "PAOGI,123456.00,4807.038,N,01131.000,E,4,12,0.9,100,0,5.5,0,0,0,0,W1,D1";
                int checksum = 0;
                foreach(char c in body) checksum ^= c;
                service.Feedback.ProcessDatagram(System.Text.Encoding.ASCII.GetBytes($"${body}*{checksum:X2}"),now);
            }
            double target = service.Update(guidance,new Position { Speed=2 },track,plane,0,0,0,2,0,
                default,0,true,!(interrupt && cause=="rtk"),false,false,true,true,
                !(interrupt && cause=="steering"),false,false,false,default);
            if (elapsed < 2) Assert.That(service.Change.Next,Is.Null,$"time {elapsed} active {service.Active} {service.Feedback.LiveFix}");
            elapsed += .25;
            return target;
        }
        if (cause=="curve")
        {
            Fix(false);
            Fix(false);
            Assert.That(service.Diagnostics.Prediction,Is.Zero);
            PassiveHost.LiveCommand(config,"enable"); // Obsolete clients cannot arm steering.
            Assert.That(Fix(false), Is.Zero);
            PassiveHost.LiveCommand(config,"predict");
            Fix(false);
            Fix(false);
            Assert.That(Math.Abs(service.Diagnostics.Prediction),Is.InRange(.00001,.02001));
            PassiveHost.LiveCommand(config,"off");
            Fix(false);
            Assert.That(service.Diagnostics.Prediction,Is.Zero);
            return;
        }
        for (int i=0;i<8;i++) Assert.That(Fix(false),Is.Zero);
        Assert.That(Fix(false),Is.EqualTo(.1),service.Change.Next?.Status);
        Assert.That(Fix(true),Is.Zero);
        Assert.That(Fix(false),Is.Zero);
        if (cause=="loss") Assert.That(service.Active,Is.False);
    }

    private static SimulatorConfig.PreviewSetting Start(double tow) =>
        new(-1, 0, "", new("A", 3, 0, tow, 0, 0, false, 1, 1, 1, 1));

    [TestCase(.7)]
    [TestCase(1.3)]
    [TestCase(2.0)]
    public void LongDrawbarCompletesBothDirectionsAtLowSpeed(double tau)
    {
        var test = new LiveResponse();
        var state = Start(12);
        double tractor = 0, implement = 0;
        for (int i = 0; i < 1000 && state.Seconds < 0; i++)
        {
            state = test.Step(state, _line, 0, tractor, i * .15, 0, 1.5, 0, implement,
                i * .1, out double target);
            Assert.That(Math.Abs(target), Is.LessThanOrEqualTo(.1));
            tractor += (target - tractor) * (1 - Math.Exp(-.1 / tau));
            implement += (tractor - implement) * (1 - Math.Exp(-.15 / 12));
        }
        Assert.That(state.Seconds, Is.EqualTo(tau).Within(.11), state.Status);
        Assert.That(state.LeftRecovery, Is.Positive);
        Assert.That(state.RightRecovery, Is.Positive);
    }

    [TestCase(12, 1.5, true, 10)]
    [TestCase(6, 1.5, false, 13.4)]
    [TestCase(12, 3, false, 13.4)]
    [TestCase(12, 1.5, false, 23.8)]
    [TestCase(18, 1.5, false, 30)]
    public void OutwardDeadlineRequiresProgressAndRemainsBounded(
        double tow, double speed, bool stall, double deadline)
    {
        var test = new LiveResponse();
        var state = Start(tow);
        for (int i = 0; i <= 132; i++)
        {
            double t = i * .25 - 2;
            double tractor = t < 1 ? 0 : .1;
            double progress = Math.Max(0, t) * .005 - Math.Max(0, t - 10) * .0035;
            if (stall) progress = Math.Min(.05, progress * 2);
            state = test.Step(state, _line, 0, tractor, 0, 0, speed, 0, progress,
                i * .25, out double target);
            if (t <= deadline && !(stall && t == deadline))
            {
                Assert.That(state.Seconds, Is.Negative);
                continue;
            }
            Assert.That(state.Seconds, Is.Zero);
            Assert.That(target, Is.Zero);
            Assert.That(state.Status, Does.Contain("outward response timed out"));
            return;
        }
        Assert.Fail("Test did not stop");
    }
}
