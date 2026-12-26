// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0
using AgOpenWeb.Models;
using AgOpenWeb.Models.Base;
using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Models.State;
using AgOpenWeb.Services.Pipeline;
using AgOpenWeb.Services.DraftCompensation;
using NUnit.Framework;
using TrackModel = AgOpenWeb.Models.Track.Track;

namespace AgOpenWeb.Services.Tests.DraftCompensation;

public class PredictivePathTests
{
    private static List<Vec3> Arc(int side) => Enumerable.Range(-200,401).Select(i =>
        new Vec3(side*100*(1-Math.Cos(i/400d)),100*Math.Sin(i/400d),side*i/400d)).ToList();

    [TestCase(1,1)]
    [TestCase(1,-1)]
    [TestCase(-1,1)]
    [TestCase(-1,-1)]
    public void TangentUsesPassOrderAndLeavesPathFixed(int side, int direction)
    {
        var path = Arc(side);
        var original = path.ToArray();
        var feed = PredictivePath.Tangent(path,false,200,0,direction,3,9);
        Assert.That(feed,Is.EqualTo(-side*(Math.Sqrt(10000+81)-100)).Within(.002));
        Assert.That(PredictivePath.Tangent(path,false,0,0,1,2,9),Is.Zero);
        Assert.That(path,Is.EqualTo(original));
    }

    private static ConfigurationStore Rig()
    {
        var c = new ConfigurationStore();
        c.Tool.SetToolType("trailing");
        c.Tool.TrailingHitchLength = 6;
        c.Tool.ContinuousDraftEnabled = true;
        c.Tool.CurveCompensation = true;
        return c;
    }

    [TestCase(true, .010, .40)]
    [TestCase(false, .010, .40)]
    [TestCase(true, -.100, 1.25)]
    [TestCase(false, -.100, 1.25)]
    public void StraightCorrectionScalesOnFreshFixOnly(bool live, double error, double scale)
    {
        var c = Rig();
        c.Tool.PassiveAggressiveness = 100;
        var path = new PredictivePath();
        var line = TrackModel.FromABLine("AB", new Vec3(0,-100,0), new Vec3(0,100,0));
        var calibration = new SimulatorConfig.Calibration(1, SimulatorConfig.ResponseSettings.Capture(c), 1, 1, 3, 3);
        var session = new SimulatorConfig.PathSession(new object(), live, calibration, 0, 0, 0, 0, false);
        double Fix(int ms, double sensed)
        {
            Assert.That(path.TryStep(session, c, line, 0, 0, null, 0, 0, 0, 0, 2,
                sensed, DateTime.UnixEpoch.AddMilliseconds(ms), 0, out double target, out double preview), Is.True);
            Assert.That(preview, Is.Zero);
            return target;
        }
        Assert.That(Fix(0, error), Is.Zero);
        double expected = -.1 * .45 * scale * (error - Math.CopySign(.006, error));
        Assert.That(Fix(100, error), Is.EqualTo(expected).Within(1e-10));
        Assert.That(Fix(100, -error), Is.EqualTo(expected).Within(1e-10));
    }

    [Test]
    public void SimulatorCannotArmLiveAndRequiresVirtualSteering()
    {
        var c = Rig();
        var sim = c.Simulator;
        sim.Enabled = true;
        PassiveHost.ApplyDrillCommand(c,true,true,"sim.preview","predict");
        Assert.That(sim.Predictive, Is.Null);
        PassiveHost.ApplyDrillCommand(c,true,false,"sim.preview","predict");
        Assert.That(sim.Predictive?.Live, Is.False);
        sim.Enabled = false;
        sim.SavedCalibration = new(1,SimulatorConfig.ResponseSettings.Capture(c),1,1,3,3);
        PassiveHost.LiveCommand(c,"predict");
        Assert.That(sim.Predictive,Is.Null);
        sim.LiveCalibration = sim.SavedCalibration;
        c.Tool.TrailingHitchLength = 7;
        PassiveHost.LiveCommand(c,"predict");
        Assert.That(sim.Predictive,Is.Null);
    }

    [Test]
    public void VirtualReceiverCanCompareButCannotTransferSelectionToLive()
    {
        var c = Rig();
        c.Simulator.Enabled = true;
        PassiveHost.ApplyDrillCommand(c,true,false,"sim.preview","predict");
        var line = TrackModel.FromABLine("AB",new Vec3(0,-100,0),new Vec3(0,100,0));
        line.NoPassOffset = true;
        var plane = new LocalPlane(new Wgs84(48,11),new SharedFieldProperties());
        var guidance = new GuidanceStep(c,null!,null!,null!,null!);
        var now = DateTime.UtcNow;
        using var service = new PassiveGuidanceService(c,()=>now);
        double Fix(bool sim)
        {
            now = now.AddMilliseconds(100);
            return service.Update(guidance,new Position { Speed=2 },line,plane,0,0,0,2,0,
                new Vec3(.2,0,0),0,true,true,sim,sim,true,true,true,false,false,false,default);
        }
        Assert.That(Fix(true),Is.Zero);
        Assert.That(Fix(true),Is.LessThan(0));
        c.Simulator.Enabled = false;
        Assert.That(Fix(false),Is.Zero);
        Assert.That(service.Active,Is.False);
        Assert.That(c.Simulator.Predictive,Is.Null);
    }

    [TestCase("loss")]
    [TestCase("rtk")]
    [TestCase("reverse")]
    [TestCase("steering")]
    [TestCase("turn")]
    [TestCase("geometry")]
    [TestCase("antenna")]
    [TestCase("rearm")]
    [TestCase("stale")]
    [TestCase("off")]
    [TestCase("curve")]
    public void LiveReceiverSession(string cause)
    {
        var c = Rig();
        c.Simulator.Enabled = false;
        c.Simulator.LiveCalibration = new(1,SimulatorConfig.ResponseSettings.Capture(c),1,1,3,3);
        c.Tool.DraftMaximumOffsetMeters = .1;
        c.Tool.ContinuousDraftEnabled = false;
        PassiveHost.LiveCommand(c,"wheel");
        var arm = c.Tool.CapturePassiveArm();
        Assert.That(c.Simulator.Predictive?.Live,Is.True);
        var track = cause=="curve" ? TrackModel.FromCurve("arc",Arc(1),false)
            : TrackModel.FromABLine("AB",new Vec3(-.2,-100,0),new Vec3(-.2,100,0));
        track.NoPassOffset = true;
        var plane = new LocalPlane(new Wgs84(48.1173,11.516666666666667),new SharedFieldProperties());
        var guidance = new GuidanceStep(c,null!,null!,null!,null!);
        var now = DateTime.UtcNow;
        using var service = new PassiveGuidanceService(c,()=>now);
        double Fix(bool interrupt=false, bool repeat=false, bool manual=false)
        {
            now=now.AddMilliseconds(100);
            if (interrupt && cause=="loss") now=now.AddSeconds(2);
            else if (interrupt && cause=="stale") now=now.AddSeconds(.55);
            else if (!repeat)
            {
                const string body="PAOGI,123456.00,4807.038,N,01131.000,E,4,12,0.9,100,0,5.5,0,0,0,0,W1,D1";
                int checksum=0;
                foreach (char ch in body) checksum^=ch;
                service.Feedback.ProcessDatagram(System.Text.Encoding.ASCII.GetBytes($"${body}*{checksum:X2}"),now);
            }
            return service.Update(guidance,new Position { Speed=2 },track,plane,0,0,0,2,0,
                default,0,true,!(interrupt && cause=="rtk"),false,false,true,true,
                !manual && !(interrupt && cause=="steering"),interrupt && cause=="reverse",interrupt && cause=="turn",false,default);
        }
        Fix();
        var target = Fix();
        Assert.That(target,Is.LessThan(0));
        Assert.That(Fix(repeat:true),Is.EqualTo(target).Within(1e-9));
        for (int i=0;i<40;i++) Assert.That(Math.Abs(Fix()),Is.LessThanOrEqualTo(.1));
        if (cause=="curve")
        {
            Assert.That(service.Diagnostics.Prediction,Is.InRange(-.2,-.01));
            return;
        }
        if (cause=="rearm")
        {
            c.Tool.ContinuousDraftEnabled=false;
            c.Tool.ContinuousDraftEnabled=true;
            Assert.That(Fix(), Is.Zero);
            Assert.That(Fix(), Is.Zero);
            Assert.That(service.Active, Is.True);
            return;
        }
        if (cause=="antenna") c.Tool.ImplementGpsAntennaRight=.1;
        if (cause=="geometry") c.Tool.TrailingHitchLength = 7;
        if (cause=="off") PassiveHost.LiveCommand(c,"off");
        Assert.That(Fix(true),Is.Zero);
        if (cause=="off")
        {
            Assert.That(service.Active,Is.False);
            Assert.That(service.Feedback.HasValidImplementError,Is.True);
            c.Tool.PassiveMaster = false;
            PassiveHost.LiveCommand(c, "wheel");
            Assert.That(c.Tool.ContinuousDraftEnabled, Is.False);
            Assert.That(Fix(manual:true), Is.Zero);
            Assert.That(service.Feedback.HasValidImplementError, Is.True);
            Assert.That(Math.Abs(service.Feedback.ImplementCrossTrackErrorMeters), Is.GreaterThan(.1));
            c.Tool.PassiveMaster = true;
            Assert.That(Fix(), Is.Zero);
            Assert.That(c.Simulator.Predictive, Is.Null);
        }
        else
        {
            Assert.That(service.Change.Disarm,Is.SameAs(arm));
            Assert.That(Fix(),Is.Zero);
            Assert.That(service.Active,Is.False);
        }
    }

    [TestCase(.1,1)]
    [TestCase(.35,-1)]
    [TestCase(1,1)]
    [TestCase(2,-1)]
    public void PathAndFeedbackShareOperatorLimitAndRate(double cap, int side)
    {
        var c = Rig();
        c.Tool.TrailingHitchLength = 12;
        c.Tool.TrailingToolToPivotLength = 0;
        c.Vehicle.HitchLength = 0;
        c.Tool.DraftMaximumOffsetMeters = cap;
        var path = Arc(side);
        var track = TrackModel.FromCurve("bend",path,false);
        var session = new SimulatorConfig.PathSession(new object(),false,null,0,0,0,0,false);
        var controller = new PredictivePath();
        double last = 0, preview = 0;
        for (int i=0;i<240;i++)
        {
            if (i==80) c.Tool.CurveCompensation = false;
            if (i==160) c.Tool.CurveCompensation = true;
            Assert.That(controller.TryStep(session,c,track,0,0,path,200,0,0,0,2,
                (i<160 ? side : -side)*.8,DateTime.UnixEpoch.AddMilliseconds(100*i),
                0,out var target,out preview),Is.True);
            Assert.That(Math.Abs(target),Is.LessThanOrEqualTo(cap));
            Assert.That(Math.Abs(target-last),Is.LessThanOrEqualTo(.020001));
            if (i==79 && cap<=1) Assert.That(target,Is.EqualTo(-side*cap).Within(.00001));
            Assert.That(Math.Abs(preview),Is.LessThanOrEqualTo(Math.Min(1,cap)+1e-8));
            if (i==79) Assert.That(-side*preview,Is.GreaterThan(Math.Min(.6,cap*.99)));
            if (i==159) Assert.That(preview,Is.Zero.Within(1e-8));
            last = target;
        }
    }

    [Test]
    public void StraightFeedbackAndTighterLimitTakeEffectWithoutWindup()
    {
        var c = Rig();
        c.Tool.DraftMaximumOffsetMeters = 1;
        var line = TrackModel.FromABLine("AB",new Vec3(0,-100,0),new Vec3(0,100,0));
        var session = new SimulatorConfig.PathSession(new object(),false,null,0,0,0,0,false);
        var controller = new PredictivePath();
        double Step(int i, double error)
        {
            Assert.That(controller.TryStep(session,c,line,0,0,null,-1,0,0,0,2,error,
                DateTime.UnixEpoch.AddMilliseconds(i*100),.8,out double target,out var preview),Is.True);
            Assert.That(preview, Is.Zero);
            return target;
        }
        Assert.That(Step(0,1),Is.EqualTo(.8));
        Assert.That(Step(1,1),Is.EqualTo(.78).Within(1e-8));
        for (int i=2;i<100;i++) Step(i,1);
        Assert.That(Step(100,1),Is.EqualTo(-1).Within(1e-8));
        c.Tool.DraftMaximumOffsetMeters = .1;
        Assert.That(Step(100,1),Is.EqualTo(-.1).Within(1e-8));
        Assert.That(Step(101,-1),Is.GreaterThan(-.1));
    }

    [TestCase(-1)]
    [TestCase(1)]
    public void FeedbackCanUseRemainingCurveAllowanceAndReverse(int side)
    {
        var c = Rig();
        c.Tool.DraftMaximumOffsetMeters = .9;
        var points = Arc(side);
        var curve = TrackModel.FromCurve("curve", points, false);
        var session = new SimulatorConfig.PathSession(new object(), false, null, 0, 0, 0, 0, false);
        var controller = new PredictivePath();
        double previous = 0;
        for (int i = 0; i <= 300; i++)
        {
            double error = (i < 100 ? side : -side) * 1.2;
            Assert.That(controller.TryStep(session, c, curve, 0, 0, points, 200, 0, 0, 0, 2,
                error, DateTime.UnixEpoch.AddMilliseconds(i*100), 0, out double target, out double path), Is.True);
            Assert.That(Math.Abs(target), Is.LessThanOrEqualTo(.9));
            Assert.That(Math.Abs(target-previous), Is.LessThanOrEqualTo(.020001));
            if (i == 99)
            {
                Assert.That(side*path, Is.LessThan(-.05));
                Assert.That(side*(target-path), Is.LessThan(-.5));
                Assert.That(side*target, Is.EqualTo(-.9).Within(1e-6));
            }
            if (i == 100) Assert.That(side*target, Is.GreaterThan(-.9));
            if (i == 300) Assert.That(side*target, Is.EqualTo(.9).Within(1e-6));
            previous = target;
        }
    }
}
