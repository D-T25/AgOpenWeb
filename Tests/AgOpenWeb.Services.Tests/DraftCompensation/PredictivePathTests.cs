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
        var arm = c.Tool.CapturePassiveArm();
        PassiveHost.LiveCommand(c,"predict");
        Assert.That(c.Simulator.Predictive?.Live,Is.True);
        var track = cause=="curve" ? TrackModel.FromCurve("arc",Arc(1),false)
            : TrackModel.FromABLine("AB",new Vec3(-.2,-100,0),new Vec3(-.2,100,0));
        track.NoPassOffset = true;
        var plane = new LocalPlane(new Wgs84(48.1173,11.516666666666667),new SharedFieldProperties());
        var guidance = new GuidanceStep(c,null!,null!,null!,null!);
        var now = DateTime.UtcNow;
        using var service = new PassiveGuidanceService(c,()=>now);
        double Fix(bool interrupt=false, bool repeat=false)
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
                !(interrupt && cause=="steering"),interrupt && cause=="reverse",interrupt && cause=="turn",false,default);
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
        if (cause=="off") Assert.That(service.Active,Is.True);
        else
        {
            Assert.That(service.Change.Disarm,Is.SameAs(arm));
            Assert.That(Fix(),Is.Zero);
            Assert.That(service.Active,Is.False);
        }
    }
}
