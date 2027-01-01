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

public class CombinedPathTests
{
    [Test]
    public void FitNeedsBothDirectionsAndDoesNotChangeDrawbar()
    {
        var c = new ConfigurationStore();
        c.Tool.TrailingHitchLength = 4.15;
        var controller = new CombinedPath();
        controller.Context(c,false);
        var fit = controller.Fit;
        for (int i=0;i<60;i++) fit.Add(.2,5,0,0,0,2.55,1.7,4.15);
        Assert.That(fit.HasSlope,Is.False);
        for (int i=0;i<60;i++) fit.Add(.2,-5,-.1,0,0,2.55,1.7,4.15);
        Assert.That(fit.Slope,Is.EqualTo(.01).Within(1e-8));
        Assert.That(fit.Level,Is.EqualTo(-.05).Within(1e-8));
        foreach (int side in new[]{1,-1})
        {
            double k=side*.02;
            double slip=CurvePreview.Geometry(k,3.19,1.7,2.55-3.19);
            for(int i=0;i<60;i++) fit.Add(.2,0,-.05-slip,k,-3*k,2.55,1.7,4.15);
            if(side==1) Assert.That(fit.Pivot,Is.Zero);
        }
        Assert.That(fit.Pivot,Is.EqualTo(3.19).Within(.01));
        Assert.That(fit.Tracking,Is.EqualTo(-3).Within(1e-8));
        Assert.That(c.Tool.TrailingHitchLength,Is.EqualTo(4.15));
        controller.Context(c,true);
        Assert.That(controller.Fit.Pivot,Is.Zero);
        Assert.That(controller.Fit.HasSlope,Is.False);
    }

    [TestCase(true)]
    [TestCase(false)]
    public void FreshFixOnlyAndGuardedLearning(bool live)
    {
        var c = new ConfigurationStore();
        c.Tool.SetToolType("trailing");
        c.Tool.TrailingHitchLength=6;
        c.Tool.DraftMaximumOffsetMeters=.12;
        var path = new CombinedPath();
        var track = TrackModel.FromABLine("AB",new Vec3(0,-100,0),new Vec3(0,100,0));
        var session = new SimulatorConfig.PathSession(new object(),live,null,0,0,0,0,false);
        double Step(int ms,bool learn,double e)
        {
            Assert.That(path.Step(session,learn,c,track,0,0,null,0,0,0,0,2,e,
                DateTime.UnixEpoch.AddMilliseconds(ms),0,5,out double target,out _),Is.True);
            return target;
        }
        for(int i=0;i<200;i++) Assert.That(Step(i*100,true,.05),Is.Zero);
        Assert.That(path.Fit.Level,Is.EqualTo(.05).Within(1e-7));
        path.Reset();
        Assert.That(Step(0,false,.12),Is.Zero);
        double x=Step(100,false,.12);
        Assert.That(x,Is.LessThan(0));
        Assert.That(Step(100,false,-.3),Is.EqualTo(x));
        for(int i=2;i<250;i++)
        {
            double next=Step(i*100,false,.12);
            Assert.That(Math.Abs(next-x),Is.LessThanOrEqualTo(path.Rate*.1+1e-9));
            Assert.That(Math.Abs(next),Is.LessThanOrEqualTo(.12000001));
            x=next;
        }
        Assert.That(path.OffsetLimited,Is.True);
        path.Reset();
        Assert.That(path.OffsetLimited,Is.False);
    }

    [Test]
    public void LiveFitLearnsOnlyWhileMonitoringThenFreezesAndDisarmsOnLoss()
    {
        var c = new ConfigurationStore();
        c.Tool.SetToolType("trailing");
        c.Tool.TrailingHitchLength = 6;
        c.Simulator.Enabled = false;
        c.Simulator.LiveCalibration = new(1,SimulatorConfig.ResponseSettings.Capture(c),1,1,3,3);
        var plane = new LocalPlane(new Wgs84(48.1173,11.516666666666667),new SharedFieldProperties());
        var track = TrackModel.FromABLine("AB",new Vec3(0,-100,0),new Vec3(0,100,0));
        track.NoPassOffset = true;
        var guidance = new GuidanceStep(c,null!,null!,null!,null!);
        var now = DateTime.UtcNow;
        using var service = new PassiveGuidanceService(c,()=>now);
        double Fix(bool fresh=true)
        {
            now=now.AddMilliseconds(fresh?100:600);
            if (fresh)
            {
                const string body="PAOGI,123456.00,4807.038,N,01131.000,E,4,12,0.9,100,0,5.5,0,0,0,0,W1,D1";
                int checksum=0;
                foreach(char ch in body) checksum^=ch;
                service.Feedback.ProcessDatagram(System.Text.Encoding.ASCII.GetBytes($"${body}*{checksum:X2}"),now);
            }
            return service.Update(guidance,new Position { Speed=2 },track,plane,0,0,-.05,2,0,
                default,0,true,true,false,false,true,true,true,false,false,false,default);
        }
        PassiveHost.FitCommand(c,"learnFit");
        for(int i=0;i<200;i++) Assert.That(Fix(),Is.Zero);
        Assert.That(service.Diagnostics.HasLevel,Is.True);
        Assert.That(service.Diagnostics.Level,Is.EqualTo(.05).Within(.002));
        PassiveHost.LiveCommand(c,"wheel");
        Assert.That(Fix(),Is.Zero);
        Assert.That(Fix(),Is.Negative);
        Assert.That(service.Diagnostics.Learn,Is.False);
        Assert.That(service.Diagnostics.Baseline,Is.False);
        Assert.That(Fix(false),Is.Zero);
        Assert.That(service.Active,Is.False);
    }
}
