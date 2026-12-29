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
    [Test]
    public void RateTracksTransitResponseAndConvergence()
    {
        Assert.That(ImplementForecast.Rate(2.59, 8 / 1.5, 0, 0), Is.EqualTo(.142875).Within(1e-6));
        Assert.That(ImplementForecast.Rate(3.58, 3, .05, -.03), Is.EqualTo(.762 / 3.58).Within(1e-6));
        Assert.That(ImplementForecast.Rate(3.58, 3, -.05, -.03), Is.EqualTo(.35));
        Assert.That(ImplementForecast.Rate(2.59, 6.096 / 2.01168, 0, 0), Is.EqualTo(.25146).Within(1e-6));
    }

    [TestCase(1)]
    [TestCase(-1)]
    public void WarningNeedsPersistentDemandAndClears(int side)
    {
        var warning = new OffsetWarning();
        bool Tick(double demand) => warning.Update(side * .762, side * demand, .762, .125);
        for (int i = 0; i < 7; i++) Assert.That(Tick(.9), Is.False);
        Assert.That(Tick(.765), Is.False);
        for (int i = 0; i < 7; i++) Assert.That(Tick(.9), Is.False);
        Assert.That(Tick(.9), Is.True);
        for (int i = 0; i < 3; i++) Assert.That(Tick(.7), Is.True);
        Assert.That(Tick(.7), Is.False);
    }

    [TestCase(1)]
    [TestCase(-1)]
    public void BendCorrectionRequiresPersistentShortfallAndResetsAtExit(int side)
    {
        var bend = new BendCorrection();
        double Tick(double rate = 0, double deficit = .12, bool room = true) =>
            side * bend.Update(side * .4, -side * .08, side * rate, side * deficit, 3.58, 5.2, .1, room);

        // An implement error alone, brief entry lag or adequate closing
        // speed must not add to the correction already in progress.
        for (int i = 0; i < 60; i++) Assert.That(Tick(deficit: 0), Is.Zero);
        for (int i = 0; i < 35; i++) Assert.That(Tick(), Is.Zero);
        for (int i = 0; i < 50; i++) Assert.That(Tick(rate: .02), Is.Zero);
        for (int i = 0; i < 50; i++) Assert.That(Tick(room: false), Is.Zero);

        double first = Tick();
        Assert.That(first, Is.Positive.And.LessThanOrEqualTo(.0025001));
        Assert.That(Tick(rate: .02), Is.LessThanOrEqualTo(first));
        for (int i = 0; i < 100; i++) Tick();
        Assert.That(Tick(), Is.EqualTo(.075).Within(1e-8));
        Assert.That(Math.Abs(bend.Update(side * .1, -side * .08, 0, side * .12, 3.58, 5.2, .1, true)),
            Is.LessThanOrEqualTo(.022001));
        Assert.That(bend.Update(-side * .4, side * .08, 0, -side * .12, 3.58, 5.2, .1, true), Is.Zero);
        for (int i = 0; i < 60; i++) Tick();
        Assert.That(Tick(), Is.Positive);
        Assert.That(bend.Update(0, -side * .08, 0, side * .12, 3.58, 5.2, .1, true), Is.Zero);
        Assert.That(Tick(), Is.Zero);
    }

    // Approximate the recorded 33 ms simulator run with a moving hitch and
    // a working point behind the axle. The log does not contain the nominal
    // track or steering lookahead, so use synthetic bends and pure pursuit.
    [TestCase(false)]
    [TestCase(true)]
    public void SlowTractorSettlesWithoutRepeatedOvershoot(bool bends)
        => DriveSlowTractor(bends, 0, false, 2.5902754);

    [TestCase(.16, true)]
    [TestCase(-.16, true)]
    [TestCase(.16, false)]
    [TestCase(-.16, false)]
    public void CurveExitRetainsOnlyContinuingSideDraft(double drift, bool persists)
        => DriveSlowTractor(true, drift, persists, 3.5816279);

    private static void DriveSlowTractor(bool bends, double drift, bool persists, double response)
    {
        const double dt = .033, speed = 7.5 / 3.6, inch = .0254;
        const double hitch = 1.8, tow = 6.096, behind = .914, limit = .762;
        var c = Rig();
        c.Vehicle.HitchLength = hitch;
        c.Tool.TrailingHitchLength = tow;
        c.Tool.TrailingToolToPivotLength = behind;
        c.Tool.DraftMaximumOffsetMeters = limit;
        c.Tool.PassiveAggressiveness = 100;
        var calibration = new SimulatorConfig.Calibration(response, SimulatorConfig.ResponseSettings.Capture(c));
        var session = new SimulatorConfig.PathSession(new object(), false, calibration, 0, 0, 0, 0, false);
        var controller = new PredictivePath();
        var path = new List<Vec3>();
        double east = 0, north = -30, angle = 0;
        for (int j = 0; j < 1250; j++)
        {
            path.Add(new Vec3(east, north, angle));
            double curvature = !bends ? 0 : j is >= 250 and < 445 ? 1d/40 : j is >= 510 and < 760 ? -1d/51 : 0;
            angle += .1 * curvature;
            east += .2 * Math.Sin(angle);
            north += .2 * Math.Cos(angle);
            angle += .1 * curvature;
        }
        var track = TrackModel.FromCurve("Slow tractor", path.ToList(), false);
        // Starting pose relative to the pass, with the initial offset already applied.
        double x = bends ? 0 : -.516, y = 0, heading = bends ? 0 : .40548;
        double implement = bends ? 0 : .4808, target = bends ? 0 : limit;
        double axleE = x - hitch * Math.Sin(heading) - tow * Math.Sin(implement);
        double axleN = y - hitch * Math.Cos(heading) - tow * Math.Cos(implement);
        double peak = 0, lastOutside = 0;
        int side = 0, crossings = 0;
        bool acquired = bends;
        for (int i = 0; i < (bends ? 2700 : 1250); i++)
        {
            double hx = x - hitch * Math.Sin(heading), hy = y - hitch * Math.Cos(heading);
            if (i * dt > 2 && (persists || i * dt < 55))
            {
                double slip = drift * dt * speed / tow;
                axleE += slip * Math.Cos(heading);
                axleN -= slip * Math.Sin(heading);
            }
            implement = Math.Atan2(hx - axleE, hy - axleN);
            axleE = hx - tow * Math.Sin(implement);
            axleN = hy - tow * Math.Cos(implement);
            double workE = axleE - behind * Math.Sin(implement), workN = axleN - behind * Math.Cos(implement);
            Assert.That(PassiveCurvePass.TryError(path, false, x, y, workE, workN, 9, out double error,
                out int segment), Is.True);
            double previous = target;
            Assert.That(controller.TryStep(session, c, track, 0, 0, path, segment, x, y, heading, speed,
                error, DateTime.UnixEpoch.AddMilliseconds(i * 33), previous, out target, out _,
                new Vec3(workE, workN, implement)), Is.True);
            Assert.That(controller.CurrentRate, Is.InRange(.0, .35));
            Assert.That(Math.Abs(target - previous), Is.LessThanOrEqualTo(controller.CurrentRate * dt + 1e-9));
            Assert.That(Math.Abs(target), Is.LessThanOrEqualTo(limit));
            acquired |= Math.Abs(error) <= inch;
            if (Math.Abs(error) > inch) lastOutside = i * dt;
            if (acquired)
            {
                peak = Math.Max(peak, Math.Abs(error));
                if (Math.Abs(error) > inch)
                {
                    if (side != 0 && side != Math.Sign(error)) crossings++;
                    side = Math.Sign(error);
                }
            }

            // Pursue the shifted pass 26 samples (5.2 m) ahead.
            var goal = path[segment + 26];
            double right = (goal.Easting - x) * Math.Cos(heading) - (goal.Northing - y) * Math.Sin(heading)
                + target * Math.Cos(goal.Heading - heading);
            x += speed * dt * Math.Sin(heading);
            y += speed * dt * Math.Cos(heading);
            heading += dt * speed * 2 * right / (5.2 * 5.2);
        }
        TestContext.WriteLine($"Peak {peak/inch:F2} in, crossings {crossings}, last outside {lastOutside:F1} s");
        Assert.That(acquired, Is.True);
        if (drift != 0)
        {
            // Once straight, the target must keep opposing a continuing
            // load and release a load that ended on the second bend.
            double expected = persists ? -drift * (tow + behind) / tow : 0;
            Assert.That(target, Is.EqualTo(expected).Within(.5 * inch));
            Assert.That(lastOutside, Is.LessThan(80));
            return;
        }
        Assert.That(peak, Is.LessThan(3 * inch));
        Assert.That(crossings, Is.LessThanOrEqualTo(bends ? 3 : 1));
        Assert.That(lastOutside, Is.LessThan(bends ? 75 : 20));
    }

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
