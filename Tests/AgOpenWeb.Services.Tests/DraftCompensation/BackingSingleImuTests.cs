// SPDX-License-Identifier: Apache-2.0
using System.Text;
using AgOpenWeb.Models;
using AgOpenWeb.Models.Base;
using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Services.DraftCompensation;
using AgOpenWeb.Services.Gps;
using NUnit.Framework;
using TrackModel = AgOpenWeb.Models.Track.Track;

namespace AgOpenWeb.Services.Tests.DraftCompensation;

public sealed class BackingSingleImuTests
{
    private static byte[] Sentence(string body)
    {
        int check = 0;
        foreach (char c in body) check ^= c;
        return Encoding.ASCII.GetBytes("$" + body + $"*{check:X2}");
    }

    private static GpsData Tractor(ConfigurationStore c, int imuTenths)
    {
        var state = new VehicleState();
        bool parsed = NmeaParserServiceFast.TryParseIntoState(
            Sentence($"PANDA,123456.00,4807.038,N,01131.000,E,4,12,0.9,100,0,2.0,{imuTenths},0,0,0"),
            ref state, c, out _);
        Assert.That(parsed, Is.True);
        return new() { FixQuality=4, IsValid=true, HasDualHeading=state.HasDualHeading,
            ImuValid=state.ImuValid, ImuHeading=state.ImuHeading };
    }

    [Test]
    public void PandaTractorAlignsForwardThenBacksWithPaogiImplement()
    {
        var cfg = new ConfigurationStore();
        cfg.Connections.IsDualGps = false;
        var heading = new GpsHeadingFusionService(cfg);
        var tractor = Tractor(cfg, 215); // raw IMU north bias +21.5 degrees
        var now = new DateTime(2026,1,1,0,0,0,DateTimeKind.Utc);
        Assert.That(BackingObservationBuilder.TractorInput(tractor,cfg.Connections,heading,false).Status,
            Is.EqualTo("tractor-initialize"));
        for (int i=0;i<=9;i++) heading.FuseHeading(0, tractor.ImuHeading, true, .8, 0, i*.1, false);
        Assert.That(BackingObservationBuilder.TractorInput(tractor,cfg.Connections,heading,false),
            Is.EqualTo(("ready","single-imu")));

        var plane = new LocalPlane(new Wgs84(48.1173, 11.516666666666667), new SharedFieldProperties());
        var track = TrackModel.FromABLine("AB", new Vec3(0,-100,0),new Vec3(0,100,0));
        var tool = new ToolConfig { IsToolTrailing=true, TrailingHitchLength=6 };
        var vehicle = new VehicleConfig { Wheelbase=3, HitchLength=.65 };
        var receiver = new ImplementGpsUdpReceiver();
        var probe = new BackingMotionProbe();
        double Dm(double v)=>Math.Floor(v)*100+(v%1)*60;
        Models.State.BackingObservation Tick(int i,double north,double speed)
        {
            var ts=now.AddMilliseconds(100*i);
            double angle=heading.FuseHeading(0,tractor.ImuHeading,true,speed,0,north,false);
            var toolPoint=plane.ConvertGeoCoordToWgs84(new GeoCoord(north-6.65,0));
            var body=FormattableString.Invariant($"PAOGI,123456.00,{Dm(toolPoint.Latitude):0000.00000000},N,{Dm(toolPoint.Longitude):00000.00000000},E,4,12,0.9,100,0,1.5,0,0,0,0");
            receiver.ProcessDatagram(Sentence(body),ts);
            Assert.That(receiver.LatestFix?.HasDualHeading,Is.True);
            var b=BackingObservationBuilder.Create(1,ts,ts,track,plane,true,0,0,
                0,north,angle,speed,heading.IsReverse,false,true,receiver.LatestFix,vehicle,tool,0,0);
            Assert.That(b.Status,Is.EqualTo("ready"));
            Assert.That(b.TractorHeading,Is.EqualTo(0).Within(1e-8));
            return probe.Apply(b,0,north);
        }
        Assert.That(Tick(0,.9,0).MotionPending,Is.False);
        Assert.That(Tick(1,.85,.5).MotionPending,Is.True,"hold the marker before motion is proven");
        var reverse = Tick(3,.70,.5);
        Assert.That(reverse.Reverse,Is.True);
        Assert.That(reverse.MotionPending,Is.False);
        Assert.That(Tick(4,.70,0).Reverse,Is.False);
        Assert.That(Tick(5,.75,.5).MotionPending,Is.True);
        var forward=Tick(8,.90,.5);
        Assert.That(forward.Reverse,Is.False);
        Assert.That(forward.MotionPending,Is.False);
        Assert.That(BackingObservationBuilder.TractorInput(Tractor(cfg,65535),cfg.Connections,heading,false).Status,
            Is.EqualTo("tractor-heading"));
        heading.ResetDirection();
        heading.FuseHeading(0, tractor.ImuHeading, true, 0, 0, .9, false);
        Assert.That(BackingObservationBuilder.TractorInput(tractor,cfg.Connections,heading,false).Status,
            Is.EqualTo("tractor-initialize"));
    }

    [Test]
    public void GpsOnlyStartupDoesNotPretendTheLaterImuWasAnchored()
    {
        var cfg=new ConfigurationStore();
        cfg.Connections.IsDualGps=false;
        var heading=new GpsHeadingFusionService(cfg);
        for(int i=0;i<=10;i++) heading.FuseHeading(0,0,false,1,0,i*.1,false);
        heading.FuseHeading(0,25,true,0,0,1,false);
        Assert.That(BackingObservationBuilder.TractorInput(Tractor(cfg,250),cfg.Connections,heading,false).Status,
            Is.EqualTo("tractor-initialize"));
        cfg.Connections.IsDualGps=true;
        var dual=new GpsData { FixQuality=4, IsValid=true, HasDualHeading=true };
        Assert.That(BackingObservationBuilder.TractorInput(dual,cfg.Connections,heading,false),
            Is.EqualTo(("ready","dual")));
        dual.FixQuality=5;
        Assert.That(BackingObservationBuilder.TractorInput(dual,cfg.Connections,heading,false).Status,
            Is.EqualTo("tractor-rtk"));
    }
}
