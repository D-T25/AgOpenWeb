// GNU GPL v3. Interactive simulator tests; this is a delayed disturbance, not a soil-force plant.
using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Services.Passive;
using AgOpenWeb.Services.Pipeline;
namespace AgOpenWeb.Services.Tests.Passive;
[TestFixture]
public class PassiveToolSimulationTests
{
    private static readonly DateTime Epoch=new(2026,1,1,0,0,0,DateTimeKind.Utc);
    [Test]
    public void PullBuildsGraduallyAndReversesWithoutInstantPositionJump()
    {
        var sim=new PassiveToolSimulation{DraftM=.5,NoiseM=0};var settings=new PassiveGuidanceConfig();
        var first=sim.Update(Epoch,10,20,0,2,8,settings);Assert.That(first.East,Is.EqualTo(10));
        for(int i=1;i<=300;i++)sim.Update(Epoch.AddSeconds(i*.1),10,20,0,2,8,settings);
        Assert.That(sim.DeflectionM,Is.EqualTo(.5).Within(.001));double before=sim.DeflectionM;
        sim.DraftM=-.5;sim.Update(Epoch.AddSeconds(30.1),10,20,0,2,8,settings);
        Assert.That(Math.Abs(sim.DeflectionM-before),Is.LessThan(.03));
        for(int i=302;i<=650;i++)sim.Update(Epoch.AddSeconds(i*.1),10,20,0,2,8,settings);
        Assert.That(sim.DeflectionM,Is.EqualTo(-.5).Within(.001));
        sim.Reset();Assert.That(sim.DeflectionM,Is.Zero);
    }
    [Test]
    public void FixesAreSampledAtFiveHzAndReportDelayedObservationTime()
    {
        var sim=new PassiveToolSimulation{NoiseM=0};var settings=new PassiveGuidanceConfig{AntennaToWorkingPoint=1.5};
        var first=sim.Update(Epoch,0,0,0,2,8,settings);
        var held=sim.Update(Epoch.AddSeconds(.1),0,.2,0,2,8,settings);
        Assert.That(held.Fix.ReceivedUtc,Is.EqualTo(first.Fix.ReceivedUtc));
        var next=sim.Update(Epoch.AddSeconds(.2),0,.4,0,2,8,settings);
        Assert.That(next.Fix.ReceivedUtc,Is.EqualTo(Epoch.AddSeconds(.2)));
        Assert.That(next.Fix.HeadingUtc,Is.LessThan(next.Fix.ReceivedUtc));
        Assert.That(next.North,Is.EqualTo(1.5));
    }
    [Test]
    public void DraftAndNoiseIntentsAreClampedFiniteAndConsumedOnce()
    {
        var intents=new PipelineIntents();intents.RequestPassiveSimulationDraft(50);intents.RequestPassiveSimulationNoise(.2);
        intents.RequestPassiveSimulationDraft(double.NaN);intents.RequestPassiveSimulationNoise(double.PositiveInfinity);
        var batch=intents.Drain();Assert.That(batch.PassiveSimulationDraft,Is.EqualTo(2));Assert.That(batch.PassiveSimulationNoise,Is.EqualTo(.05));
        batch=intents.Drain();Assert.That(batch.PassiveSimulationDraft,Is.Null);Assert.That(batch.PassiveSimulationNoise,Is.Null);
    }
}
