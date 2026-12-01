// GNU GPL v3. Contracts for the experimental controller's retained bias and anti-windup.
using AgOpenWeb.Services.Passive;
namespace AgOpenWeb.Services.Tests.Passive;
[TestFixture]
public class ContinuousPassiveControllerTests
{
    private static readonly DateTime Epoch=new(2026,1,1,0,0,0,DateTimeKind.Utc);
    [Test]
    public void ZeroErrorRetainsLearnedDraftBias()
    {
        var c=new ContinuousPassiveController();double output=0;
        for(int i=0;i<200;i++)output=c.Update(Epoch.AddSeconds(i*.1),.1,4,100,100,0,1);
        Assert.That(c.Bias,Is.LessThan(-.1));
        for(int i=200;i<800;i++)output=c.Update(Epoch.AddSeconds(i*.1),0,4,100,100,0,1);
        Assert.Multiple(()=>{Assert.That(c.Bias,Is.LessThan(-.1));Assert.That(output,Is.EqualTo(c.Bias).Within(.0001));});
    }
    [Test]
    public void SaturationDoesNotAccumulateBiasBehindCurveLimit()
    {
        var c=new ContinuousPassiveController();double output=0;
        for(int i=0;i<1000;i++)output=c.Update(Epoch.AddSeconds(i*.1),10,4,100,100,1,1);
        Assert.Multiple(()=>{Assert.That(c.Bias,Is.Zero);Assert.That(output+1,Is.InRange(-1,1));});
        for(int i=1000;i<1500;i++)output=c.Update(Epoch.AddSeconds(i*.1),0,4,100,100,0,1);
        // Zero error intentionally retains any bias learned during filter recovery.
        // Disengagement/reset must remove it before a new acquisition.
        c.Reset();
        Assert.That(c.Update(Epoch.AddSeconds(151),0,4,100,100,0,1),Is.Zero);
    }
    [Test]
    public void QuietBandRejectsSmallNoiseButRetainsCounterDraftBias()
    {
        var c=new ContinuousPassiveController();
        for(int i=0;i<200;i++)c.Update(Epoch.AddSeconds(i*.1),.1,4,100,100,0,1);
        for(int i=200;i<700;i++)c.Update(Epoch.AddSeconds(i*.1),0,4,100,100,0,1);
        Assert.That(c.QuietTracking,Is.True);double bias=c.Bias;
        for(int i=700;i<900;i++){
            double output=c.Update(Epoch.AddSeconds(i*.1),i%2==0?.006:-.006,4,100,100,0,1);
            Assert.That(c.QuietTracking,Is.True);Assert.That(output,Is.EqualTo(bias).Within(1e-9));
        }
        Assert.That(c.Bias,Is.LessThan(-.1));
        for(int i=900;i<940;i++)c.Update(Epoch.AddSeconds(i*.1),.08,4,100,100,0,1);
        Assert.That(c.QuietTracking,Is.False);
    }
    [Test]
    public void PersistentReversalUnwindsWrongWayBiasFaster()
    {
        var c=new ContinuousPassiveController();
        for(int i=0;i<200;i++)c.Update(Epoch.AddSeconds(i*.1),.1,4,100,100,0,1);
        double oldBias=c.Bias,maxMultiplier=1;
        for(int i=200;i<280;i++){
            c.Update(Epoch.AddSeconds(i*.1),-.08,4,100,100,0,1);
            maxMultiplier=Math.Max(maxMultiplier,c.IntegralMultiplier);
        }
        Assert.That(maxMultiplier,Is.GreaterThan(1));Assert.That(c.Bias,Is.GreaterThan(oldBias+.05));
    }
    [Test]
    public void AcquisitionCorrectionFadesWithoutDeletingDraftMemory()
    {
        var c=new ContinuousPassiveController();c.Update(Epoch,.6,4,100,100,0,1);
        Assert.That(c.AcquisitionOffset,Is.LessThan(-.1));
        for(int i=1;i<600;i++)c.Update(Epoch.AddSeconds(i*.1),Math.Max(0,.6-i*.003),4,100,100,0,1);
        Assert.That(c.AcquisitionOffset,Is.Zero);Assert.That(c.Bias,Is.LessThan(0));
        c.Reset();Assert.That(c.AcquisitionOffset,Is.Zero);Assert.That(c.IntegralMultiplier,Is.EqualTo(1));Assert.That(c.QuietTracking,Is.False);
    }
    [Test]
    public void GapAndInvalidInputDiscardStaleDraftBias()
    {
        var c=new ContinuousPassiveController();
        for(int i=0;i<200;i++)c.Update(Epoch.AddSeconds(i*.1),.1,4,100,100,0,1);
        c.Update(Epoch.AddSeconds(30),0,4,100,100,0,1);
        Assert.That(c.Bias,Is.Zero);
        for(int i=301;i<500;i++)c.Update(Epoch.AddSeconds(i*.1),.1,4,100,100,0,1);
        Assert.That(c.Update(Epoch.AddSeconds(50),double.NaN,4,100,100,0,1),Is.Zero);
        Assert.That(c.Bias,Is.Zero);
    }
}
