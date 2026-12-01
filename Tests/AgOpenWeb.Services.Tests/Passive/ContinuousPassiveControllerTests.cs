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
