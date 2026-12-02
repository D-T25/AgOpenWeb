// GNU GPL v3. Independent direction, mirror symmetry and fallback contracts.
using AgOpenWeb.Models.Base;
using AgOpenWeb.Models.Track;
using AgOpenWeb.Services.Passive;
namespace AgOpenWeb.Services.Tests.Passive;
[TestFixture]
public class PassiveCurvePredictorTests
{
    private static TrackGuidanceInput Input()=>new(){
        Track=AgOpenWeb.Models.Track.Track.FromABLine("line",new(0,-1000,0),new(0,1000,0)),
        PivotPosition=new(0,0,0),FixHeading=0,AvgSpeed=7.2,Wheelbase=3,MaxSteerAngle=35,
        GoalPointDistance=4,IsHeadingSameWay=true};
    private static CPassiveGeometry Geometry()=>new(){Trailing=true,Hitch=-1.5,Drawbar=8,WorkingBar=1.5,Width=6};
    [Test]
    public void AlignedStraightHasNoInventedCorrection()
    {
        Assert.That(PassiveCurvePredictor.Correction(Input(),Geometry(),0,-11,0,0,1),Is.EqualTo(0).Within(1e-10));
    }
    [Test]
    public void OppositeWorkingBarErrorsGiveOppositeBoundedCorrections()
    {
        var i=Input();var g=Geometry();
        double right=PassiveCurvePredictor.Correction(i,g,.3,-11,0,0,1);
        double left=PassiveCurvePredictor.Correction(i,g,-.3,-11,0,0,1);
        Assert.Multiple(()=>{Assert.That(right,Is.InRange(-.3,-.0001));Assert.That(left,Is.EqualTo(-right).Within(1e-9));});
    }
    [Test]
    public void RetainedCounterDraftIsAnEquilibriumRatherThanAnErrorToRemove()
    {
        var i=Input();var g=Geometry();double bias=-.3,beta=Math.Asin(bias/(g.Drawbar+g.WorkingBar));
        i.PivotPosition=new(bias,0,0);
        double n=g.Hitch-(g.Drawbar+g.WorkingBar)*Math.Cos(beta);
        Assert.That(PassiveCurvePredictor.Correction(i,g,0,n,beta,bias,1,bias),Is.EqualTo(0).Within(1e-9));
    }
    [Test]
    public void GeometryOutsideTheSingleRearDrawbarModelFallsBack()
    {
        foreach(var g in new[]{new CPassiveGeometry{Width=6},new CPassiveGeometry{Trailing=true,Front=true,Width=6,Drawbar=8},
            new CPassiveGeometry{Trailing=true,TowBetween=true,TankDrawbar=4,Width=6,Drawbar=8}})
            Assert.That(PassiveCurvePredictor.Correction(Input(),g,.3,-11,0,0,1),Is.Zero);
    }
    [Test]
    public void ReverseBadHeadingAndOpenPathEndFallBack()
    {
        var i=Input();i.IsReverse=true;
        Assert.That(PassiveCurvePredictor.Correction(i,Geometry(),.3,-11,0,0,1),Is.Zero);
        i.IsReverse=false;
        Assert.That(PassiveCurvePredictor.Correction(i,Geometry(),.3,-11,double.NaN,0,1),Is.Zero);
        i.Track!.Points.Clear();
        Assert.That(PassiveCurvePredictor.Correction(i,Geometry(),.3,-11,0,0,1),Is.Zero);
        i=Input();
        i.PivotPosition=new(0,1000,0);
        Assert.That(PassiveCurvePredictor.Correction(i,Geometry(),.3,989,0,0,1),Is.Zero);
    }
    [Test]
    public void ZeroCurveResponseDisablesThePredictiveAddition()
    {
        var points=new List<Vec3>{new(0,-100,0),new(0,0,0)};
        for(int j=1;j<=90;j++){double a=j*Math.PI/180;points.Add(new(40*(1-Math.Cos(a)),40*Math.Sin(a),a));}
        points.Add(new(1000,40,Math.PI/2));
        double Run(double response){
            var input=Input();input.Track=AgOpenWeb.Models.Track.Track.FromCurve("entry",points,false);
            input.PivotPosition=new(0,-3,0);input.IsAutoSteerOn=true;
            var now=new DateTime(2026,1,1,0,0,0,DateTimeKind.Utc);
            input.Passive=new(){Now=now,Requested=true,HasLocalPlane=true,ToolEast=0,ToolNorth=-14,
                Trailing=true,Hitch=-1.5,Drawbar=8,WorkingBar=1.5,Width=6,
                Settings=new(){Enabled=true,Continuous=true,UseGeometry=true,CurveResponse=response},
                Fix=new(now,49,-98,4,2,0,double.NaN,double.NaN,now,0)};
            return new PassiveGuidanceService().Apply(input,new(){GoalPoint=new(0,1)}).PredictionOffset;
        }
        Assert.That(Run(0),Is.Zero);
        Assert.That(Math.Abs(Run(50)),Is.GreaterThan(1e-7));
    }

}
