// GNU GPL v3. Interactive simulator disturbance, deliberately simpler than the force-based bench plant.
using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Models.GPS;
namespace AgOpenWeb.Services.Passive;
public sealed class PassiveToolSimulation
{
    public double DraftM { get; set; }
    public double NoiseM { get; set; }=.015;
    public double DeflectionM { get; private set; }
    private readonly Queue<(DateTime Time,double East,double North,double Heading,double Speed)> history=new();
    private Random random=new(7127);
    private DateTime last,nextFix;
    private ImplementGpsFix? fix;
    private double measuredEast,measuredNorth;
    public void Reset()
    {if(last==default&&fix==null&&history.Count==0)return;last=nextFix=default;fix=null;history.Clear();DeflectionM=0;random=new(7127);}
    public (ImplementGpsFix Fix,double East,double North) Update(DateTime now,double barEast,double barNorth,
        double heading,double speed,double length,PassiveGuidanceConfig settings)
    {
        double dt=last==default?0:(now-last).TotalSeconds;
        if(dt<0||dt>2){Reset();dt=0;}last=now;
        double tau=Math.Clamp(Math.Abs(length)/Math.Max(.5,Math.Abs(speed)),1,12);
        if(Math.Abs(speed)>=.5)DeflectionM+=(Math.Clamp(DraftM,-2,2)-DeflectionM)*(1-Math.Exp(-dt/tau));
        // Positive side pull acts right of the tool, never relative to a guidance line.
        barEast+=DeflectionM*Math.Cos(heading);barNorth-=DeflectionM*Math.Sin(heading);
        history.Enqueue((now,barEast,barNorth,heading,speed));
        while(history.Count>1&&history.Peek().Time<now.AddSeconds(-.25))history.Dequeue();
        if(fix==null||now>=nextFix)
        {
            var observation=history.Peek();
            foreach(var sample in history){if(sample.Time>now.AddSeconds(-.15))break;observation=sample;}
            var antenna=ToolGpsSimulator.AntennaPosition(observation.East,observation.North,observation.Heading,settings);
            double Noise()=>Math.Sqrt(-2*Math.Log(Math.Max(1e-12,random.NextDouble())))*Math.Cos(2*Math.PI*random.NextDouble())*Math.Clamp(NoiseM,0,.05);
            measuredEast=antenna.East+Noise();measuredNorth=antenna.North+Noise();
            fix=new(now,0,0,4,Math.Abs(observation.Speed),CToolHeadingResolver.WrapDegrees(observation.Heading*180/Math.PI-settings.HeadingOffset),double.NaN,double.NaN,observation.Time,settings.InvertRoll?-settings.RollZero:settings.RollZero);
            nextFix=now.AddSeconds(.2);
        }
        return(fix,measuredEast,measuredNorth);
    }
}
