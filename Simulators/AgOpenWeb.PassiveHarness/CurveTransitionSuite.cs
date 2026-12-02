// GNU GPL v3. Spatial entry/exit measurements using the independent draft plant.
using System.Globalization;
using System.Text.Json;
namespace AgOpenWeb.PassiveHarness;
public static class CurveTransitionSuite
{
    public static int Run(string[] args)
    {
        string Arg(string key,string fallback){int i=Array.IndexOf(args,key);return i>=0&&i+1<args.Length?args[i+1]:fallback;}
        string output=Arg("--output","curve-transitions");
        int seeds=int.Parse(Arg("--seeds","3"),CultureInfo.InvariantCulture);
        double dt=double.Parse(Arg("--step",".01"),CultureInfo.InvariantCulture);
        if(seeds<1||seeds>10||dt!=.01&&dt!=.005)throw new ArgumentException("Use 1–10 seeds and .01/.005 step.");
        double response=double.Parse(Arg("--curve-response","100"),CultureInfo.InvariantCulture);
        if(!double.IsFinite(response)||response<0||response>300)throw new ArgumentException("Curve response must be 0–300.");
        Directory.CreateDirectory(output);var runs=new List<object>();int failed=0;
        foreach(double radius in new[]{-80d,-40,40,80})foreach(double speed in new[]{3.6,10.8})foreach(double drawbar in new[]{8d,12})foreach(bool draft in new[]{false,true})
        {
            string name=FormattableString.Invariant($"R={radius} speed={speed} drawbar={drawbar} draft={draft}");
            for(int seed=1;seed<=seeds;seed++)
            {
                var rng=new Random(seed*7919);
                var p=new DraftPlantParameters(SlopeDegrees:0,DrawbarM:drawbar,Asymmetry:draft?.02:0,
                    MassKg:2500*(.9+.2*rng.NextDouble()),CorneringStiffnessNPerRad:24000*(.8+.4*rng.NextDouble()));
                var c=new DraftCase(name,"entry",radius,Plant:p,Sensors:new(),SpeedKph:speed,Continuous:true,
                    Controller:new(){UseGeometry=true,StraightLimit=1,CurveLimit=1,CurveResponse=response});
                double arc=Math.Abs(radius)*Math.PI/2,duration=(40+arc+90)/(speed/3.6);
                var run=DraftSuite.Drive(c,seed,true,duration,dt);
                var points=DraftSuite.ReferencePath(c);var distances=new double[points.Count];
                for(int i=1;i<points.Count;i++)distances[i]=distances[i-1]+Math.Sqrt(Math.Pow(points[i].Easting-points[i-1].Easting,2)+Math.Pow(points[i].Northing-points[i-1].Northing,2));
                (double Station,double Error) Project(double e,double n){double best=double.PositiveInfinity,station=0,signed=0;for(int i=1;i<points.Count;i++){
                    double de=points[i].Easting-points[i-1].Easting,dn=points[i].Northing-points[i-1].Northing,len=de*de+dn*dn;
                    if(len<1e-12)continue;double u=Math.Clamp(((e-points[i-1].Easting)*de+(n-points[i-1].Northing)*dn)/len,0,1);
                    double error=Math.Pow(e-points[i-1].Easting-u*de,2)+Math.Pow(n-points[i-1].Northing-u*dn,2);
                    if(error<best){best=error;station=distances[i-1]+u*Math.Sqrt(len)-1000;
                        signed=((e-points[i-1].Easting)*dn-(n-points[i-1].Northing)*de)/Math.Sqrt(len);}}
                    return(station,signed);}
                var samples=run.Samples.Select(s=>(sample:s,station:Project(s.ToolE,s.ToolN).Station,tractor:Project(s.E,s.N).Error)).ToArray();
                object Phase(string phase,Func<double,bool> select){var a=samples.Where(s=>select(s.station)).ToArray();
                    return new{Phase=phase,Count=a.Length,RmsM=a.Length>0?Math.Sqrt(a.Average(s=>s.sample.Error*s.sample.Error)):999,
                        PeakM=a.Length>0?a.Max(s=>Math.Abs(s.sample.Error)):999,BiasM=a.Length>0?a.Average(s=>s.sample.Error):999,
                        TractorReferenceRmsM=a.Length>0?Math.Sqrt(a.Average(s=>s.tractor*s.tractor)):999,
                        CapPercent=a.Length>0?100d*a.Count(s=>Math.Abs(s.sample.Offset)>=.99)/a.Length:0};}
                var phases=new[]{Phase("entry",s=>s>=-10&&s<25),Phase("arc",s=>s>=25&&s<arc-15),
                    Phase("exit",s=>s>=arc-15&&s<arc+30),Phase("settled",s=>s>=arc+30&&s<arc+65)};
                if(!run.Safe)failed++;
                runs.Add(new{Name=name,Seed=seed,Setup=c,run.Safe,run.Problem,Phases=phases,
                    Trace=seed==1?samples.Where((s,i)=>i%2==0).Select(s=>new[]{s.sample.T,s.station,s.sample.Error,s.sample.Offset,s.sample.Steer,s.tractor}).ToArray():null});
            }
            Console.WriteLine("TRANSITION "+name);
        }
        File.WriteAllText(Path.Combine(output,"transitions.json"),JsonSerializer.Serialize(new{Algorithm=AgOpenWeb.Services.Passive.ContinuousPassiveController.Algorithm,PredictionAlgorithm=AgOpenWeb.Services.Passive.PassiveCurvePredictor.Algorithm,Seeds=seeds,Step=dt,CurveResponse=response,Failed=failed,TraceColumns=new[]{"time_s","tool_station_m","tool_error_m","tractor_offset_m","steer_deg","tractor_reference_error_m"},Runs=runs},DraftSuite.Json));
        Console.WriteLine(FormattableString.Invariant($"{runs.Count} trajectories; {failed} model-domain failures. Accuracy is reported separately."));
        return failed==0?0:1;
    }
}
