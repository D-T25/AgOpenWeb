// GNU GPL v3. Matched comparison of the unchanged legacy controller and experimental continuous PI-D.
using System.Globalization;
using System.Text.Json;
using AgOpenWeb.Models.Configuration;
namespace AgOpenWeb.PassiveHarness;
public static class ContinuousComparisonSuite
{
    public record Metrics(string Scenario,string Mode,int Seed,DraftCase Setup,bool Safe,string Problem,double RmsM,
        double LateRmsM,double BiasM,double VariationM,double P95M,double PeakM,double InitialPeakM,
        double CrossingsPerMinute,double CapPercent,double EngagedPercent,double SteerTravelDegrees,
        Dictionary<string,int> Reasons,List<double[]> Trace);
    public static int Run(string[] args)
    {
        string Arg(string key,string fallback){int i=Array.IndexOf(args,key);return i>=0&&i+1<args.Length?args[i+1]:fallback;}
        try
        {
            int seeds=int.Parse(Arg("--seeds","5"),CultureInfo.InvariantCulture);
            double duration=double.Parse(Arg("--duration","180"),CultureInfo.InvariantCulture);
            if(seeds<1||seeds>20||duration<120||duration>600)throw new ArgumentException("Use 1–20 seeds, 120–600 seconds.");
            double step=double.Parse(Arg("--step","0.01"),CultureInfo.InvariantCulture);
            if(step!=.01&&step!=.005)throw new ArgumentException("Use --step 0.01 or 0.005.");
            string output=Arg("--output","continuous-comparison");bool broad=args.Contains("--broad");
            var cases=SettingSweepSuite.Scenarios();var p=new DraftPlantParameters();
            if(args.Contains("--timing-check"))cases=new(){
                new("Flat straight / 3.6 kmh",Plant:p with{SlopeDegrees=0},Sensors:new(),SpeedKph:3.6),
                new("Flat straight / 10.8 kmh",Plant:p with{SlopeDegrees=0},Sensors:new(),SpeedKph:10.8),
                new("Flat right curve / 10.8 kmh","circle",40,Plant:p with{SlopeDegrees=0},Sensors:new(),SpeedKph:10.8),
                new("Flat left curve / 10.8 kmh","circle",-40,Plant:p with{SlopeDegrees=0},Sensors:new(),SpeedKph:10.8)};
            else if(broad)cases.AddRange(new DraftCase[]{
                new("Straight / 3 deg slope",Plant:p,Sensors:new()),
                new("Straight / opposite slope",Plant:p with{SlopeDegrees=-3,Asymmetry=-.02},Sensors:new()),
                new("Straight / 12 m hitch",Plant:p with{SlopeDegrees=0,DrawbarM=12,MassKg=4500},Sensors:new()),
                new("Straight / 2 Hz delayed noisy fixes",Plant:p with{SlopeDegrees=0},Sensors:new(.05,2,.3)),
                new("Straight / position heading",Plant:p with{SlopeDegrees=0},Sensors:new(Heading:"position")),
                new("Flat curve / IMU","circle",40,Plant:p with{SlopeDegrees=0},Sensors:new(Heading:"imu")),
                new("Soft right curve / 25 m","circle",25,"patches",p,new()),
                new("Soft left curve / 25 m","circle",-25,"patches",p,new()),
                new("S-curve / GPS outage","s",Plant:p with{SlopeDegrees=0},Sensors:new(Dropout:true))});
            Directory.CreateDirectory(output);var runs=new List<Metrics>();var checks=new List<Check>();
            foreach(var scenario in cases)
            {
                for(int seed=1;seed<=seeds;seed++)
                {
                    var rng=new Random(seed*7919);var plant=scenario.Plant!;
                    var physical=scenario with{Plant=plant with{MassKg=plant.MassKg*(.9+.2*rng.NextDouble()),CorneringStiffnessNPerRad=plant.CorneringStiffnessNPerRad*(.8+.4*rng.NextDouble())}};
                    foreach(string mode in new[]{"Passive OFF","Legacy 4 s","Legacy 0 s","Continuous"})
                    {
                        var settings=new PassiveGuidanceConfig{UseGeometry=true,Interval=mode=="Legacy 0 s"?0:4};
                        var c=physical with{Controller=settings,Continuous=mode=="Continuous",OffsetLimitM=1};
                        var r=DraftSuite.Drive(c,seed,mode!="Passive OFF",duration,step);
                        var eval=r.Samples.Where(s=>s.T>=30).ToArray();var late=eval.Where(s=>s.T>=duration-30).ToArray();
                        runs.Add(new(r.Name,mode,seed,c,r.Safe,r.Problem,r.RmsM,late.Length>0?Math.Sqrt(late.Average(s=>s.Error*s.Error)):999,r.MeanErrorM,
                            r.StdDevM,r.P95M,r.PeakM,r.Samples.Where(s=>s.T<30).Select(s=>Math.Abs(s.Error)).DefaultIfEmpty(999).Max(),r.CrossingsPerMinute,
                            r.OffsetLimitedPercent,r.EngagedPercent,eval.Skip(1).Select((s,i)=>Math.Abs(s.Steer-eval[i].Steer)).Sum(),
                            eval.GroupBy(s=>s.Reason).ToDictionary(g=>g.Key,g=>g.Count()),seed==1?r.Samples.Where((s,i)=>i%5==0).Select(s=>new[]{s.T,s.Error,s.Offset,s.Steer}).ToList():new()));
                    }
                }
                var subset=runs.Where(r=>r.Scenario==scenario.Name);
                Console.WriteLine("COMPARE "+scenario.Name+": "+string.Join("; ",subset.GroupBy(r=>r.Mode).Select(g=>FormattableString.Invariant($"{g.Key} RMS {g.Average(r=>r.RmsM):F3} / SD {g.Average(r=>r.VariationM):F3} m"))));
            }
            checks.Add(new("All trajectories complete and within existing model bounds",runs.All(r=>r.Safe),$"{runs.Count(r=>r.Safe)}/{runs.Count} trajectories. Stale-fix disengagement checked during outage."));
            checks.Add(new("One controller comparison, identical settings/plant per seed",runs.GroupBy(r=>new{r.Scenario,r.Seed}).All(g=>{
                var all=g.ToArray();return all.Length==4&&all.All(r=>r.Setup.Plant==all[0].Setup.Plant&&r.Setup.Sensors==all[0].Setup.Sensors);
            }),"Same mass, resistance, sensors, noise seed, geometry, speed, limits and strength; only controller/mode interval differ."));
            var json=JsonSerializer.Serialize(new{Algorithm=AgOpenWeb.Services.Passive.ContinuousPassiveController.Algorithm,CreatedUtc=DateTime.UtcNow,Seeds=seeds,DurationS=duration,PhysicsStepS=step,Broad=broad,Checks=checks,Runs=runs},DraftSuite.Json);
            File.WriteAllText(Path.Combine(output,"comparison.json"),json);
            using(var csv=new StreamWriter(Path.Combine(output,"comparison.csv"))){
                csv.WriteLine("scenario,mode,seed,domain_ok,rms_m,late_rms_m,bias_m,variation_sd_m,p95_m,peak_after30_m,initial_peak_m,crossings_min,cap_percent,engaged_percent,steer_travel_deg");
                foreach(var r in runs)csv.WriteLine(string.Join(",",new[]{"\""+r.Scenario+"\"","\""+r.Mode+"\"",r.Seed.ToString(CultureInfo.InvariantCulture),r.Safe.ToString()}.Concat(new[]{r.RmsM,r.LateRmsM,r.BiasM,r.VariationM,r.P95M,r.PeakM,r.InitialPeakM,r.CrossingsPerMinute,r.CapPercent,r.EngagedPercent,r.SteerTravelDegrees}.Select(x=>x.ToString("G17",CultureInfo.InvariantCulture)))));
            }
            WriteHtml(Path.Combine(output,"Continuous-Comparison.html"),json);
            Console.WriteLine($"COMPARISON: {runs.Count} trajectories, {checks.Count(c=>c.Pass)}/{checks.Count} experiment/domain checks. Accuracy and regressions are reported, not asserted to pass.");
            return checks.All(c=>c.Pass)?0:1;
        }
        catch(Exception e){Console.Error.WriteLine(e);return 2;}
    }
    private static void WriteHtml(string path,string json)=>File.WriteAllText(path,"""
<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Continuous passive comparison</title>
<style>body{font:16px system-ui;max-width:1150px;margin:auto;padding:18px;background:#edf3ef;color:#172f24}p{line-height:1.5}table{border-collapse:collapse;width:100%;font-size:14px}td,th{padding:9px;border-bottom:1px solid #abc;text-align:left}.scroll{overflow:auto}select{font:inherit;padding:10px;max-width:100%}canvas{width:100%;height:auto;background:white;margin:8px 0}pre{white-space:pre-wrap}</style>
<h1>Continuous passive guidance versus the timed controller</h1><p id="count"></p>
<p>Experimental continuous PI-D retains a slow draft bias, adds error correction and filtered motion damping. No correction interval is used. The legacy 4-second controller and legacy zero-interval mode are unchanged. Every mode uses the same plant/noise seed and limits. Production default remains legacy; the Windows trial provides an explicit tool-profile selector.</p>
<p><b>Illustrative model, not measured equipment:</b> normally 8 m wide, 2,500 kg, hitch-to-axle 8 m, working bar 1.5 m behind axle, speed 7.2 km/h. Exceptions and effective seed parameters are in comparison.json. Position noise 1.5 cm, heading noise 0.15°, implement GNSS 5 Hz/150 ms delay, tractor 100 ms delay, slow position bias 1 cm unless the scenario specifies otherwise. Mass varies ±10%, cornering resistance ±20% per matched seed. These are simulated results, not field accuracy claims.</p>
<select id="scenario"></select><div id="table" class="scroll"></div>
<p>Table: mean across seeds; ranges show minimum–maximum RMS. Error metrics use t=30 s onward; late RMS is final 30 s. Variation SD includes deliberate draft changes as well as weaving. Crossings require ±5 cm excursions. Numerical/model checks are separate from tracking success. Original draft tracking targets remain ≤20 cm straight / ≤30 cm curve RMS and ≥30% improvement versus passive OFF.</p>
<p>Seed-1 trace: grey legacy 4 s; orange legacy 0 s; blue continuous; dashed green passive OFF. Error and offset are metres. Inspect early engagement as well as settled tracking.</p><canvas id="error" width="1100" height="260"></canvas><canvas id="offset" width="1100" height="260"></canvas>
<h2>Checks</h2><pre id="checks"></pre><h2>How the experiment works</h2><p>The draft bias integrates filtered residual error slowly and is retained at zero error. A proportional correction and filtered error-rate damping handle temporary error. This branch adds a quiet band with entry/exit confirmation, faster bias adaptation after a sustained departure or an outdated bias pushing the wrong way, and a separate acquisition correction that fades near the line. Conditional integration prevents windup at the combined curve/feedback limit. The existing applied-offset slew limit remains. Bias resets on disengagement, stale fixes, context/mode changes or a clock discontinuity. The response-time estimate is hitch-to-bar length divided by speed, bounded 1–12 s; it is an engineering starting point, not an identified implement model.</p>
<p>Fixed prototype gains: Kp = 0.8 × Tracking/100; Ki = Kp/(2 × response time); Kd = 0.6 × response time × Motion/100. Error filter 0.5 s, rate filter 1 s; integral deadband 5 mm, integrated error capped at ±0.25 m (±0.1 m during acquisition). Quiet tracking enters after 0.8 s within 12 mm and 8 mm/s, and exits after 0.3 s beyond 25 mm or 20 mm/s. Adaptation is confirmed for 0.8 s and scales integration by 2 or 3. Proportional/rate dead zones are 8 mm / 4 mm/s. Acquisition adds at most 0.3 m of temporary correction and halves bias learning until capture. All user controls are 100, offset limits 1 m, geometry on. Acquire, interval, look-ahead and early-retry do not enter the experimental law. The experimental algorithm is forward-motion research only; reverse operation has not been validated. No U-turn changes or calibration feature.</p>
<script>
const data=DATA,$=id=>document.getElementById(id),esc=s=>String(s).replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
const names=[...new Set(data.runs.map(r=>r.scenario))];$('scenario').innerHTML=names.map(n=>`<option>${esc(n)}</option>`).join('');$('count').textContent=`${data.runs.length} trajectories; ${data.seeds} matched seeds; ${data.durationS} seconds each; ${data.physicsStepS*1000} ms physics, 10 Hz guidance.`;
$('checks').textContent=data.checks.map(c=>(c.pass?'PASS ':'FAIL ')+c.name+': '+c.detail).join('\n');
function update(){const runs=data.runs.filter(r=>r.scenario===$('scenario').value),modes=['Passive OFF','Legacy 4 s','Legacy 0 s','Continuous'];const avg=(a,k)=>a.reduce((s,r)=>s+r[k],0)/a.length,cm=v=>(100*v).toFixed(1);
$('table').innerHTML='<table><thead><tr><th>Mode</th><th>RMS cm (range)</th><th>Late RMS cm</th><th>Bias cm</th><th>Variation cm</th><th>Cross/min</th><th>Cap %</th><th>Domain</th></tr></thead><tbody>'+modes.map(mode=>{const a=runs.filter(r=>r.mode===mode);return `<tr><td>${mode}</td><td>${cm(avg(a,'rmsM'))} (${cm(Math.min(...a.map(r=>r.rmsM)))}–${cm(Math.max(...a.map(r=>r.rmsM)))})</td><td>${cm(avg(a,'lateRmsM'))}</td><td>${cm(avg(a,'biasM'))}</td><td>${cm(avg(a,'variationM'))}</td><td>${avg(a,'crossingsPerMinute').toFixed(1)}</td><td>${avg(a,'capPercent').toFixed(1)}</td><td>${a.filter(r=>r.safe).length}/${a.length}</td></tr>`}).join('')+'</tbody></table>';
for(const [id,key,label] of [['error',1,'Working-bar error (m)'],['offset',2,'Tractor offset (m)']]){const el=$(id),c=el.getContext('2d'),traces=runs.filter(r=>r.seed===1),lim=Math.max(.1,...traces.flatMap(r=>r.trace.map(t=>Math.abs(t[key]))))*1.1;const X=t=>65+t/data.durationS*1015,Y=v=>140-v/lim*95;c.clearRect(0,0,1100,260);c.font='14px system-ui';c.fillStyle='#172f24';c.fillText(label,65,22);for(const k of [-1,-.5,0,.5,1]){c.strokeStyle='#ddd';c.beginPath();c.moveTo(65,Y(k*lim));c.lineTo(1080,Y(k*lim));c.stroke();c.fillText((k*lim).toFixed(2),4,Y(k*lim)+5);}for(let t=0;t<=data.durationS;t+=30)c.fillText(t+' s',X(t),252);for(const r of traces){c.strokeStyle={'Passive OFF':'#237846','Legacy 4 s':'#777','Legacy 0 s':'#df7f13','Continuous':'#006dcc'}[r.mode];c.setLineDash(r.mode==='Passive OFF'?[5,5]:[]);c.lineWidth=2;c.beginPath();r.trace.forEach((v,i)=>i?c.lineTo(X(v[0]),Y(v[key])):c.moveTo(X(v[0]),Y(v[key])));c.stroke();}}
} $('scenario').onchange=update;update();
</script></html>
""".Replace("DATA",json));
}
