// GNU GPL v3. Short-horizon kinematic experiment; no soil parameter fitting.
using AgOpenWeb.Models.Base;
using AgOpenWeb.Models.Track;
namespace AgOpenWeb.Services.Passive;

public static class PassiveCurvePredictor
{
    public const string Algorithm="curve-prediction-v1";
    // Return a bounded addition to the existing feedback/feed-forward target.
    // Single rear drawbar only; the caller retains normal gates and output slew limits.
    public static double Correction(TrackGuidanceInput input, CPassiveGeometry geometry,
        double toolEast,double toolNorth,double toolHeading,double nominal,double limit,double draftBias=0)
    {
        if(input.Track is null||input.Track.Points.Count<2||input.IsReverse||geometry.Problem is not null||!geometry.Trailing
            ||geometry.TowBetween||geometry.Front||geometry.WorkingBar<0
            ||!new[]{toolEast,toolNorth,toolHeading,nominal,limit,draftBias,input.FixHeading,input.AvgSpeed,input.Wheelbase,input.MaxSteerAngle,input.GoalPointDistance}.All(double.IsFinite)
            ||input.Wheelbase<.5||input.MaxSteerAngle<=0||input.MaxSteerAngle>=80
            ||limit<=0||Math.Abs(nominal)>limit)return 0;
        double speed=Math.Abs(input.AvgSpeed)/3.6,drawbar=Math.Abs(geometry.Drawbar),bar=Math.Abs(geometry.WorkingBar);
        if(speed<.5)return 0;
        // A retained bias already counters side draft. Represent that equilibrium in
        // the prediction so the no-slip model does not try to remove its own counter-draft.
        double draftYaw=speed/drawbar*Math.Clamp(draftBias*(input.IsHeadingSameWay?1:-1)/(drawbar+bar),-.5,.5);
        var path=input.Track.Points;bool loop=input.Track.IsClosed;
        // Precompute segment bounds once per prediction. The two rollouts share these;
        // bounding-box rejection avoids repeating projection/square roots on distant points.
        int count=loop?path.Count:path.Count-1;
        var segments=new Segment[count];
        for(int i=0;i<count;i++){
            var a=path[i];var b=path[(i+1)%path.Count];double de=b.Easting-a.Easting,dn=b.Northing-a.Northing,len=de*de+dn*dn;
            if(!double.IsFinite(len)||len<1e-12)continue;
            segments[i]=new(a.Easting,a.Northing,de,dn,len,Math.Sqrt(len),Math.Min(a.Easting,b.Easting),Math.Max(a.Easting,b.Easting),Math.Min(a.Northing,b.Northing),Math.Max(a.Northing,b.Northing));
        }
        double horizon=Math.Clamp((drawbar+bar)/speed,1,10);
        int steps=(int)Math.Ceiling(horizon/.25);double dt=horizon/steps;
        var baseErrors=Rollout(nominal);var variedErrors=Rollout(nominal+.1);
        if(baseErrors is null||variedErrors is null)return 0;
        // Least squares balances predicted working-bar error against changing the normal target.
        double numerator=0,denominator=.04;
        for(int i=0;i<steps;i++){
            double sensitivity=(variedErrors[i]-baseErrors[i])/.1;
            numerator+=sensitivity*baseErrors[i]/steps;denominator+=sensitivity*sensitivity/steps;
        }
        double correction=-numerator/denominator;
        return double.IsFinite(correction)?Math.Clamp(correction,Math.Max(-.3,-limit-nominal),Math.Min(.3,limit-nominal)):0;

        double[]? Rollout(double offset)
        {
            double e=input.PivotPosition.Easting,n=input.PivotPosition.Northing,h=input.FixHeading,beta=toolHeading;
            // Anchor the observed working bar; this also retains measured hitch play/side slip.
            double hitchE=e+geometry.Hitch*Math.Sin(h),hitchN=n+geometry.Hitch*Math.Cos(h);
            double anchorE=toolEast-(hitchE-(drawbar+bar)*Math.Sin(beta));
            double anchorN=toolNorth-(hitchN-(drawbar+bar)*Math.Cos(beta));
            var errors=new double[steps];
            for(int k=0;k<steps;k++){
                var tractor=Project(e,n);if(tractor.Index<0)return null;
                if(!Sample(tractor.Index,tractor.Station+(input.IsHeadingSameWay?1:-1)*Math.Max(2,input.GoalPointDistance),out var goal))return null;
                var tangent=Project(goal.Easting,goal.Northing);if(tangent.Index<0)return null;
                double de=goal.Easting+Math.Cos(tangent.Heading)*offset-e;
                double dn=goal.Northing-Math.Sin(tangent.Heading)*offset-n;
                double distanceSquared=de*de+dn*dn;
                if(distanceSquared<.01)return null;
                double curvature=2*(de*Math.Cos(h)-dn*Math.Sin(h))/distanceSquared;
                double yaw=speed*Math.Clamp(curvature,-Math.Tan(input.MaxSteerAngle*Math.PI/180)/input.Wheelbase,Math.Tan(input.MaxSteerAngle*Math.PI/180)/input.Wheelbase);
                double ve=speed*Math.Sin(h)+geometry.Hitch*yaw*Math.Cos(h);
                double vn=speed*Math.Cos(h)-geometry.Hitch*yaw*Math.Sin(h);
                double betaRate=(ve*Math.Cos(beta)-vn*Math.Sin(beta))/drawbar+draftYaw;
                beta+=betaRate*dt;e+=speed*Math.Sin(h)*dt;n+=speed*Math.Cos(h)*dt;h+=yaw*dt;
                double te=e+geometry.Hitch*Math.Sin(h)-(drawbar+bar)*Math.Sin(beta)+anchorE;
                double tn=n+geometry.Hitch*Math.Cos(h)-(drawbar+bar)*Math.Cos(beta)+anchorN;
                var tool=Project(te,tn);if(tool.Index<0||!double.IsFinite(tool.Error))return null;
                errors[k]=tool.Error;
            }
            return errors;
        }
        (int Index,double Error,double Heading,double Station) Project(double e,double n)
        {
            double best=double.PositiveInfinity,error=0,heading=0,station=0;int index=-1;
            for(int i=0;i<segments.Length;i++){
                var q=segments[i];if(q.LengthSquared==0)continue;
                double boxE=Math.Max(q.MinE-e,Math.Max(0,e-q.MaxE)),boxN=Math.Max(q.MinN-n,Math.Max(0,n-q.MaxN));
                if(boxE*boxE+boxN*boxN>=best)continue;
                double u=Math.Clamp(((e-q.E)*q.DE+(n-q.N)*q.DN)/q.LengthSquared,0,1);
                double re=e-q.E-u*q.DE,rn=n-q.N-u*q.DN,d=re*re+rn*rn;
                if(d>=best)continue;best=d;index=i;error=((e-q.E)*q.DN-(n-q.N)*q.DE)/q.Length;
                heading=Math.Atan2(q.DE,q.DN);station=u*q.Length;
            }
            return(index,error,heading,station);
        }
        bool Sample(int start,double distance,out Vec3 result)
        {
            result=path[start];int direction=distance<0?-1:1,index=start;double remaining=Math.Abs(distance);
            for(int i=0;i<path.Count;i++){
                int next=index+direction;
                if(next<0||next>=path.Count){if(!loop)return false;next=(next+path.Count)%path.Count;}
                double de=path[next].Easting-path[index].Easting,dn=path[next].Northing-path[index].Northing,len=Math.Sqrt(de*de+dn*dn);
                if(!double.IsFinite(len))return false;
                if(len>1e-8&&remaining<=len){double u=remaining/len;result=new(path[index].Easting+u*de,path[index].Northing+u*dn,0);return true;}
                remaining-=len;index=next;
            }
            return false;
        }
    }
    private readonly record struct Segment(double E,double N,double DE,double DN,double LengthSquared,double Length,double MinE,double MaxE,double MinN,double MaxN);

}
