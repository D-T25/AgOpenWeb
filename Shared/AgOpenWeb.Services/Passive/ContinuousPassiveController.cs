// GNU GPL v3. Experimental, non-persisted harness opt-in; not the default controller.
namespace AgOpenWeb.Services.Passive;

/// <summary>Continuous PI-D feedback with a retained draft bias, independent of curve feed-forward.</summary>
public sealed class ContinuousPassiveController
{
    public double Bias { get; private set; }
    public double FilteredError { get; private set; }
    public double ErrorRate { get; private set; }
    public string Reason { get; private set; } = "Continuous waiting";
    private DateTime last;
    public void Reset()
    {
        Bias=FilteredError=ErrorRate=0;last=default;Reason="Continuous waiting";
    }
    public double Update(DateTime now,double error,double responseSeconds,double tracking,double damping,
        double curveOffset,double limit)
    {
        if(new[]{error,responseSeconds,tracking,damping,curveOffset,limit}.Any(v=>!double.IsFinite(v)))
        {Reset();return 0;}
        double dt=last==default?0:(now-last).TotalSeconds;
        if(dt<0||dt>2){Reset();dt=0;}
        if(last==default)FilteredError=error;
        last=now;limit=Math.Clamp(limit,.1,3);curveOffset=Math.Clamp(curveOffset,-limit,limit);
        double tau=Math.Clamp(responseSeconds,1,12);
        if(dt>0)
        {
            double previous=FilteredError;
            FilteredError+=(error-FilteredError)*dt/(.5+dt);
            ErrorRate+=((FilteredError-previous)/dt-ErrorRate)*dt/(1+dt);
        }
        double kp=.8*Math.Clamp(tracking,50,200)/100;
        double kd=.6*tau*Math.Clamp(damping,50,200)/100;
        double proportional=-kp*FilteredError;
        double derivative=-kd*Math.Clamp(ErrorRate,-.5,.5);
        double low=-limit-curveOffset,high=limit-curveOffset;
        double demand=Bias+proportional+derivative;
        // Integrate slowly and limit acquisition windup. A zero error retains the draft bias.
        double integralStep=-kp/(2*tau)*Math.Clamp(FilteredError,-.25,.25)*dt;
        if(Math.Abs(FilteredError)<.005)integralStep=0;
        if(!((demand<=low&&integralStep<0)||(demand>=high&&integralStep>0)))
            Bias=Math.Clamp(Bias+integralStep,-2*limit,2*limit);
        demand=Bias+proportional+derivative;
        Reason=demand<low||demand>high?"Continuous offset limit":"Continuous draft + tracking + damping";
        return Math.Clamp(demand,low,high);
    }
}
