// GNU GPL v3. Experimental opt-in controller; legacy remains the default.
namespace AgOpenWeb.Services.Passive;

/// <summary>Retained draft bias, noise hysteresis, confirmed draft adaptation and temporary capture correction.</summary>
public sealed class ContinuousPassiveController
{
    public const string Algorithm="straight-improvements-v1";
    public double Bias { get; private set; }
    public double FilteredError { get; private set; }
    public double ErrorRate { get; private set; }
    public double AcquisitionOffset { get; private set; }
    public double IntegralMultiplier { get; private set; }=1;
    public bool QuietTracking { get; private set; }
    public string Reason { get; private set; }="Continuous waiting";
    private DateTime last;
    private double quietSeconds,departureSeconds,draftSeconds;
    private bool acquiring;
    public void Reset()
    {
        Bias=FilteredError=ErrorRate=AcquisitionOffset=0;last=default;
        quietSeconds=departureSeconds=draftSeconds=0;acquiring=QuietTracking=false;
        IntegralMultiplier=1;Reason="Continuous waiting";
    }
    public double Update(DateTime now,double error,double responseSeconds,double tracking,double damping,
        double curveOffset,double limit)
    {
        if(new[]{error,responseSeconds,tracking,damping,curveOffset,limit}.Any(v=>!double.IsFinite(v)))
        {Reset();return 0;}
        double dt=last==default?0:(now-last).TotalSeconds;
        if(dt<0||dt>2){Reset();dt=0;}
        if(last==default){FilteredError=error;acquiring=Math.Abs(error)>.15;}
        last=now;limit=Math.Clamp(limit,.1,3);curveOffset=Math.Clamp(curveOffset,-limit,limit);
        double tau=Math.Clamp(responseSeconds,1,12);
        if(dt>0)
        {
            double previous=FilteredError;
            FilteredError+=(error-FilteredError)*dt/(.5+dt);
            ErrorRate+=((FilteredError-previous)/dt-ErrorRate)*dt/(1+dt);
        }
        double absolute=Math.Abs(FilteredError),rate=Math.Abs(ErrorRate);
        if(acquiring&&absolute<=.05)acquiring=false;
        // Enter a quiet band only after settling. Wider exit thresholds prevent noise chattering.
        if(!QuietTracking)
        {
            quietSeconds=!acquiring&&absolute<=.012&&rate<=.008?quietSeconds+dt:0;
            if(quietSeconds>=.8){QuietTracking=true;departureSeconds=0;}
        }
        else
        {
            departureSeconds=absolute>=.025||rate>=.02?departureSeconds+dt:0;
            if(departureSeconds>=.3){QuietTracking=false;quietSeconds=0;}
        }
        double kp=.8*Math.Clamp(tracking,50,200)/100;
        double kd=.6*tau*Math.Clamp(damping,50,200)/100;
        // Smooth dead zones suppress sub-centimetre position/rate noise away from quiet tracking too.
        double proportional=QuietTracking?0:-kp*Math.CopySign(Math.Max(0,absolute-.008),FilteredError);
        double derivative=QuietTracking?0:-kd*Math.CopySign(Math.Max(0,rate-.004),ErrorRate);
        double captureWeight=acquiring?Math.Clamp((absolute-.05)/.35,0,1):0;
        AcquisitionOffset=-Math.Clamp(.5*kp*FilteredError*captureWeight,-.3,.3);
        double outward=ErrorRate*Math.Sign(FilteredError);
        bool oldBiasWrongWay=Math.Abs(Bias)>.03&&Bias*FilteredError>0&&absolute>.035&&outward>=-.003;
        bool sustainedDeparture=absolute>.06&&outward>.005;
        // This confirms evidence; corrections continue every cycle while confirmation accumulates.
        draftSeconds=!acquiring&&!QuietTracking&&(oldBiasWrongWay||sustainedDeparture)?draftSeconds+dt:0;
        IntegralMultiplier=draftSeconds>=.8?(oldBiasWrongWay?3:2):1;
        double low=-limit-curveOffset,high=limit-curveOffset;
        double demand=Bias+proportional+derivative+AcquisitionOffset;
        double integralStep=-kp/(2*tau)*Math.Clamp(FilteredError,acquiring?-.1:-.25,acquiring?.1:.25)*dt
            *IntegralMultiplier*(acquiring?.5:1);
        if(QuietTracking||absolute<.005)integralStep=0;
        if(!((demand<=low&&integralStep<0)||(demand>=high&&integralStep>0)))
            Bias=Math.Clamp(Bias+integralStep,-2*limit,2*limit);
        demand=Bias+proportional+derivative+AcquisitionOffset;
        Reason=demand<low||demand>high?"Continuous offset limit":QuietTracking?"Continuous quiet tracking":
            acquiring?"Continuous acquisition":IntegralMultiplier>1?"Continuous draft adaptation":"Continuous draft + tracking + damping";
        return Math.Clamp(demand,low,high);
    }
}
