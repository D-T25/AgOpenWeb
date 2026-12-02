// GNU GPL v3. Immutable cycle-to-UI telemetry.
namespace AgOpenWeb.Models.Pipeline;
public sealed record PassiveGuidanceStatus(bool Requested=false,bool Engaged=false,
    double ToolError=0,double Offset=0,string HeadingSource="Unavailable",string Reason="Off",
    double ToolEast=0,double ToolNorth=0,bool ToolValid=false,bool SimulatedGps=false,
    string Controller="Old",double DraftOffset=0,double TrackingOffset=0,double CurveOffset=0,double TargetOffset=0,
    double SimulatorDraftM=0,double SimulatorNoiseM=.015,DateTime? FixUtc=null,
    double AcquisitionOffset=0,bool QuietTracking=false,double DraftAdaptation=1,double PredictionOffset=0);
