// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0
using AgOpenWeb.Models;
using AgOpenWeb.Models.Base;
using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Models.State;
using AgOpenWeb.Models.Tool;
using AgOpenWeb.Services.Interfaces;
using AgOpenWeb.Services.Pipeline;
using AgOpenWeb.Services.DraftCompensation;
using TrackModel = AgOpenWeb.Models.Track.Track;
using static System.Math;
System.Globalization.CultureInfo.CurrentCulture=System.Globalization.CultureInfo.InvariantCulture;
Console.WriteLine("mode,course,field,side,response,rig,rms_cm,peak_cm,over5_pct,tractor_rms_cm,start_rms_cm,exit_rms_cm,crossings,max_target_cm");
var trained = new[]{new CombinedPath(),new CombinedPath()};
var fit=new (double level,double slope,double length,double tracking)[2];
foreach(string mode in new[]{"train"}.Concat(args))
foreach(string course in new[]{"straight","arc45","s30","s60","reversal"})
foreach(int field in new[]{0,1,2})
foreach(int side in new[]{-1,1})
foreach(double response in new[]{2.59,3.58})
foreach(int rig in new[]{0,1}){
 bool training=mode=="train";
 if(training && (response>3 || field!=0 || (course!="straight" && course!="arc45")))continue;
 const double hitch=1.7, wheelbase=2.65, cap=.762, dt=.01;
 double v=rig==0?7/3.6:2.01168, physical=rig==0?4.15:6.096, effective=rig==0?3.19:5.2, point=rig==0?2.55:7.01;
 double yawGain=new[]{.82,.85,.87}[field], slipGain=new[]{.0083,.0139,.0119}[field];
 double relaxation=new[]{.35,.7,1.0}[field], bias=field==2?-.035:-.05;
 bool stress=!training && Environment.GetEnvironmentVariable("CHANGE_FIELD")=="1";
 if(stress){
   effective+=new[]{.4,-.25,.18}[field];
   yawGain=new[]{.90,.78,.83}[field];
   relaxation+=.25;
   v=new[]{1.6,2.3,2.05}[field];
 }
 double K(double s){
   if(s<40||s>=160)return 0;
   return course switch {"arc45"=>side/(training?50d:45d),"s30"=>side*Sin((s-40)*PI/60)/30,"s60"=>side*Sin((s-40)*PI/60)/60,_=>0};
 }
 double Roll(double s)=>training?(course=="straight"?side*5:0):course=="reversal"?side*(s<100?6:-6):side*(4+2*Sin(s/24));
 var path=new List<Vec3>(); double px=0,py=-30,pa=0;
 for(int j=0;j<1320;j++){
    path.Add(new Vec3(px,py,pa)); double da=.2*K(.2*j-29.9);
    px+=.2*Sin(pa+da/2);py+=.2*Cos(pa+da/2);pa+=da;
 }
 bool ab=course is "straight" or "reversal";
 var track=ab?TrackModel.FromABLine("line",path[0],path[^1]):TrackModel.FromCurve("curve",path.ToList(),false);
 var config=new ConfigurationStore();var tool=config.Tool;
 tool.IsToolRearFixed=tool.IsToolFrontFixed=false;tool.IsToolTrailing=tool.CurveCompensation=true;
 double configured=mode=="refit"?fit[rig].length:physical;
 tool.TrailingHitchLength=configured;tool.TrailingToolToPivotLength=point-configured;config.Vehicle.HitchLength=hitch;
 tool.DraftMaximumOffsetMeters=cap;tool.PassiveAggressiveness=100;
 config.Guidance.GoalPointAcquireFactor=1;
 double look=GoalLookAheadDistance.For(config,v*3.6,0);
 var session=new SimulatorConfig.PathSession(new object(),false,new SimulatorConfig.Calibration(response,SimulatorConfig.ResponseSettings.Capture(config)),0,0,0,0,false);
 var actual=mode=="untrained"?new CombinedPath():trained[rig];
 var baseline=new PredictivePath();
 var random=new Random(training?55:(stress?500:100)+field);
 double Noise()=> (random.NextDouble()+random.NextDouble()+random.NextDouble()-1.5)*.012;
 double Error(double x,double y,ref int j){
   double Along(int q)=>(x-path[q].Easting)*Sin(path[q].Heading)+(y-path[q].Northing)*Cos(path[q].Heading);
   while(Along(j+1)>=0)j++;
   while(Along(j)<0)j--;
   return (x-path[j].Easting)*Cos(path[j].Heading)-(y-path[j].Northing)*Sin(path[j].Heading);
 }
 int index=150,wIndex=100,n=0,outside=0,turns=0,last=0,ni=0,ne=0;
 double x=0,y=0,h=0,a=0,yaw=0,target=0,total=0,peak=0,tractor=0,start=0,exit=0,maxT=0;
 var wheels=new double[30];double command=0,trim=0;
 double sum=0,trail=0;int samples=0;
 var cal=fit[rig];
 for(int i=0;i*dt*v<200;i++){
   double s=i*dt*v;
   double lat=Error(x,y,ref index);
   double wx=x-hitch*Sin(h)-point*Sin(a),wy=y-hitch*Cos(h)-point*Cos(a);
   double err=Error(wx,wy,ref wIndex);
   if(i%10==0){
     double old=target, nx=Noise(),ny=Noise(),mx=Noise(),my=Noise();
     double measurement=err+mx*Cos(path[wIndex].Heading)-my*Sin(path[wIndex].Heading);
     if(stress){
       double residual=2.14*Sin(.4*PI/180);
       measurement+=residual;
       mx+=residual*Cos(path[wIndex].Heading);
       my-=residual*Sin(path[wIndex].Heading);
     }
     double roll=Roll(s)+Noise()*20+(stress?.5:0), toolRoll=Roll(s)+1.5*Sin(s/5);
     double antennaX=wx+2.14*Sin(toolRoll*PI/180);
     // Undo the drill's own antenna roll before passing the measured point.
     double workX=antennaX-2.14*Sin(toolRoll*PI/180)+mx;
     if(training || mode is "app" or "untrained"){
       if(!actual.Step(session,training,config,track,0,0,path,index,x+nx,y+ny,h,v,measurement,
           DateTime.UnixEpoch.AddMilliseconds(i*10),roll,look,out target,out _))
           throw new Exception("invalid controller input");
       if(training && target!=0)throw new Exception("learning must not steer");
     }
     if(training){
       if(s>90 && s<145){
         double measuredLat=lat+nx*Cos(path[index].Heading)-ny*Sin(path[index].Heading);
         sum+=measuredLat;trail+=measurement-measuredLat;samples++;
       }
     }else if(mode is "baseline" or "refit"){
       if(!baseline.TryStep(session,config,track,0,0,path,index,x+nx,y+ny,h,v,measurement,DateTime.UnixEpoch.AddMilliseconds(i*10),target,out target,out _,new Vec3(workX,wy+my,a)))throw new Exception("invalid baseline");
     }else if(mode is not ("off" or "app" or "untrained")){
       // All inputs below come from calibration, measured error/roll, speed or the nominal path.
       double b=mode=="wheel"?physical:cal.length;
       double distance=.2*index-30;
       double curvature=K(distance+look-.5*b);
       double squared=b*b-hitch*hitch-Pow(point-b,2);
       double geometry=-squared*curvature/(1+Sqrt(1+squared*curvature*curvature));
       double tracking=mode=="geometry"?0:cal.tracking*curvature;
       double rollStart=mode=="integral"?0:cal.level+cal.slope*roll;
       double plan=geometry-tracking-rollStart;
       bool clipped=Abs(plan+trim)>=cap && (plan+trim)*measurement<0;
       if(distance>=15 && Abs(measurement)<.35 && !clipped && mode!="seed"){
         double change=Clamp(-measurement*v*.1/(3*b),-.003,.003);
         trim=Clamp(trim+change,-.25,.25);
       }
       double limit=Min(.35,.762/Max(response,b/v));
       target+=Clamp(Clamp(plan+trim,-cap,cap)-target,-limit*.1,limit*.1);
     }
     if(!double.IsFinite(target)||Abs(target)>cap+1e-8||Abs(target-old)>.0350001)throw new Exception("bounds");
     var q=path[index+(int)Round(look*5)];
     double right=(q.Easting-x-nx)*Cos(h)-(q.Northing-y-ny)*Sin(h)+target*Cos(q.Heading-h);
     command=Clamp(Atan(2*wheelbase*right/(look*look)),-.5,.5);
     maxT=Max(maxT,Abs(target));
     if(s<25){start+=err*err;ni++;}
     else if(s<170){
       n++;total+=err*err;tractor+=lat*lat;peak=Max(peak,Abs(err));if(Abs(err)>.05)outside++;
       if(Abs(err)>.0254){if(last*err<0)turns++;last=Sign(err);}
     }else{exit+=err*err;ne++;}
   }
   // Independent no-side-slip constraint with a lateral soil velocity at the effective pivot.
   // First-order tyre relaxation in distance and a 300 ms FIFO on actual steering.
   double angle=wheels[i%30];wheels[i%30]=command;
   double newYaw=yawGain*v*Tan(angle)/wheelbase;
   yaw+=(newYaw-yaw)*(1-Exp(-v*dt/relaxation));
   double slip=(bias+slipGain*Roll(s))*v/point;
   double D(double phi)=>(v*Sin(phi)-hitch*yaw*Cos(phi)-slip)/effective;
   double dh=dt*yaw,da0=dt*D(h-a);
   a+=dt*D(h-a+.5*(dh-da0));
   x+=v*dt*Sin(h+.5*dh);y+=v*dt*Cos(h+.5*dh);h+=dh;
 }
 if(training){
    // On straights fit level and roll. Opposite arcs cancel the fixed offset.
    double mean=trail/samples;
    if(course=="straight"){
      fit[rig].level+=mean*.5;
      fit[rig].slope+=side*mean/10;
    }else{
      fit[rig].tracking+=side*sum/samples*25;
      fit[rig].length+=side*mean*25;
      if(side==1){
         fit[rig].length=(2*fit[rig].length+hitch*hitch+point*point)/(2*point);
         Console.Error.WriteLine($"app pivot={actual.Fit.Pivot} slope={actual.Fit.Slope} level={actual.Fit.Level} tracking={actual.Fit.Tracking}");
         Console.Error.WriteLine($"rig={rig} level,slope,pivot,yawBias={fit[rig]}");
      }
    }
    continue;
 }
 Console.WriteLine(FormattableString.Invariant($"{mode},{course},{field},{side},{response},{rig},{100*Sqrt(total/n):F4},{100*peak:F4},{100d*outside/n:F4},{100*Sqrt(tractor/n):F4},{100*Sqrt(start/ni):F4},{100*Sqrt(exit/ne):F4},{turns},{100*maxT:F4}"));
}
