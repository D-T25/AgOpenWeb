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
if(args.Contains("--check")){
 foreach(int dir in new[]{-1,1}){
   var w=new OffsetWarning();
   void Check(int n,double target,double need,bool expected){
      for(int i=0;i<n;i++) if(w.Update(dir*target,dir*need,.762,.125)!=expected)throw new Exception("Warning state mismatch");
   }
   Check(12,.5,.9,false);
   Check(12,.762,.765,false);
   Check(7,.762,.9,false);
   Check(1,.762,.7,false);
   Check(7,.762,.9,false);
   Check(1,.762,.9,true);
   Check(3,.75,.7,true);
   Check(1,.75,.7,false);
   Check(7,.762,.9,false);
   Check(1,.762,.9,true);
   Check(1,-.762,-.9,false);
   Check(6,-.762,-.9,false);Check(1,-.762,-.9,true);Check(1,double.NaN,.9,false);
 }
 Console.WriteLine("Warning checks passed");return;
}
foreach(var line in File.ReadLines(args.Length==0 ? "scenarios.txt" : args[0])){
 var z=line.Split(' ').Select(value => double.Parse(value, System.Globalization.CultureInfo.InvariantCulture)).ToArray();PredictivePath.P=z;
 foreach(bool curve in new[]{true}){
 double tow=z[9],speed=z[10];
 var c=new ConfigurationStore();var tool=c.Tool;
 tool.IsToolRearFixed=tool.IsToolFrontFixed=false;tool.IsToolTrailing=tool.CurveCompensation=true;
 tool.TrailingHitchLength=tow;tool.TrailingToolToPivotLength=.914; c.Vehicle.HitchLength=1.8;
 double cap=z[13];tool.DraftMaximumOffsetMeters=cap;tool.PassiveAggressiveness=100;
 var session=new SimulatorConfig.PathSession(new object(),false,new SimulatorConfig.Calibration(z.Length>3?z[3]:2.5902754,SimulatorConfig.ResponseSettings.Capture(c)),0,0,0,0,false);
 var path=new List<Vec3>(); double u=0,v=-30,g=0;
 for(int j=0;j<1250;j++){
 path.Add(new Vec3(u,v,g));double f=(j-250)/510d;
 double k=f<0||f>=1?0:(int)z[6] switch{
 0=>j<445?1d/40:j>=510?-1d/51:0,
 1=>.006+.022*f,
 2=>.028-.022*f,
 3=>.024*Sin(2*PI*f),
 4=>.018,
 _=>0};
 k*=z[7];
 g+=.1*k;u+=.2*Sin(g);v+=.2*Cos(g);g+=.1*k;
 }
 var track=TrackModel.FromCurve("test",path.ToList(),false);
 // Experimental target slew: traverse the offset within the slower response time.
 double calculated=.762/Max(z[3],tow/speed);
 double horizon=Max(z[3]+2,(z[1]+z[9]*.5*z[12])/speed);if(z[12]==0) horizon=z[3]+2;
 double limit=z[11]==0?.20:z[11]!=2?calculated:Min(.20,calculated);
 var ctrl=new PredictivePath{TargetRate=limit};
 double used=0;int nx=0,nt=0;
 double filtered=0,velocity=0,maxLimit=0;
 double x=curve?0:-.516,y=0,h=curve?0:.40548,a=curve?0:.4808;
 double ex=x-1.8*Sin(h)-tow*Sin(a),ny=y-1.8*Cos(h)-tow*Cos(a);
 const double dt=.033,nominal=2.0833333333;
 double oldX=ex,oldY=ny,slipEstimate=0,late=0,when=0;
 double[] geo=new double[path.Count];
 for(int n=100;n<1170;n++) geo[n]=PredictivePath.Tangent(path,false,n,0,1,z[1],Sqrt(tow*tow-1.8*1.8-.914*.914));
 var warning=new OffsetWarning();double demand=0,alerts=0,shown=0,firstAlert=-1;bool lastWarning=false;
 double hit=0,first=-1,maxT=0,atPeak=0,maxLat=0;
 double steady=0;int ns=0;double entry=0,pre=0,yaw=0,prev=0,tail=0;int idx=150;double target=curve?0:.762,peak=0,sq=0,last=0;int count=0,cross=0,side=0;
 for(int i=0;i<Round(2700*nominal/speed);i++){
 double t=i*dt*(speed/nominal),hx=x-1.8*Sin(h),hy=y-1.8*Cos(h);
 if(t>2 && (t<z[4]||z[4]<0)){double slip=(z[4]<0&&t>35?-1:1)*z[2]*dt*speed/tow;ex+=slip*Cos(h);ny-=slip*Sin(h);} a=Atan2(hx-ex,hy-ny);ex=hx-tow*Sin(a);ny=hy-tow*Cos(a);
 double wx=ex-.914*Sin(a),wy=ny-.914*Cos(a);
 double Along(Vec3 pt)=>(x-pt.Easting)*Sin(pt.Heading)+(y-pt.Northing)*Cos(pt.Heading);
 while(Along(path[idx+1])>0)idx++;
 int seg=idx,jj=idx;while(jj>0 && (wx-path[jj].Easting)*Sin(path[jj].Heading)+(wy-path[jj].Northing)*Cos(path[jj].Heading)<0)jj--; var m=path[jj];double e=(wx-m.Easting)*Cos(m.Heading)-(wy-m.Northing)*Sin(m.Heading);
 if(z[11]>=3) {
   double prior=filtered;
   filtered+=(e-filtered)*dt/(.3+dt);
   velocity+=((filtered-prior)/dt-velocity)*dt/(.45+dt);
   double trend=Sign(filtered)*velocity;
   double remaining=Abs(filtered)+trend*z[3];
   double urgency=Clamp((remaining-.008)/.12,0,1);
   double release=Clamp(-remaining/.08,0,1);
   double desired=Min(.35,calculated*(1+.65*urgency-(z[11]==3?.25:0)*release));
   limit+=(desired-limit)*dt/(.25+dt);
   ctrl.TargetRate=limit;
 }
 maxLimit=Max(maxLimit,limit);
 // Estimate lateral slip from the observed axle relative to no-slip towing.
 double expected=Atan2(hx-oldX,hy-oldY);
 slipEstimate+=dt/(.4+dt)*(Clamp((expected-a)*tow/dt,-.2,.2)-slipEstimate);
 oldX=ex;oldY=ny;
 if(i%5==0 && z[0]>=11){
   double X=x,Y=y,H=h,A=a,ax=ex,ay=ny,L=z[1],offset=target,delta=target-geo[idx];
   int j=idx,k=jj;
   const double step=.165;
   for(int r=0;r<Round(horizon/step);r++){
     while((X-path[j+1].Easting)*Sin(path[j+1].Heading)+(Y-path[j+1].Northing)*Cos(path[j+1].Heading)>0)j++;
     var goal=path[j+(int)Round(L*5)];
     offset+=Clamp(Clamp(geo[j]+delta,-cap,cap)-offset,-limit*step,limit*step);
     double rate=2*speed*((goal.Easting-X)*Cos(H)-(goal.Northing-Y)*Sin(H)+offset*Cos(goal.Heading-H))/(L*L);
     X+=speed*step*Sin(H+rate*step/2);Y+=speed*step*Cos(H+rate*step/2);H+=rate*step;
     double bx=X-1.8*Sin(H),by=Y-1.8*Cos(H);
     A=Atan2(bx-ax-step*slipEstimate*Cos(H),by-ay+step*slipEstimate*Sin(H));
     ax=bx-tow*Sin(A);ay=by-tow*Cos(A);
   }
   double fx=ax-.914*Sin(A),fy=ay-.914*Cos(A);
   while((fx-path[k+1].Easting)*Sin(path[k+1].Heading)+(fy-path[k+1].Northing)*Cos(path[k+1].Heading)>0)k++;
   double predicted=(fx-path[k].Easting)*Cos(path[k].Heading)-(fy-path[k].Northing)*Sin(path[k].Heading);
   demand=geo[idx]+delta-predicted*1.25;
   ctrl.Plan=delta-Clamp(predicted*1.25,-.24,.24);
 }
 if(!ctrl.TryStep(session,c,track,0,0,path,seg,x,y,h,speed,e,DateTime.UnixEpoch.AddMilliseconds(i*33),target,out target,out var preview,new Vec3(wx,wy,a)))throw new Exception();
 bool active=warning.Update(target,demand,cap,dt);
 if(active && !lastWarning){alerts++;if(firstAlert<0)firstAlert=i*dt;Console.Error.WriteLine(FormattableString.Invariant($"{line} at {i*dt:F2}s {OffsetWarning.Message(cap)}"));}
 if(active)shown+=dt;lastWarning=active;
 var p=path[idx];double lat=(x-p.Easting)*Cos(p.Heading)-(y-p.Northing)*Sin(p.Heading);
 if(t<9.6) pre=Max(pre,Abs(e)); else if(t<21) entry=Max(entry,Abs(e));
 if(t>=10 && t<60){if(Abs(target)>=cap-1e-6){hit+=dt;if(first<0)first=t;}
 maxT=Max(maxT,Abs(target));maxLat=Max(maxLat,Abs(lat));
 if(Abs(e)>peak){when=t;atPeak=target;}peak=Max(peak,Abs(e));if(t>=20)late=Max(late,Abs(e));sq+=e*e;count++;}
 if(t>=60 && t<75){last+=e*e;nx++;}
 if(t>=75){tail+=e*e;nt++;}
 if(!double.IsFinite(target)||Abs(target)>cap+1e-9||Abs(target-prev)>limit*dt+1e-8)throw new Exception();used=Max(used,Abs(target-prev)/dt);prev=target;
 if((t>21 && t<28)||(t>46 && t<58)){steady+=e*e;ns++;}
 if(t>=10 && Abs(e)>.0254){if(side!=0 && side!=Sign(e))cross++;side=Sign(e);}
 double look=z.Length>1?z[1]:5.2; var q=path[idx+(int)Round(look*5)];double right=(q.Easting-x)*Cos(h)-(q.Northing-y)*Sin(h)+target*Cos(q.Heading-h);
 right+=z[5]*Clamp((path[idx+1].Heading-path[idx].Heading)/.005,-1,1);x+=speed*dt*Sin(h);y+=speed*dt*Cos(h);yaw+=dt/(dt+(z.Length>8?z[8]:0))*(speed*2*right/(look*look)-yaw);h+=dt*yaw;
 }
 Console.WriteLine(FormattableString.Invariant($"{line} {peak/.0254:F4} {Sqrt(sq/count)/.0254:F4} {Sqrt(last/nx)/.0254:F4} {Sqrt(tail/nt)/.0254:F4} {Sqrt(steady/ns)/.0254:F4} {cross} {pre/.0254:F4} {entry/.0254:F4} {late/.0254:F4} {when} {maxLimit} {used} {Round(horizon/.165)*.165} {hit} {first} {maxT} {atPeak} {maxLat} {alerts} {shown} {firstAlert}"));
 }
 
}