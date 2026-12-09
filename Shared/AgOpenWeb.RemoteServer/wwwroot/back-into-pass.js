// SPDX-License-Identifier: Apache-2.0
// Independent read-only shadow planner. No reference to transport or vehicle output APIs.
(function (root) {
  'use strict';
  const rad = Math.PI / 180, wrap = h => Math.atan2(Math.sin(h), Math.cos(h));
  const cap = (x, a) => Math.max(-a, Math.min(a, x));
  const crossTolerance = .05, headingTolerance = 1.5*rad;
  function aligned(error, tractorError, tool, tractor, beta) {
    return Math.abs(error)<=crossTolerance && Math.abs(tractorError)<=crossTolerance
      && Math.abs(tool)<=headingTolerance && Math.abs(tractor)<=headingTolerance
      && Math.abs(beta)<=headingTolerance;
  }
  const sum = (a, b) => a.reduce((s, x, i) => s + x * b[i], 0);
  const trn = a => a[0].map((_, i) => a.map(row => row[i]));
  const mult = (a, b) => { const cols = trn(b); return a.map(row => cols.map(col => sum(row, col))); };
  const presets = [[[2, 18, 6], 14], [[1, 5, 5], 45]];
  const cache = new Map();

  function feedback(L, h, q, r) {
    const key = [L, h, ...q, r].join('/');
    if (cache.has(key)) return cache.get(key);
    // Discretize the reverse spatial model with a small matrix exponential.
    const F = [[0,-1,0,0],[0,0,-1/L,h/L],[0,0,1/L,-1-h/L],[0,0,0,0]];
    const eye = F.map((row, i) => row.map((_, j) => i === j ? 1 : 0));
    let term = eye, m = eye;
    for (let k=1; k<=8; k++) {
      term = mult(term, F).map(row => row.map(x => x * .1 / k));
      m = m.map((row, i) => row.map((x, j) => x + term[i][j]));
    }
    const a=m.slice(0,3).map(row=>row.slice(0,3)), b=m.slice(0,3).map(row=>[row[3]]);
    const at=trn(a), bt=trn(b), Q=a.map((row,i)=>row.map((_,j)=>i===j?q[i]:0));
    let p=Q, k=null;
    for (let i=0;i<2400;i++) {
      const pa=mult(p,a), bpa=mult(bt,pa)[0], d=mult(mult(bt,p),b)[0][0]+r;
      const apa=mult(at,pa);
      const next=Q.map((row,j)=>row.map((x,k)=>x+apa[j][k]-bpa[j]*bpa[k]/d));
      if (next.every((row,j)=>row.every((x,k)=>Math.abs(x-p[j][k])<1e-8))) {
        k=bpa.map(x=>x/d);
        break;
      }
      p=next;
    }
    if (cache.size>=16) cache.clear();
    cache.set(key,k);
    return k;
  }

  function lockPass(s, pickE, pickN) {
    const dir = Math.abs(wrap(s.tractorHeading-s.lineHeading)) <= Math.PI/2 ? s.lineHeading : s.lineHeading+Math.PI;
    const re = Math.cos(dir), rn = -Math.sin(dir);
    if (Math.abs((pickE-s.lineE)*re+(pickN-s.lineN)*rn)>4) return null;
    const de = Math.sin(dir), dn = Math.cos(dir);
    const station = (pickE-s.lineE)*de+(pickN-s.lineN)*dn;
    return {context:s.context, track:s.track, pass:s.pass, dir, re,rn,de,dn,
      e:s.lineE+station*de,n:s.lineN+station*dn,
      geometry:[s.wheelbase,s.rearToHitch,s.hitchToAxle,s.axleToWork].join('/')};
  }

  function measure(s,target) {
    const dE=s.toolE-target.e, dN=s.toolN-target.n;
    return {remaining:dE*target.de+dN*target.dn, error:dE*target.re+dN*target.rn,
      tractorError:(s.tractorE-target.e)*target.re+(s.tractorN-target.n)*target.rn,
      tool:wrap(s.toolHeading-target.dir), tractor:wrap(s.tractorHeading-target.dir),
      beta:wrap(s.tractorHeading-s.toolHeading)};
  }

  function rollout(start,s,gain,speed) {
    const L=s.hitchToAxle, h=s.rearToHitch, work=s.axleToWork, wb=s.wheelbase, d=.05;
    let I=start.tool, T=start.tractor, steer=0, command=0, peak=Math.abs(start.beta);
    let x=start.error+h*Math.sin(T)+(L-work)*Math.sin(I);
    let y=start.remaining+h*Math.cos(T)+(L-work)*Math.cos(I);
    // The two measured fixes need not exactly satisfy the model geometry.
    // Do not advertise a fit by silently throwing away this tractor discrepancy.
    const tractorResidual=Math.abs(start.tractorError-x);
    const hold=[];
    let straight=0, first=null;
    // Approximate command transfer/response and keep the driver's available
    // distance separate from virtual straightening distance.
    for (let k=0; k<Math.ceil((start.remaining+1)/(speed*d))*2; k++) {
      const X=x-h*Math.sin(T)-(L-work)*Math.sin(I);
      const rem=y-h*Math.cos(T)-(L-work)*Math.cos(I);
      const beta=wrap(T-I);
      if (Math.abs(beta)>12*rad || Math.abs(I)>17*rad || Math.abs(X)>1) return null;
      const ok=aligned(X,Math.abs(x)+tractorResidual,I,T,beta);
      straight=ok?straight+1:0;
      if (straight>=10 && first===null) first=start.remaining-rem;
      if (rem<=0) return straight>=10 && first!==null && first+.75<=start.remaining ? {first,peak,end:X,tractorEnd:x,tractorResidual} : null;
      if (k%4===0) {
        const axleError=X-work*Math.sin(I);
        hold.push({step:k+4,value:Math.atan(-wb*sum(gain,[axleError,I,beta]))});
      }
      if (hold.length && hold[0].step===k) command=hold.shift().value;
      steer+=cap((cap(command,28*rad)-steer)*d/.30,60*rad*d);
      const Td=-speed*Math.tan(steer)/wb;
      const He=-speed*Math.sin(T)-h*Math.cos(T)*Td, Hn=-speed*Math.cos(T)+h*Math.sin(T)*Td;
      const Id=(He*Math.cos(I)-Hn*Math.sin(I))/L;
      x-=speed*Math.sin(T)*d; y-=speed*Math.cos(T)*d;
      T+=Td*d; I+=Id*d;
      peak=Math.max(peak,Math.abs(wrap(T-I)));
    }
    return null;
  }

  function assess(sample,target) {
    if (!sample || sample.status !== 'ready') return {state:sample?.status||'stale'};
    if (!target) return {state:'pick'};
    if (target.context!==sample.context ||
        target.geometry!==[sample.wheelbase,sample.rearToHitch,sample.hitchToAxle,sample.axleToWork].join('/'))
      return {state:'changed'};
    const m=measure(sample,target);
    if (sample.speed>1.2) return {state:'speed',m};
    if (sample.motionPending) return {state:'direction-pending',m};
    if (sample.speed>.18 && !sample.reverse) return {state:'forward',m};
    const isAligned=aligned(m.error,m.tractorError,m.tool,m.tractor,m.beta);
    if (m.remaining<-.15) return {state:'past',m};
    if (m.remaining<=.20) return {state:isAligned?'at-mark':'not-aligned',m};
    if (Math.abs(m.beta)>8*rad || Math.abs(m.tool)>6*rad || Math.abs(m.error)>.45)
      return {state:'pull-forward',m};
    if (m.remaining>30) return {state:'too-far',m};
    if (isAligned) return {state:'lined-up',m};
    const speed=sample.reverse ? Math.max(.35,sample.speed) : .55;
    const plans=presets.map(([q,r])=> {
      const k=feedback(sample.hitchToAxle,sample.rearToHitch,q,r);
      return k && rollout(m,sample,k,speed);
    }).filter(Boolean).sort((a,b)=>a.peak-b.peak);
    return plans.length ? {state:'fit',m,plan:plans[0]} : {state:'no-room',m};
  }
  const api={lockPass,measure,assess};
  if (typeof module==='object' && module.exports) module.exports=api;
  else root.BackingShadow=api;
})(globalThis);

if (typeof document !== 'undefined') (() => {
  'use strict';
  const planner=globalThis.BackingShadow, map=globalThis.BackingMap;
  const el=id=>document.getElementById(id);
  const panel=el('backing-panel'), select=el('backing-pick'), info=el('backing-status');
  const details=el('backing-readouts');
  let active=false, run=0, sample=null, target=null, pollTimer=null, abort=null, picking=null;
  const messages={
    'pick':'Tap Set Start and mark the start of this pass.',
    'select-pass':'Open a field and select a straight AB pass.',
    'manual-only':'Disengage autosteer and exit Contour or U-turn mode.',
    'unsupported-tool':'First version: non-articulated tractor and one trailing implement.',
    'geometry':'Check your wheelbase and hitch/implement measurements.',
    'tractor-rtk':'Waiting for real RTK-fixed tractor GPS.',
    'tractor-heading':'Waiting for tractor IMU heading or configured dual heading.',
    'tractor-initialize':'Drive straight forward first so single GPS can align the IMU heading.',
    'direction-pending':'Checking travel direction. The start marker stays locked.',
    'implement-heading':'Waiting for RTK-fixed implement dual heading and configured antenna offsets.',
    'pose-mismatch':'GPS and hitch geometry disagree. Check headings and measurements.',
    'stale':'No fresh paired GPS data. Prediction paused.',
    'changed':'Field, AB reference, or tool geometry changed. Set Start again.',
    'forward':'Forward movement. Reverse preview ended.',
    'speed':'Too fast for the backing preview.',
    'pull-forward':'Outside the preview range. Pull forward and straighten up.',
    'no-room':'Not enough room to line up in the model. Pull forward and reset.',
    'too-far':'Start is outside the 30 m preview range.',
    'past':'Past the start marker. Stop backing.',
    'lined-up':'Tractor and implement are on the line. Check the marker and surroundings.',
    'fit':'The model predicts alignment for both before the marker.',
    'at-mark':'Both are on the line at the start marker. Stop backing.',
    'not-aligned':'At the marker, but the tractor and implement are not both lined up. Stop and reset.',
  };
  function draw() {
    const a=planner.assess(sample,target);
    let state=a.state;
    if (state==='forward' || state==='changed' || state==='manual-only') target=null;
    info.textContent=messages[state]||messages.stale;
    panel.dataset.state=state;
    select.disabled=!sample || sample.status!=='ready' || sample.speed>.18;
    el('backing-track').textContent=target ?
      target.track+' · Pass '+target.pass+' (locked)' :
      sample?.status==='ready' ? sample.track+' · Pass '+sample.pass : 'No pass locked';
    const src=sample?.tractorHeadingSource;
    el('backing-sensors').textContent=src==='single-imu' ? 'Tractor: single GPS + IMU · Implement: dual GPS'
      : src==='dual' ? 'Tractor and implement: dual GPS' : '';
    details.hidden=!a.m;
    if (a.m) {
      el('backing-range').textContent=fmtUnit(Math.abs(a.m.remaining),'m',1)+(a.m.remaining<0?' past':'');
      el('backing-xte').textContent=fmtUnit(Math.abs(a.m.error)*100,'cm',1)+(a.m.error<-.005?' L':a.m.error>.005?' R':'');
      el('backing-tractor-xte').textContent=fmtUnit(Math.abs(a.m.tractorError)*100,'cm',1)
        +(a.m.tractorError<-.005?' L':a.m.tractorError>.005?' R':'');
      el('backing-hitch').textContent=(a.m.beta*180/Math.PI).toFixed(1)+'°';
      el('backing-estimate').textContent=a.plan ? fmtUnit(a.plan.first,'m',1) : '—';
    }
  }
  function close() {
    active=false; run++; clearTimeout(pollTimer); abort?.abort();
    if (picking) map.cancel(picking);
    picking=null; sample=null; target=null; panel.hidden=true;
  }
  async function poll(rev) {
    const ctrl=new AbortController();
    abort=ctrl;
    const start=performance.now();
    const deadline=setTimeout(()=>ctrl.abort(),400);
    try {
      const response=await fetch('/back-into-pass/status',{signal:ctrl.signal,cache:'no-store'});
      const incoming=response.ok ? await response.json() : null;
      if (rev!==run) return;
      sample=performance.now()-start<=400 ? incoming : null;
    } catch {
      if (rev!==run) return;
      sample=null;
    } finally { clearTimeout(deadline); }
    if (rev!==run || !active) return;
    draw();
    pollTimer=setTimeout(()=>poll(rev),180);
  }
  function open() {
    if (active) { close(); return; }
    lnCloseAll();
    active=true; panel.hidden=false; draw(); poll(++run);
  }
  el('backing-open').addEventListener('click',open);
  el('backing-close').addEventListener('click',close);
  el('backing-clear').addEventListener('click',()=>{target=null;draw();});
  select.addEventListener('click',()=>{
    if (select.disabled || map.busy()) return;
    const pinned=sample;
    picking={
      hint:'Tap near the selected pass where the implement should stop. Pick while stopped.',
      onTap(e,n) {
        map.cancel(picking); picking=null;
        if (!sample || sample.status!=='ready' || sample.speed>.18 || sample.context!==pinned.context) {
          target=null; draw(); info.textContent='Start not set. Stop and select the pass again.'; return;
        }
        target=planner.lockPass(pinned,e,n); draw();
        if (!target) info.textContent='Tap closer to the selected pass.';
      },
    };
    map.begin(picking);
  });
  document.addEventListener('visibilitychange',()=>{ if(document.hidden && active) close(); });
  planner.drawMarker=(canvas)=>{
    if (!active || !target || sample?.status!=='ready' || !sample || sample.context!==target.context) return;
    const t=target, a={e:t.e-2*t.re,n:t.n-2*t.rn}, b={e:t.e+2*t.re,n:t.n+2*t.rn};
    // Crossbar and locked pass are visual only; don't modify the magenta guidance line.
    map.line(canvas,[{e:t.e-8*t.de,n:t.n-8*t.dn},{e:t.e+32*t.de,n:t.n+32*t.dn}]);
    map.line(canvas,[a,b]);
  };
})();
