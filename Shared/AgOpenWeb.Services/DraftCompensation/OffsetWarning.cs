// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0
namespace AgOpenWeb.Services.DraftCompensation;

internal sealed class OffsetWarning
{
    int side;
    double held, clear;
    public bool Active { get; private set; }
    public bool Update(double target, double demand, double cap, double dt)
    {
        if (!double.IsFinite(target+demand+cap+dt) || cap<=0 || dt<=0 || dt>.5)
        { side=0; held=clear=0; return Active=false; }
        int direction=Math.Sign(target);
        if(direction!=side) { held=clear=0; Active=false; side=direction; }
        bool limited=Math.Abs(target)>=cap-1e-6 && direction*demand>cap+.01;
        held=limited ? held+dt : 0;
        clear=limited ? 0 : clear+dt;
        if(held>=1) Active=true;
        if(clear>=.5) Active=false;
        return Active;
    }
    internal void Reset() { side = 0; held = clear = 0; Active = false; }
}
