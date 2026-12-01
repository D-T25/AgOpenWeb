// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
//
// Licensed under GNU GPL v3. See LICENSE.md.

using System;
using System.Threading;
using AgOpenWeb.Models.Pipeline;

namespace AgOpenWeb.Services.Pipeline;

/// <summary>
/// Lock-free implementation of <see cref="IPipelineIntents"/>.
/// Intent slots are int-encoded so every operation is a single
/// <see cref="Interlocked.Exchange(ref int, int)"/> — no boxing, no locks,
/// no waits. Registered as a singleton so UI commands and the cycle worker
/// share the same instance.
/// </summary>
public sealed class PipelineIntents : IPipelineIntents
{
    // Sentinel-encoded last-wins slot: 0 = no request, 1 = left, 2 = right.
    private int _manualYouTurn;

    // 0 = no request, 1 = clear pending.
    private int _clearYouTurn;

    // Sentinel-encoded last-wins snap slot: 0 = no request, 1 = left, 2 = right.
    private int _snap;

    // Accumulating nudge delta stored as double bit pattern so we can use
    // Interlocked on the 64-bit representation. A CAS loop handles the
    // read-modify-write for addition; drain uses Exchange(0) which matches
    // 0.0's bit pattern.
    private long _nudgeAccumulatorBits;

    // 0 = no request, 1 = reset pending. Reset always wins over accumulated
    // nudge in the same tick (see Drain).
    private int _resetNudge;

    public void RequestManualYouTurn(bool turnLeft)
    {
        Interlocked.Exchange(ref _manualYouTurn, turnLeft ? 1 : 2);
    }

    public void RequestClearYouTurn()
    {
        Interlocked.Exchange(ref _clearYouTurn, 1);
    }

    public void RequestGuidanceSnap(bool left)
    {
        Interlocked.Exchange(ref _snap, left ? 1 : 2);
    }

    public void RequestGuidanceNudge(double deltaMeters)
    {
        long currentBits, nextBits;
        do
        {
            currentBits = Interlocked.Read(ref _nudgeAccumulatorBits);
            double current = BitConverter.Int64BitsToDouble(currentBits);
            double next = current + deltaMeters;
            nextBits = BitConverter.DoubleToInt64Bits(next);
        }
        while (Interlocked.CompareExchange(ref _nudgeAccumulatorBits, nextBits, currentBits) != currentBits);
    }

    public void RequestGuidanceResetNudge()
    {
        Interlocked.Exchange(ref _resetNudge, 1);
    }

    private int _passiveRequest;
    private int _toolGpsSimulation;
    private long _passiveDraftBits=BitConverter.DoubleToInt64Bits(double.NaN);
    private long _passiveNoiseBits=BitConverter.DoubleToInt64Bits(double.NaN);
    public void RequestPassiveSimulationDraft(double meters)
    {if(double.IsFinite(meters))Interlocked.Exchange(ref _passiveDraftBits,BitConverter.DoubleToInt64Bits(Math.Clamp(meters,-2,2)));}
    public void RequestPassiveSimulationNoise(double meters)
    {if(double.IsFinite(meters))Interlocked.Exchange(ref _passiveNoiseBits,BitConverter.DoubleToInt64Bits(Math.Clamp(meters,0,.05)));}
    private static double? TakeDouble(ref long bits)
    {double value=BitConverter.Int64BitsToDouble(Interlocked.Exchange(ref bits,BitConverter.DoubleToInt64Bits(double.NaN)));return double.IsFinite(value)?value:null;}

    public void RequestToolGpsSimulation(bool enabled) => Interlocked.Exchange(ref _toolGpsSimulation,enabled?1:2);
    public void RequestPassiveGuidance(bool requested) => Interlocked.Exchange(ref _passiveRequest,requested?1:2);
    public PipelineIntentBatch Drain()
    {
        int manual = Interlocked.Exchange(ref _manualYouTurn, 0);
        int clear = Interlocked.Exchange(ref _clearYouTurn, 0);
        int snap = Interlocked.Exchange(ref _snap, 0);
        long nudgeBits = Interlocked.Exchange(ref _nudgeAccumulatorBits, 0);
        int resetNudge = Interlocked.Exchange(ref _resetNudge, 0);

        bool? manualYouTurn = manual switch
        {
            1 => true,
            2 => false,
            _ => null,
        };

        bool? guidanceSnap = snap switch
        {
            1 => true,
            2 => false,
            _ => null,
        };

        return new PipelineIntentBatch
        {
            PassiveSimulationDraft=TakeDouble(ref _passiveDraftBits),
            PassiveSimulationNoise=TakeDouble(ref _passiveNoiseBits),
            ToolGpsSimulation = Interlocked.Exchange(ref _toolGpsSimulation,0) switch {1=>true,2=>false,_=>(bool?)null},
            PassiveRequested = Interlocked.Exchange(ref _passiveRequest,0) switch {1=>true,2=>false,_=>(bool?)null},
            ManualYouTurn = manualYouTurn,
            ClearYouTurn = clear == 1,
            GuidanceSnap = guidanceSnap,
            GuidanceNudgeMeters = BitConverter.Int64BitsToDouble(nudgeBits),
            GuidanceResetNudge = resetNudge == 1,
        };
    }
}
