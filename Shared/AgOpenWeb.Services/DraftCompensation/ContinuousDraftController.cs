// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0
using System;

namespace AgOpenWeb.Services.DraftCompensation;

/// <summary>
/// Independently implemented continuous PI-D line correction driven by implement
/// cross-track error. Positive error is to the right of the pass; negative output
/// moves the guidance line left under AgOpenWeb's signed offset convention.
/// </summary>
public sealed class ContinuousDraftController
{
    private const double ErrorFilterSeconds = 0.5;
    private const double RateFilterSeconds = 1.0;
    private const double SlewMetersPerSecond = 0.20;

    private DateTime _lastSampleUtc;
    private double _filteredError;
    private double _filteredRate;
    private double _persistentError;
    private double _bias;
    private double _appliedOffset;

    public double BiasMeters => _bias;
    public double FilteredErrorMeters => _filteredError;
    public double AppliedOffsetMeters => _appliedOffset;

    public void Reset()
    {
        _lastSampleUtc = default;
        _filteredError = 0;
        _filteredRate = 0;
        _persistentError = 0;
        _bias = 0;
        _appliedOffset = 0;
    }

    /// <summary>Update the correction from a fresh implement GPS cross-track sample.</summary>
    public double Update(DateTime sampleUtc, double errorMeters, double responseSeconds,
        double maximumOffsetMeters, bool eligible)
    {
        if (!eligible || sampleUtc == default || !Finite(errorMeters)
            || !Finite(responseSeconds) || !Finite(maximumOffsetMeters)
            || maximumOffsetMeters <= 0)
        {
            Reset();
            return 0;
        }

        double limit = Clamp(maximumOffsetMeters, 0.1, 3.0);
        double dt = _lastSampleUtc == default ? 0 : (sampleUtc - _lastSampleUtc).TotalSeconds;
        if (dt < 0 || dt > 2.0)
        {
            Reset();
            dt = 0;
        }

        if (_lastSampleUtc == default)
        {
            _filteredError = errorMeters;
            _lastSampleUtc = sampleUtc;
        }
        else if (dt > 0)
        {
            double prior = _filteredError;
            _filteredError += (errorMeters - _filteredError) * dt / (ErrorFilterSeconds + dt);
            double observedRate = (_filteredError - prior) / dt;
            _filteredRate += (observedRate - _filteredRate) * dt / (RateFilterSeconds + dt);
            _lastSampleUtc = sampleUtc;
        }

        if (dt <= 0) return _appliedOffset;

        double tau = Clamp(responseSeconds, 1.0, 12.0);
        double kp = 0.8;
        double kd = 0.6 * tau;
        // Smoothly reduce gain around the receiver's noise floor instead of toggling
        // between tracking and a latched mode. Large errors retain full feedback.
        double proportional = -kp * AttenuateNoise(_filteredError, 0.02);
        double damping = -kd * AttenuateNoise(Clamp(_filteredRate, -0.5, 0.5), 0.012);
        double demand = _bias + proportional + damping;

        // A second low-pass checks that the residual has a durable sign. Ramp the bias
        // learning gain continuously on real departures; don't accelerate on a spike
        // or immediately after the residual crosses through zero.
        _persistentError += (_filteredError - _persistentError) * dt / (0.9 + dt);
        double agreedResidual = Math.Sign(_filteredError) == Math.Sign(_persistentError)
            ? Math.Min(Math.Abs(_filteredError), Math.Abs(_persistentError)) : 0;
        double acceleration = 1 + 1.8 * Clamp((agreedResidual - 0.022) / 0.10, 0, 1);
        double integrand = Math.Abs(_filteredError) < 0.005 ? 0 : _filteredError;
        double biasStep = -kp / (2.0 * tau) * Clamp(integrand, -0.25, 0.25) * dt * acceleration;
        // A bias with the same sign as the residual is pulling toward the error.
        // Let it decay during sustained reversal instead of waiting for the
        // integrator alone to undo it. Keep the learned offset when centered.
        if (_bias * _filteredError > 0)
        {
            double outwardRate = Math.Sign(_filteredError) * _filteredRate;
            double trendWeight = Clamp((outwardRate + 0.012) / 0.024, 0, 1);
            // A slow fix stream gets less extra response to a noisy rate estimate.
            double sampleWeight = Clamp((0.55 - dt) / 0.30, 0.30, 1);
            double errorWeight = Clamp((agreedResidual - 0.018) / 0.07, 0, 1);
            biasStep -= _bias * Math.Min(1, 0.30 * trendWeight * sampleWeight * dt * errorWeight);
        }
        bool saturatedAndPushingOut = (demand <= -limit && biasStep < 0)
            || (demand >= limit && biasStep > 0);
        if (!saturatedAndPushingOut)
            _bias = Clamp(_bias + biasStep, -2.0 * limit, 2.0 * limit);

        double target = Clamp(_bias + proportional + damping, -limit, limit);
        double maximumStep = SlewMetersPerSecond * dt;
        _appliedOffset += Clamp(target - _appliedOffset, -maximumStep, maximumStep);
        _appliedOffset = Clamp(_appliedOffset, -limit, limit);
        return _appliedOffset;
    }

    private static double AttenuateNoise(double value, double noise)
    {
        double ratio = Math.Abs(value) / noise;
        return value * (1 - 1 / (1 + ratio * ratio));
    }

    private static double Clamp(double value, double minimum, double maximum)
        => Math.Max(minimum, Math.Min(maximum, value));

    private static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
}
