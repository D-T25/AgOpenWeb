// SPDX-License-Identifier: Apache-2.0
namespace AgOpenWeb.Models.State;

/// <summary>Read-only operator display data, never used by the steering loop.</summary>
public sealed record BackingObservation(string Status, long Context, long TractorMs, long ToolMs,
    string Track, int Pass, double LineE, double LineN, double LineHeading,
    double TractorE, double TractorN, double TractorHeading, double ToolE, double ToolN,
    double ToolHeading, double Speed, bool Reverse, double Wheelbase, double RearToHitch,
    double HitchToAxle, double AxleToWork)
{
    public bool MotionPending { get; init; }
    public string TractorHeadingSource { get; init; } = "";
}
