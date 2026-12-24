// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0
using System;
using AgOpenWeb.Models;

namespace AgOpenWeb.Services.DraftCompensation;

/// <summary>Builds a virtual implement GNSS fix for passive-guidance simulation.</summary>
public static class SimulatedImplementGps
{
    /// <summary>Default right-side offset, large enough to make line correction visible.</summary>
    public const double DefaultDraftOffsetMeters = 0.20;

    /// <summary>
    /// Simulate an RTK-fixed dual-heading antenna. The implement working point follows the
    /// tractor with a known lateral offset; the configured antenna lever arm is then added
    /// so the normal working-point projection is exercised by Passive guidance.
    /// </summary>
    public static ImplementGpsFix Create(DateTime receivedUtc, Position tractor,
        double tractorEasting, double tractorNorthing, double antennaForeAftMeters,
        double antennaRightMeters, double draftOffsetMeters = DefaultDraftOffsetMeters,
        double? toolHeadingRadians = null)
    {
        if (!double.IsFinite(tractor.Heading) || !double.IsFinite(tractor.Speed)
            || !double.IsFinite(tractorEasting) || !double.IsFinite(tractorNorthing)
            || !double.IsFinite(antennaForeAftMeters) || !double.IsFinite(antennaRightMeters)
            || !double.IsFinite(draftOffsetMeters))
            throw new ArgumentOutOfRangeException(nameof(tractor), "Simulator GPS inputs must be finite.");

        double heading = toolHeadingRadians ?? tractor.Heading * (Math.PI / 180.0);
        double sin = Math.Sin(heading);
        double cos = Math.Cos(heading);

        // AgOpenWeb's signed pass error is positive on the right. In the local frame,
        // implement-right is (cos heading, -sin heading).
        double workEast = tractorEasting + draftOffsetMeters * cos;
        double workNorth = tractorNorthing - draftOffsetMeters * sin;

        // Invert ImplementWorkingPoint.TryProject: antenna = working point + its
        // forward/right lever arm. Simulated roll is level, so antenna height adds no
        // horizontal displacement and is correctly removed by the normal projector.
        double antennaEast = workEast + antennaForeAftMeters * sin + antennaRightMeters * cos;
        double antennaNorth = workNorth + antennaForeAftMeters * cos - antennaRightMeters * sin;

        return new ImplementGpsFix(DateTime.SpecifyKind(receivedUtc, DateTimeKind.Utc),
            tractor.Latitude, tractor.Longitude, FixQuality: 4,
            SpeedMetersPerSecond: Math.Abs(tractor.Speed), HeadingDegrees: toolHeadingRadians.HasValue ? heading * (180 / Math.PI) : tractor.Heading,
            RollDegrees: 0, HasDualHeading: true,
            LocalEastingMeters: antennaEast, LocalNorthingMeters: antennaNorth);
    }
}
