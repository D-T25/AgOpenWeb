// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Threading;
using System.Threading.Tasks;

namespace AgOpenWeb.Services.DraftCompensation;

public sealed record ImplementGpsFix(DateTime ReceivedUtc, double Latitude, double Longitude,
    int FixQuality, double SpeedMetersPerSecond, double? HeadingDegrees, double? RollDegrees,
    bool HasDualHeading, double? LocalEastingMeters = null, double? LocalNorthingMeters = null);

/// <summary>Accepts implement AiO and UM982 NMEA streams over UDP.</summary>
public sealed class ImplementGpsUdpReceiver : IDisposable
{
    public const int DefaultPort = 19999;

    /// <summary>Recognizes the UM982/Bynav single-sentence KSXT fix so a shared UDP 9999
    /// stream can keep it separate from tractor GPS.</summary>
    public static bool IsImplementSentence(ReadOnlySpan<byte> sentence)
    {
        int comma = sentence.IndexOf((byte)',');
        if (comma < 0 || sentence.Length < 2 || sentence[0] != (byte)'$') return false;
        var identifier = sentence[..comma];
        return identifier.SequenceEqual("$KSXT"u8);
    }

    /// <summary>True only when every NMEA line is a UM982/Bynav KSXT fix. Used to keep its
    /// IP from taking over the tractor's RTCM return path.</summary>
    public static bool IsImplementDatagram(ReadOnlySpan<byte> datagram)
    {
        bool found = false;
        int position = 0;
        while (position < datagram.Length)
        {
            while (position < datagram.Length && (datagram[position] == (byte)'\r' || datagram[position] == (byte)'\n'))
                position++;
            if (position >= datagram.Length) break;
            if (datagram[position] != (byte)'$') return false;
            int start = position++;
            while (position < datagram.Length && datagram[position] != (byte)'\r'
                && datagram[position] != (byte)'\n' && datagram[position] != (byte)'$') position++;
            if (!IsImplementSentence(datagram[start..position])) return false;
            found = true;
        }
        return found;
    }

    private sealed class StandardEpoch
    {
        public int Utc;
        public long Sequence;
        public double Latitude, Longitude;
        public int Quality;
        public double Speed;
        public bool HasSpeed, HasHeading, Emitted;
        public double? Heading, Roll;
    }

    private readonly object _gate = new();
    private UdpClient? _socket;
    private CancellationTokenSource? _stop;
    private ImplementGpsFix? _latestFix;
    private readonly Dictionary<int, StandardEpoch> _standardEpochs = new();
    private (double Speed, bool HasValue) _pendingVtg;
    private long _epochSequence;

    public ImplementGpsFix? LatestFix => Volatile.Read(ref _latestFix);
    public string StartupError { get; private set; } = string.Empty;

    /// <summary>Supply an already-projected synthetic fix from the built-in simulator.</summary>
    public void ProcessSimulatedFix(ImplementGpsFix fix)
    {
        if (fix.LocalEastingMeters is not double east || !double.IsFinite(east)
            || fix.LocalNorthingMeters is not double north || !double.IsFinite(north))
            throw new ArgumentException("A simulated implement fix requires finite local coordinates.", nameof(fix));
        Volatile.Write(ref _latestFix, fix);
    }

    public void Start(int port = DefaultPort)
    {
        lock (_gate)
        {
            if (_socket != null) return;
            try
            {
                _socket = new UdpClient(new IPEndPoint(IPAddress.Any, port));
                _stop = new CancellationTokenSource();
                StartupError = string.Empty;
                _ = ReadLoop(_socket, _stop.Token);
            }
            catch (SocketException ex)
            {
                StartupError = $"Implement GPS UDP port {port} is unavailable ({ex.SocketErrorCode}).";
                _socket?.Dispose();
                _socket = null;
                _stop?.Dispose();
                _stop = null;
            }
        }
    }

    private async Task ReadLoop(UdpClient socket, CancellationToken cancellationToken)
    {
        try
        {
            while (!cancellationToken.IsCancellationRequested)
            {
                var packet = await socket.ReceiveAsync(cancellationToken).ConfigureAwait(false);
                ProcessDatagram(packet.Buffer, DateTime.UtcNow);
            }
        }
        catch (OperationCanceledException) { }
        catch (ObjectDisposedException) { }
        catch (SocketException) when (cancellationToken.IsCancellationRequested) { }
    }

    public void ProcessDatagram(ReadOnlySpan<byte> packet, DateTime receivedUtc)
    {
        string text = Encoding.ASCII.GetString(packet);
        lock (_gate)
        {
            foreach (string row in text.Split(new[] { '\r', '\n' }, StringSplitOptions.RemoveEmptyEntries))
            {
                if (TryDecode(row.Trim(), receivedUtc, out var fix) && fix != null)
                    Volatile.Write(ref _latestFix, fix);
                else if (TryDecodeStandard(row.Trim(), receivedUtc, out fix) && fix != null)
                    Volatile.Write(ref _latestFix, fix);
            }
        }
    }

    public static bool TryDecode(string sentence, DateTime receivedUtc, out ImplementGpsFix? fix)
    {
        fix = null;
        int star = sentence.IndexOf('*');
        if (star < 2 || star + 2 >= sentence.Length || sentence[0] != '$') return false;
        if (!HasValidChecksum(sentence, star)) return false;

        string[] fields = sentence[..star].Split(',');
        if (fields[0] == "$KSXT") return TryDecodeKsxt(fields, receivedUtc, out fix);
        if (fields.Length < 15 || (fields[0] != "$PANDA" && fields[0] != "$PAOGI")) return false;
        if (!ReadNumber(fields, 2, out double latRaw) || !ReadNumber(fields, 4, out double lonRaw)
            || !ReadNumber(fields, 6, out double qualityRaw) || !ReadNumber(fields, 11, out double speedKnots))
            return false;
        if (!ParseDdmm(latRaw, 90, out double latitude) || !ParseDdmm(lonRaw, 180, out double longitude))
            return false;

        if (fields[3] == "S") latitude = -latitude;
        else if (fields[3] != "N") return false;
        if (fields[5] == "W") longitude = -longitude;
        else if (fields[5] != "E") return false;
        if (qualityRaw != Math.Truncate(qualityRaw) || Math.Abs(speedKnots) > 100) return false;

        int quality = (int)qualityRaw;
        if (quality < 1 || quality > 8) return false;

        bool dual = fields[0] == "$PAOGI";
        double? heading = null;
        if (ReadNumber(fields, 12, out double rawHeading))
        {
            if (dual && rawHeading >= 0 && rawHeading <= 360) heading = rawHeading;
            else if (!dual && rawHeading != 65535 && rawHeading >= 0 && rawHeading <= 3600)
                heading = rawHeading / 10.0;
        }

        double? roll = null;
        if (ReadNumber(fields, 13, out double rawRoll))
        {
            double degrees = dual ? rawRoll : rawRoll / 10.0;
            if (Math.Abs(degrees) <= 90) roll = degrees;
        }

        fix = new ImplementGpsFix(DateTime.SpecifyKind(receivedUtc, DateTimeKind.Utc), latitude, longitude,
            quality, speedKnots * 0.514444, heading, roll, dual);
        return true;
    }

    private static bool TryDecodeKsxt(string[] fields, DateTime receivedUtc, out ImplementGpsFix? fix)
    {
        fix = null;
        // UM982/Bynav KSXT: time, longitude, latitude, altitude, heading, baseline
        // pitch, ... speed (km/h), ..., position type, heading type.
        if (fields.Length < 14 || string.IsNullOrWhiteSpace(fields[1])
            || !ReadNumber(fields, 2, out double longitude)
            || !ReadNumber(fields, 3, out double latitude)
            || !ReadNumber(fields, 5, out double rawHeading)
            || !ReadNumber(fields, 10, out double positionType)
            || !ReadNumber(fields, 11, out double headingType)
            || positionType != Math.Truncate(positionType) || headingType != Math.Truncate(headingType)
            || Math.Abs(latitude) > 90 || Math.Abs(longitude) > 180
            || rawHeading < 0 || rawHeading > 360) return false;

        int quality = (int)positionType switch { 3 => 4, 2 => 5, 1 => 1, _ => 0 };
        if (quality == 0) return false;
        double? roll = null;
        if ((int)headingType == 3 && ReadNumber(fields, 6, out double rawRoll) && Math.Abs(rawRoll) <= 90)
            roll = rawRoll;
        double speed = 0;
        if (ReadNumber(fields, 8, out double kmh))
        {
            if (Math.Abs(kmh) > 400) return false;
            speed = kmh / 3.6;
        }
        fix = new ImplementGpsFix(DateTime.SpecifyKind(receivedUtc, DateTimeKind.Utc), latitude,
            longitude, quality, speed, rawHeading, roll, HasDualHeading: true);
        return true;
    }

    private bool TryDecodeStandard(string sentence, DateTime receivedUtc, out ImplementGpsFix? fix)
    {
        fix = null;
        int star = sentence.IndexOf('*');
        if (star < 2 || !HasValidChecksum(sentence, star)) return false;
        string[] fields = sentence[..star].Split(',');
        if (fields.Length == 0) return false;
        string type = fields[0].Length >= 6 ? fields[0][^3..] : string.Empty;

        if (type is "GGA" or "GNS")
        {
            if (fields.Length < 10 || !TryUtc(fields[1], out int utc)
                || !ReadNumber(fields, 2, out double latRaw) || !ParseDdmm(latRaw, 90, out double lat)
                || !ReadNumber(fields, 4, out double lonRaw) || !ParseDdmm(lonRaw, 180, out double lon)) return false;
            if (fields[3] == "S") lat = -lat; else if (fields[3] != "N") return false;
            if (fields[5] == "W") lon = -lon; else if (fields[5] != "E") return false;
            int quality;
            if (type == "GGA")
            {
                if (!ReadNumber(fields, 6, out double q) || q != Math.Truncate(q)) return false;
                quality = (int)q;
            }
            else
            {
                quality = 0;
                foreach (char mode in fields[6])
                    quality = Math.Max(quality, mode switch { 'R' => 4, 'F' => 5, 'D' or 'P' => 2, 'A' => 1, _ => 0 });
            }
            var epoch = GetEpoch(utc);
            epoch.Utc = utc; epoch.Latitude = lat; epoch.Longitude = lon; epoch.Quality = quality;
            TryComplete(epoch, receivedUtc, out fix);
            return true;
        }

        if (type == "VTG")
        {
            double speed;
            if (ReadNumber(fields, 7, out double kmh)) speed = kmh / 3.6;
            else if (ReadNumber(fields, 5, out double knots)) speed = knots * 0.514444;
            else return false;
            StandardEpoch? target = null;
            foreach (var candidate in _standardEpochs.Values)
                if (!candidate.HasSpeed && (target == null || candidate.Sequence > target.Sequence)) target = candidate;
            if (target == null) _pendingVtg = (speed, true);
            else { target.Speed = speed; target.HasSpeed = true; TryComplete(target, receivedUtc, out fix); }
            return true;
        }

        if (type == "HPR")
        {
            if (fields.Length < 6 || !TryUtc(fields[1], out int utc)
                || !ReadNumber(fields, 5, out double qf)) return false;
            var epoch = GetEpoch(utc);
            if ((qf == 4 || qf == 5) && ReadNumber(fields, 2, out double heading)
                && heading >= 0 && heading <= 360)
            {
                epoch.Heading = heading;
                epoch.HasHeading = true;
                if (qf == 4 && ReadNumber(fields, 3, out double roll) && Math.Abs(roll) <= 90)
                    epoch.Roll = roll;
            }
            TryComplete(epoch, receivedUtc, out fix);
            return true;
        }
        return false;
    }

    private StandardEpoch GetEpoch(int utc)
    {
        if (!_standardEpochs.TryGetValue(utc, out var epoch))
        {
            epoch = new StandardEpoch { Utc = utc, Sequence = ++_epochSequence };
            _standardEpochs[utc] = epoch;
            if (_pendingVtg.HasValue)
            {
                epoch.Speed = _pendingVtg.Speed;
                epoch.HasSpeed = true;
                _pendingVtg = default;
            }
            if (_standardEpochs.Count > 8)
            {
                int oldest = 0;
                long sequence = long.MaxValue;
                foreach (var pair in _standardEpochs)
                    if (pair.Value.Sequence < sequence) { oldest = pair.Key; sequence = pair.Value.Sequence; }
                _standardEpochs.Remove(oldest);
            }
        }
        return epoch;
    }

    private static void TryComplete(StandardEpoch epoch, DateTime receivedUtc, out ImplementGpsFix? fix)
    {
        fix = null;
        if (epoch.Emitted || !epoch.HasSpeed || !epoch.HasHeading) return;
        epoch.Emitted = true;
        fix = new ImplementGpsFix(DateTime.SpecifyKind(receivedUtc, DateTimeKind.Utc), epoch.Latitude,
            epoch.Longitude, epoch.Quality, epoch.Speed, epoch.Heading, epoch.Roll, HasDualHeading: true);
    }

    private static bool HasValidChecksum(string sentence, int star)
    {
        if (star + 2 >= sentence.Length || !int.TryParse(sentence.AsSpan(star + 1, 2),
                NumberStyles.HexNumber, CultureInfo.InvariantCulture, out int receivedCheck)) return false;
        int check = 0;
        for (int i = 1; i < star; i++) check ^= sentence[i];
        return check == receivedCheck;
    }

    private static bool TryUtc(string text, out int utc)
    {
        utc = 0;
        if (!double.TryParse(text, NumberStyles.Float, CultureInfo.InvariantCulture, out double value)
            || !double.IsFinite(value) || value < 0) return false;
        utc = (int)Math.Round(value * 100, MidpointRounding.AwayFromZero);
        return true;
    }

    private static bool ReadNumber(string[] fields, int index, out double number)
    {
        number = 0;
        return index < fields.Length && double.TryParse(fields[index], NumberStyles.Float,
            CultureInfo.InvariantCulture, out number) && double.IsFinite(number);
    }

    private static bool ParseDdmm(double value, double maxDegrees, out double degrees)
    {
        degrees = 0;
        if (!double.IsFinite(value) || value < 0) return false;
        double integral = Math.Floor(value / 100.0);
        double minutes = value - integral * 100.0;
        if (minutes >= 60 || integral > maxDegrees || (integral == maxDegrees && minutes > 0)) return false;
        degrees = integral + minutes / 60.0;
        return true;
    }

    public void Stop()
    {
        lock (_gate)
        {
            _stop?.Cancel();
            _socket?.Dispose();
            _socket = null;
            _stop?.Dispose();
            _stop = null;
            Volatile.Write(ref _latestFix, null);
            _standardEpochs.Clear();
            _pendingVtg = default;
            _epochSequence = 0;
        }
    }

    public void Dispose() => Stop();
}
