// SPDX-License-Identifier: Apache-2.0
using System;
using System.Globalization;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Threading;
using System.Threading.Tasks;

namespace AgOpenWeb.Services.DraftCompensation;

public sealed record ImplementGpsFix(DateTime ReceivedUtc, double Latitude, double Longitude,
    int FixQuality, double SpeedMetersPerSecond, double? HeadingDegrees, double? RollDegrees,
    bool HasDualHeading);

/// <summary>Accepts the implement's AgOpenGPS PANDA/PAOGI NMEA stream over UDP.</summary>
public sealed class ImplementGpsUdpReceiver : IDisposable
{
    public const int DefaultPort = 19999;

    private readonly object _gate = new();
    private UdpClient? _socket;
    private CancellationTokenSource? _stop;
    private ImplementGpsFix? _latestFix;

    public ImplementGpsFix? LatestFix => Volatile.Read(ref _latestFix);
    public string StartupError { get; private set; } = string.Empty;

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
        foreach (string row in text.Split(new[] { '\r', '\n' }, StringSplitOptions.RemoveEmptyEntries))
        {
            if (TryDecode(row.Trim(), receivedUtc, out var fix) && fix != null)
                Volatile.Write(ref _latestFix, fix);
        }
    }

    public static bool TryDecode(string sentence, DateTime receivedUtc, out ImplementGpsFix? fix)
    {
        fix = null;
        int star = sentence.IndexOf('*');
        if (star < 2 || star + 2 >= sentence.Length || sentence[0] != '$') return false;

        int check = 0;
        for (int i = 1; i < star; i++) check ^= sentence[i];
        if (!int.TryParse(sentence.AsSpan(star + 1, 2), NumberStyles.HexNumber,
                CultureInfo.InvariantCulture, out int receivedCheck) || check != receivedCheck)
            return false;

        string[] fields = sentence[..star].Split(',');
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
        }
    }

    public void Dispose() => Stop();
}
