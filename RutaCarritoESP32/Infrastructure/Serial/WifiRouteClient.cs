using System.Net.Sockets;
using System.Text;
using RutaCarritoESP32.Domain.Models;

namespace RutaCarritoESP32.Infrastructure.Serial;

public sealed class WifiRouteClient : IDisposable
{
    private TcpClient? _tcpClient;
    private NetworkStream? _stream;

    public bool IsConnected => _tcpClient is { Connected: true };

    public void Connect(string ipAddress, int port = 8080)
    {
        if (string.IsNullOrWhiteSpace(ipAddress))
        {
            throw new ArgumentException("La dirección IP es obligatoria.", nameof(ipAddress));
        }

        Disconnect();

        _tcpClient = new TcpClient();
        // Conexión con un timeout corto de 3 segundos para no congelar la UI
        var result = _tcpClient.BeginConnect(ipAddress, port, null, null);
        var success = result.AsyncWaitHandle.WaitOne(TimeSpan.FromSeconds(3));

        if (!success)
        {
            _tcpClient.Close();
            throw new TimeoutException("Tiempo de espera agotado buscando al carrito en la red Wi-Fi.");
        }

        _tcpClient.EndConnect(result);
        _stream = _tcpClient.GetStream();
    }

    public void SendRoute(IReadOnlyList<RouteSegment> segments)
    {
        if (!IsConnected || _stream == null)
        {
            throw new InvalidOperationException("No hay conexión Wi-Fi activa con el carrito.");
        }

        if (segments.Count == 0)
        {
            throw new InvalidOperationException("No hay segmentos válidos para enviar.");
        }

        string frame = RouteCommandSerializer.Serialize(segments) + "\n";
        byte[] data = Encoding.UTF8.GetBytes(frame);
        _stream.Write(data, 0, data.Length);
        _stream.Flush();
    }

    public void Disconnect()
    {
        _stream?.Close();
        _stream?.Dispose();
        _stream = null;

        _tcpClient?.Close();
        _tcpClient?.Dispose();
        _tcpClient = null;
    }

    public void Dispose()
    {
        Disconnect();
    }
}
