using System.Drawing;
using System.Drawing.Drawing2D;
using RutaCarritoESP32.Application.Geometry;
using RutaCarritoESP32.Domain.Models;
using RutaCarritoESP32.Infrastructure.Serial;
using RutaCarritoESP32.UI.Theming;

namespace RutaCarritoESP32;

public partial class Form1 : Form
{
    private const float DrawInputThresholdPx = 2.5f;
    private const float PlannerPixelsPerCm = 10f;

    private readonly PathPlanner _pathPlanner = new(PlannerPixelsPerCm);
    private readonly WifiRouteClient _wifiClient = new();
    private readonly System.Windows.Forms.Timer _telemetryTimer = new() { Interval = 150 };
    private readonly List<PointF> _rawPath = new();

    private PathPlan _plan = new(Array.Empty<PointF>(), Array.Empty<RouteSegment>(), 0f);
    private bool _isDrawing;
    private bool _hasCartTelemetry;

    public Form1()
    {
        InitializeComponent();
        DoubleBuffered = true;
        picLienzo.Paint += picLienzo_Paint;
        FormClosing += Form1_FormClosing;
        _telemetryTimer.Tick += TelemetryTimer_Tick;
    }

    private void Form1_Load(object sender, EventArgs e)
    {
        ApplyFluentTheme();
        LoadIpAddresses();
        UpdateDistance();
        SetStatus("Estado: Listo para dibujar", FluentPalette.TextSecondary);
    }

    private void picLienzo_MouseDown(object sender, MouseEventArgs e)
    {
        if (e.Button != MouseButtons.Left) return;

        _isDrawing = true;
        _rawPath.Clear();
        _rawPath.Add(e.Location);
        RebuildPlan();
    }

    private void picLienzo_MouseMove(object sender, MouseEventArgs e)
    {
        if (!_isDrawing) return;

        PointF point = e.Location;
        if (_rawPath.Count > 0 && Distance(_rawPath[^1], point) < DrawInputThresholdPx)
        {
            return;
        }

        _rawPath.Add(point);
        RebuildPlan();
    }

    private void picLienzo_MouseUp(object sender, MouseEventArgs e)
    {
        if (!_isDrawing) return;

        _isDrawing = false;
        RebuildPlan();
        SetStatus("Estado: Trayectoria lista", FluentPalette.Success);
    }

    private void btnConector_Click(object sender, EventArgs e)
    {
        try
        {
            if (string.IsNullOrWhiteSpace(cmbPuertos.Text))
            {
                MessageBox.Show("Introduce una dirección IP válida para continuar.", "IP requerida", MessageBoxButtons.OK, MessageBoxIcon.Information);
                return;
            }

            _wifiClient.Connect(cmbPuertos.Text);
            _telemetryTimer.Start();
            SetStatus("Estado: Wi-Fi Conectado", FluentPalette.Success);
        }
        catch (Exception ex)
        {
            MessageBox.Show($"No se pudo conectar al carrito en la IP seleccionada.\n\nDetalle: {ex.Message}", "Error de conexión", MessageBoxButtons.OK, MessageBoxIcon.Error);
            SetStatus("Estado: Error de conexión", Color.Firebrick);
        }
    }

    private void btnEnviar_Click(object sender, EventArgs e)
    {
        if (!_wifiClient.IsConnected)
        {
            MessageBox.Show("Primero conecta el Wi-Fi del carrito.", "Conexión requerida", MessageBoxButtons.OK, MessageBoxIcon.Warning);
            return;
        }

        if (_plan.Segments.Count == 0)
        {
            MessageBox.Show("Dibuja una trayectoria válida antes de enviarla.", "Ruta requerida", MessageBoxButtons.OK, MessageBoxIcon.Information);
            return;
        }

        try
        {
            _wifiClient.SendRoute(_plan.Segments);
            SetStatus($"Estado: Ruta enviada ({_plan.Segments.Count} segmentos)", FluentPalette.AccentPrimary);
            txtLogDetallado.Text = BuildTelemetryText(
                ">>> ENVIADO CON EXITO VIA WI-FI <<<",
                $">>> IP: {cmbPuertos.Text}:8080",
                ">>> ESPERANDO EJECUCION DEL CARRITO...");
        }
        catch (Exception ex)
        {
            MessageBox.Show($"No se pudo enviar la ruta.\n\nDetalle: {ex.Message}", "Error de envío", MessageBoxButtons.OK, MessageBoxIcon.Error);
            SetStatus("Estado: Error al enviar", Color.Firebrick);
        }
    }

    private void btnLimpiar_Click(object sender, EventArgs e)
    {
        _rawPath.Clear();
        RebuildPlan();
        SetStatus("Estado: Lienzo limpio", FluentPalette.TextSecondary);
    }

    private void Form1_FormClosing(object? sender, FormClosingEventArgs e)
    {
        _telemetryTimer.Stop();
        _wifiClient.Dispose();
    }

    private void TelemetryTimer_Tick(object? sender, EventArgs e)
    {
        IReadOnlyList<string> lines = _wifiClient.ReadTelemetryLines();
        if (lines.Count == 0)
        {
            return;
        }

        AppendCartTelemetry(lines);
    }

    private void picLienzo_Paint(object? sender, PaintEventArgs e)
    {
        e.Graphics.SmoothingMode = SmoothingMode.AntiAlias;
        e.Graphics.Clear(FluentPalette.Surface);

        if (_plan.SmoothedPath.Count > 1)
        {
            using Pen pathPen = new(FluentPalette.AccentPrimary, 3f)
            {
                StartCap = LineCap.Round,
                EndCap = LineCap.Round,
                LineJoin = LineJoin.Round
            };
            e.Graphics.DrawLines(pathPen, _plan.SmoothedPath.Select(Point.Round).ToArray());
        }

        if (_plan.SmoothedPath.Count > 0)
        {
            Point start = Point.Round(_plan.SmoothedPath.First());
            Point end = Point.Round(_plan.SmoothedPath.Last());

            using Brush startBrush = new SolidBrush(FluentPalette.Success);
            using Brush endBrush = new SolidBrush(Color.Firebrick);
            e.Graphics.FillEllipse(startBrush, start.X - 4, start.Y - 4, 8, 8);
            e.Graphics.FillEllipse(endBrush, end.X - 4, end.Y - 4, 8, 8);
        }
    }

    private void ApplyFluentTheme()
    {
        Font = new Font("Segoe UI", 10F, FontStyle.Regular, GraphicsUnit.Point);
        BackColor = FluentPalette.AppBackground;
        Text = "Ruta Carrito ESP32";

        panelSidebar.BackColor = FluentPalette.Surface;
        panelHeader.BackColor = FluentPalette.Surface;
        panelContenido.BackColor = FluentPalette.AppBackground;
        picLienzo.BackColor = FluentPalette.Surface;

        lblTitulo.ForeColor = FluentPalette.TextPrimary;
        lblSubtitulo.ForeColor = FluentPalette.TextSecondary;
        lblPuertos.Text = "Dirección IP del Carrito";
        lblPuertos.ForeColor = FluentPalette.TextSecondary;
        lblPanelTitulo.ForeColor = FluentPalette.TextPrimary;
        lblDistancia.ForeColor = FluentPalette.TextPrimary;

        cmbPuertos.DropDownStyle = ComboBoxStyle.DropDown;
        cmbPuertos.FlatStyle = FlatStyle.Flat;
        cmbPuertos.BackColor = FluentPalette.Surface;
        cmbPuertos.ForeColor = FluentPalette.TextPrimary;

        StyleButton(btnConector, FluentPalette.AccentPrimary);
        btnConector.Text = "Conectar por Wi-Fi";
        StyleButton(btnEnviar, FluentPalette.Success);
        StyleButton(btnLimpiar, FluentPalette.NeutralButton);
    }

    private void LoadIpAddresses()
    {
        cmbPuertos.Items.Clear();
        cmbPuertos.Items.Add("192.168.4.1");
        cmbPuertos.Items.Add("192.168.1.100");
        cmbPuertos.Items.Add("127.0.0.1");

        if (cmbPuertos.Items.Count > 0)
        {
            cmbPuertos.SelectedIndex = 0;
        }
    }

    private void RebuildPlan()
    {
        _plan = _pathPlanner.Build(_rawPath);
        UpdateDistance();
        picLienzo.Invalidate();
        ActualizarConsolaTelemetria();
    }

    private void ActualizarConsolaTelemetria()
    {
        txtLogDetallado.Text = BuildTelemetryText();
        _hasCartTelemetry = false;
    }

    private string BuildTelemetryText(params string[] extraLines)
    {
        System.Text.StringBuilder sb = new();
        sb.AppendLine("=== TELEMETRIA DE PLANIFICACION ===");
        sb.AppendLine("Modo: polilinea de lineas rectas");
        sb.AppendLine($"Escala: {PlannerPixelsPerCm:F2} px = 1.00 cm");
        sb.AppendLine($"Puntos capturados: {_rawPath.Count}");
        sb.AppendLine($"Vertices lineales: {_plan.SmoothedPath.Count}");
        sb.AppendLine($"Distancia total: {_plan.DistanceCm:F2} cm");
        sb.AppendLine($"Segmentos rectos: {_plan.Segments.Count}");
        sb.AppendLine("--------------------------------");
        sb.AppendLine("VERTICES:");

        for (int i = 0; i < _plan.SmoothedPath.Count; i++)
        {
            PointF point = _plan.SmoothedPath[i];
            sb.AppendLine($"V{i + 1:D2}: X={point.X,7:F1}px | Y={point.Y,7:F1}px");
        }

        sb.AppendLine("--------------------------------");
        sb.AppendLine("EJECUCION ESTIMADA DEL CARRITO:");

        float headingDeg = 0f;
        for (int i = 0; i < _plan.Segments.Count; i++)
        {
            RouteSegment segment = _plan.Segments[i];
            headingDeg = NormalizeAngle(headingDeg + segment.TurnDeg);

            PointF start = i < _plan.SmoothedPath.Count ? _plan.SmoothedPath[i] : PointF.Empty;
            PointF end = i + 1 < _plan.SmoothedPath.Count ? _plan.SmoothedPath[i + 1] : start;
            float distancePx = Distance(start, end);

            sb.AppendLine($"Seg {i + 1:D2}: Girar {segment.TurnDeg:+000;-000;000}° | Avanzar {segment.DistanceCm:D3}cm | Rumbo {headingDeg:+000;-000;000}°");
            sb.AppendLine($"         De ({start.X:F0}, {start.Y:F0}) a ({end.X:F0}, {end.Y:F0}) | {distancePx:F1}px");
        }

        sb.AppendLine("--------------------------------");
        sb.AppendLine("TRAMA SERIALIZADA:");
        sb.AppendLine(RouteCommandSerializer.Serialize(_plan.Segments));

        if (extraLines.Length > 0)
        {
            sb.AppendLine("--------------------------------");
            for (int i = 0; i < extraLines.Length; i++)
            {
                sb.AppendLine(extraLines[i]);
            }
        }

        sb.AppendLine("================================");
        return sb.ToString();
    }

    private void AppendCartTelemetry(IReadOnlyList<string> lines)
    {
        if (!_hasCartTelemetry)
        {
            txtLogDetallado.AppendText(Environment.NewLine);
            txtLogDetallado.AppendText("--------------------------------" + Environment.NewLine);
            txtLogDetallado.AppendText("TELEMETRIA DEL CARRITO:" + Environment.NewLine);
            _hasCartTelemetry = true;
        }

        for (int i = 0; i < lines.Count; i++)
        {
            txtLogDetallado.AppendText(lines[i] + Environment.NewLine);
        }

        txtLogDetallado.SelectionStart = txtLogDetallado.TextLength;
        txtLogDetallado.ScrollToCaret();
    }

    private void UpdateDistance()
    {
        lblDistancia.Text = $"Distancia: {_plan.DistanceCm:F1} cm";
    }

    private void SetStatus(string text, Color color)
    {
        lblEstado.Text = text;
        lblEstado.ForeColor = color;
    }

    private static void StyleButton(Button button, Color color)
    {
        button.FlatStyle = FlatStyle.Flat;
        button.FlatAppearance.BorderSize = 0;
        button.BackColor = color;
        button.ForeColor = Color.White;
        button.Cursor = Cursors.Hand;
        button.Font = new Font("Segoe UI Semibold", 9.5F, FontStyle.Bold, GraphicsUnit.Point);
    }

    private static float Distance(PointF a, PointF b)
    {
        float dx = b.X - a.X;
        float dy = b.Y - a.Y;
        return MathF.Sqrt(dx * dx + dy * dy);
    }

    private static float NormalizeAngle(float angle)
    {
        while (angle > 180f) angle -= 360f;
        while (angle < -180f) angle += 360f;
        return angle;
    }
}
