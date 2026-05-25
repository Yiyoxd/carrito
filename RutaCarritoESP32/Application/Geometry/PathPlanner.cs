using System.Drawing;
using RutaCarritoESP32.Domain.Models;

namespace RutaCarritoESP32.Application.Geometry;

public sealed class PathPlanner
{
    private readonly float _pixelsPerCm;
    private readonly float _resampleStepPx;
    private readonly int _smoothingWindow;
    private readonly float _maxTurnPerStepDeg;
    private readonly int _maxSegments;

    public PathPlanner(
        float pixelsPerCm = 10f,
        float resampleStepPx = 14f,
        int smoothingWindow = 2,
        float maxTurnPerStepDeg = 18f,
        int maxSegments = 95)
    {
        _pixelsPerCm = pixelsPerCm;
        _resampleStepPx = resampleStepPx;
        _smoothingWindow = smoothingWindow;
        _maxTurnPerStepDeg = maxTurnPerStepDeg;
        _maxSegments = maxSegments;
    }

    public PathPlan Build(IReadOnlyList<PointF> rawPath)
    {
        if (rawPath.Count == 0)
        {
            return new PathPlan(Array.Empty<PointF>(), Array.Empty<RouteSegment>(), 0f);
        }

        List<PointF> smoothed = BuildSmoothedPath(rawPath);
        List<RouteSegment> segments = BuildSegments(smoothed);
        float distanceCm = ComputePathLength(smoothed) / _pixelsPerCm;
        return new PathPlan(smoothed, segments, distanceCm);
    }

    private List<PointF> BuildSmoothedPath(IReadOnlyList<PointF> input)
    {
        if (input.Count < 2) return input.ToList();

        List<PointF> movingAverage = SmoothMovingAverage(input, _smoothingWindow);
        return ResampleByDistance(movingAverage, _resampleStepPx);
    }

    private List<RouteSegment> BuildSegments(IReadOnlyList<PointF> points)
    {
        if (points.Count < 2) return new List<RouteSegment>();

        List<(float distanceCm, float turnDeg)> floatSegments = new();
        
        // Estimar la orientación inicial del robot en base al primer movimiento real dibujado,
        // para que no empiece rotando abruptamente si el dibujo no inicia hacia el Este (0°).
        float headingDeg = 0f;
        if (points.Count >= 2)
        {
            float dxInit = points[1].X - points[0].X;
            float dyInit = points[1].Y - points[0].Y;
            headingDeg = MathF.Atan2(dyInit, dxInit) * 180f / MathF.PI;
        }

        for (int i = 1; i < points.Count; i++)
        {
            PointF p1 = points[i - 1];
            PointF p2 = points[i];
            float dx = p2.X - p1.X;
            float dy = p2.Y - p1.Y;

            float distanceCm = Distance(p1, p2) / _pixelsPerCm;
            if (distanceCm < 0.25f) continue; // Filtro de tramos mínimos más corto (0.25 cm en lugar de 0.45 cm) para curvas precisas

            float targetHeadingDeg = MathF.Atan2(dy, dx) * 180f / MathF.PI;
            float turnDeg = NormalizeAngle(targetHeadingDeg - headingDeg);
            headingDeg = targetHeadingDeg;

            int subSteps = Math.Max(1, (int)MathF.Ceiling(MathF.Abs(turnDeg) / _maxTurnPerStepDeg));
            float turnPerStep = turnDeg / subSteps;
            float distancePerStep = distanceCm / subSteps;

            for (int step = 0; step < subSteps; step++)
            {
                floatSegments.Add((distancePerStep, turnPerStep));
            }
        }

        return Quantize(floatSegments, _maxSegments);
    }

    private static List<PointF> SmoothMovingAverage(IReadOnlyList<PointF> points, int radius)
    {
        List<PointF> result = new(points.Count);
        for (int i = 0; i < points.Count; i++)
        {
            int start = Math.Max(0, i - radius);
            int end = Math.Min(points.Count - 1, i + radius);

            float sumX = 0f;
            float sumY = 0f;
            int count = 0;
            for (int p = start; p <= end; p++)
            {
                sumX += points[p].X;
                sumY += points[p].Y;
                count++;
            }

            result.Add(new PointF(sumX / count, sumY / count));
        }

        return result;
    }

    private static List<PointF> ResampleByDistance(IReadOnlyList<PointF> points, float step)
    {
        if (points.Count < 2) return points.ToList();

        List<PointF> output = new() { points[0] };
        float carry = 0f;
        PointF current = points[0];

        for (int i = 1; i < points.Count; i++)
        {
            PointF next = points[i];
            float segment = Distance(current, next);
            if (segment <= 0.001f)
            {
                current = next;
                continue;
            }

            while (carry + segment >= step)
            {
                float t = (step - carry) / segment;
                PointF sampled = new(
                    current.X + (next.X - current.X) * t,
                    current.Y + (next.Y - current.Y) * t);

                output.Add(sampled);
                current = sampled;
                segment = Distance(current, next);
                carry = 0f;
            }

            carry += segment;
            current = next;
        }

        if (Distance(output[^1], points[^1]) > step * 0.35f)
        {
            output.Add(points[^1]);
        }

        return output;
    }

    private static List<RouteSegment> Quantize(IReadOnlyList<(float distanceCm, float turnDeg)> input, int maxSegments)
    {
        List<RouteSegment> quantized = new();
        float distanceCarry = 0f;
        float turnCarry = 0f;

        for (int i = 0; i < input.Count; i++)
        {
            distanceCarry += input[i].distanceCm;
            turnCarry += input[i].turnDeg;

            int distanceInt = (int)MathF.Round(distanceCarry);
            if (distanceInt < 1) continue;

            int turnInt = (int)MathF.Round(turnCarry);
            quantized.Add(new RouteSegment(distanceInt, turnInt));

            distanceCarry -= distanceInt;
            turnCarry -= turnInt;

            if (quantized.Count >= maxSegments) break;
        }

        if (quantized.Count == 0 && distanceCarry > 0.8f)
        {
            quantized.Add(new RouteSegment((int)MathF.Round(distanceCarry), (int)MathF.Round(turnCarry)));
        }

        return CompactSegments(quantized);
    }

    private static List<RouteSegment> CompactSegments(IReadOnlyList<RouteSegment> input)
    {
        if (input.Count == 0) return new List<RouteSegment>();

        List<RouteSegment> output = new();
        RouteSegment current = input[0];

        for (int i = 1; i < input.Count; i++)
        {
            RouteSegment next = input[i];
            
            // Fusión más agresiva en curvas suaves y tramos rectos dibujados a mano:
            // - Si los giros consecutivos se mueven en la misma dirección, los consolidamos.
            // - Si ambos giros son extremadamente pequeños (p.ej. <= 5 grados, causados por el temblor de la mano al dibujar),
            //   los fusionamos de todas formas eliminando el molesto zarandeo e impidiendo que una "línea recta" se rompa en decenas de micro-segmentos.
            bool mismaDireccionGiro = (current.TurnDeg >= 0 && next.TurnDeg >= 0) || (current.TurnDeg <= 0 && next.TurnDeg <= 0);
            bool esGiroInsignificante = Math.Abs(current.TurnDeg) <= 5 && Math.Abs(next.TurnDeg) <= 5;
            
            if ((mismaDireccionGiro || esGiroInsignificante) && (current.DistanceCm < 8 || Math.Abs(current.TurnDeg) < 15))
            {
                current = new RouteSegment(current.DistanceCm + next.DistanceCm, current.TurnDeg + next.TurnDeg);
                continue;
            }

            output.Add(current);
            current = next;
        }

        output.Add(current);
        return output;
    }

    private static float ComputePathLength(IReadOnlyList<PointF> points)
    {
        if (points.Count < 2) return 0f;

        float total = 0f;
        for (int i = 1; i < points.Count; i++)
        {
            total += Distance(points[i - 1], points[i]);
        }

        return total;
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
