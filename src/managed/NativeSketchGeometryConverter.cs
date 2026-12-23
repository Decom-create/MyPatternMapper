using System;
using System.Collections.Generic;
using System.Globalization;
using MyPatternMapper.Geometry;

namespace MyPatternMapper
{
    /// <summary>
    /// Переносит нативную геометрию C-документа в аналитический формат Pattern Mapper.
    /// Координаты остаются double и миллиметрами; кривые не превращаются в ломаные.
    /// </summary>
    internal static class NativeSketchGeometryConverter
    {
        private const double Epsilon = 1e-10;
        private const double TwoPi = Math.PI * 2.0;

        public static string Convert(GeometryDocument source)
        {
            if (source == null) throw new ArgumentNullException(nameof(source));
            if (source.CurveCount == 0)
                throw new InvalidOperationException("Нативный эскиз не содержит кривых.");

            Dictionary<ulong, GeometryDocument.PointInfo> points =
                new Dictionary<ulong, GeometryDocument.PointInfo>();
            Dictionary<ulong, int> nodeIds = new Dictionary<ulong, int>();

            for (ulong i = 0; i < source.PointCount; i++)
            {
                GeometryDocument.PointInfo p = source.GetPoint(i);
                points.Add(p.Id, p);
                if (p.Id != 0) nodeIds.Add(p.Id, nodeIds.Count + 1);
            }

            AnalyticSketchDocument result = new AnalyticSketchDocument();
            for (ulong i = 0; i < source.CurveCount; i++)
            {
                GeometryDocument.CurveInfo curve = source.GetCurve(i);
                AnalyticSketchEntity entity = ConvertCurve(source, curve, points, nodeIds);
                result.Add(entity);
            }

            if (result.Count == 0)
                throw new InvalidOperationException("После преобразования не осталось геометрических объектов.");

            return AnalyticSketchDocumentCodec.Serialize(result);
        }

        private static AnalyticSketchEntity ConvertCurve(
            GeometryDocument source,
            GeometryDocument.CurveInfo curve,
            Dictionary<ulong, GeometryDocument.PointInfo> points,
            Dictionary<ulong, int> nodeIds)
        {
            AnalyticSketchEntity entity = new AnalyticSketchEntity();
            // В текущем ABI нет документированного флага construction geometry.
            entity.Construction = false;
            entity.HasDrivingLength = false;
            entity.DrivingLength = 0.0;

            switch (curve.Kind)
            {
                case GeometryDocument.CurveLine:
                    {
                        GeometryDocument.PointInfo a = GetPoint(points, curve.PointA);
                        GeometryDocument.PointInfo b = GetPoint(points, curve.PointB);
                        entity.Kind = "line";
                        AddPoint(entity, a.X, a.Y);
                        AddPoint(entity, b.X, b.Y);
                        entity.StartNodeId = GetNodeId(nodeIds, curve.PointA);
                        entity.EndNodeId = GetNodeId(nodeIds, curve.PointB);
                        break;
                    }
                case GeometryDocument.CurveCircle:
                    {
                        GeometryDocument.PointInfo c = GetPoint(points, curve.PointA);
                        RequirePositive(curve.Parameter0, "Радиус окружности");
                        entity.Kind = "circle";
                        AddPoint(entity, c.X, c.Y);
                        AddPoint(entity, c.X + curve.Parameter0, c.Y);
                        break;
                    }
                case GeometryDocument.CurveArc:
                    {
                        GeometryDocument.PointInfo c = GetPoint(points, curve.PointA);
                        GeometryDocument.PointInfo a = GetPoint(points, curve.PointB);
                        GeometryDocument.PointInfo b = GetPoint(points, curve.PointC);
                        entity.Kind = "arc";
                        AddPoint(entity, c.X, c.Y);
                        AddPoint(entity, a.X, a.Y);
                        AddPoint(entity, b.X, b.Y);
                        entity.StartNodeId = GetNodeId(nodeIds, curve.PointB);
                        entity.EndNodeId = GetNodeId(nodeIds, curve.PointC);
                        break;
                    }
                case GeometryDocument.CurveEllipse:
                    {
                        GeometryDocument.PointInfo c = GetPoint(points, curve.PointA);
                        GeometryDocument.PointInfo major = GetPoint(points, curve.PointB);
                        double ux = major.X - c.X, uy = major.Y - c.Y;
                        double majorLength = Math.Sqrt(ux * ux + uy * uy);
                        RequirePositive(majorLength, "Большая полуось эллипса");
                        RequirePositive(curve.Parameter0, "Малая полуось эллипса");
                        if (curve.Parameter0 > majorLength + Epsilon)
                            throw new InvalidOperationException("Малая полуось эллипса больше большой.");
                        entity.Kind = "ellipse";
                        AddPoint(entity, c.X, c.Y);
                        AddPoint(entity, major.X, major.Y);
                        AddPoint(entity, c.X - uy / majorLength * curve.Parameter0,
                            c.Y + ux / majorLength * curve.Parameter0);
                        break;
                    }
                case GeometryDocument.CurveEllipseArc:
                    {
                        GeometryDocument.PointInfo c = GetPoint(points, curve.PointA);
                        GeometryDocument.PointInfo major = GetPoint(points, curve.PointB);
                        double semiMinor = curve.Parameter0;
                        double start = curve.Parameter1;
                        double sweep = curve.Parameter2;
                        double ux = major.X - c.X, uy = major.Y - c.Y;
                        double semiMajor = Math.Sqrt(ux * ux + uy * uy);
                        RequirePositive(semiMajor, "Большая полуось эллиптической дуги");
                        RequirePositive(semiMinor, "Малая полуось эллиптической дуги");
                        if (semiMinor > semiMajor + Epsilon)
                            throw new InvalidOperationException("Малая полуось эллиптической дуги больше большой.");
                        if (!IsFinite(start) || !IsFinite(sweep) || Math.Abs(sweep) <= Epsilon ||
                            Math.Abs(sweep) > TwoPi + Epsilon)
                            throw new InvalidOperationException("Некорректные угловые параметры эллиптической дуги.");

                        double inv = 1.0 / semiMajor;
                        double vx = -uy * inv, vy = ux * inv;
                        double sign = sweep < 0.0 ? -1.0 : 1.0;
                        // Pattern Mapper's existing ellipseArc evaluator derives sweep from
                        // the handedness of the U/V axes. Flip V for a negative native sweep.
                        double minorX = c.X + vx * semiMinor * sign;
                        double minorY = c.Y + vy * semiMinor * sign;
                        double angle0 = start * sign;
                        double angle1 = (start + sweep) * sign;

                        entity.Kind = "ellipseArc";
                        AddPoint(entity, c.X, c.Y);
                        AddPoint(entity, major.X, major.Y);
                        AddPoint(entity, minorX, minorY);
                        AddPoint(entity,
                            c.X + (major.X - c.X) * Math.Cos(angle0) + (minorX - c.X) * Math.Sin(angle0),
                            c.Y + (major.Y - c.Y) * Math.Cos(angle0) + (minorY - c.Y) * Math.Sin(angle0));
                        AddPoint(entity,
                            c.X + (major.X - c.X) * Math.Cos(angle1) + (minorX - c.X) * Math.Sin(angle1),
                            c.Y + (major.Y - c.Y) * Math.Cos(angle1) + (minorY - c.Y) * Math.Sin(angle1));
                        break;
                    }
                case GeometryDocument.CurveSpline:
                    {
                        ulong count = source.GetSplinePointCount(curve.Id);
                        if (count < 2)
                            throw new InvalidOperationException("Сплайн содержит меньше двух опорных точек.");
                        entity.Kind = "spline";
                        ulong firstId = 0, lastId = 0;
                        for (ulong i = 0; i < count; i++)
                        {
                            ulong pointId = source.GetSplinePoint(curve.Id, i);
                            GeometryDocument.PointInfo p = GetPoint(points, pointId);
                            if (i == 0) firstId = pointId;
                            if (i == count - 1) lastId = pointId;
                            AddPoint(entity, p.X, p.Y);
                        }
                        entity.StartNodeId = GetNodeId(nodeIds, firstId);
                        entity.EndNodeId = GetNodeId(nodeIds, lastId);

                        double fullEnd = count - 1.0;
                        double t0 = curve.Parameter2;
                        double t1 = curve.Parameter3;
                        if (!IsFinite(t0) || !IsFinite(t1) || t0 < -Epsilon ||
                            t1 > fullEnd + Epsilon || t1 - t0 <= Epsilon)
                            throw new InvalidOperationException("У сплайна задан некорректный диапазон параметров.");
                        if (Math.Abs(t0) > Epsilon || Math.Abs(t1 - fullEnd) > Epsilon)
                            entity.Text = "@TRIM_SPLINE@|" +
                                t0.ToString("R", CultureInfo.InvariantCulture) + "|" +
                                t1.ToString("R", CultureInfo.InvariantCulture);
                        break;
                    }
                default:
                    throw new NotSupportedException(
                        "Неподдерживаемый тип кривой C-ядра: " +
                        curve.Kind.ToString(CultureInfo.InvariantCulture));
            }
            return entity;
        }

        private static GeometryDocument.PointInfo GetPoint(
            Dictionary<ulong, GeometryDocument.PointInfo> points, ulong id)
        {
            GeometryDocument.PointInfo p;
            if (!points.TryGetValue(id, out p))
                throw new InvalidOperationException("Не найдена точка геометрического ядра: " + id + ".");
            return p;
        }

        private static int GetNodeId(Dictionary<ulong, int> nodeIds, ulong nativeId)
        {
            if (nativeId == 0) return 0;
            int id;
            if (!nodeIds.TryGetValue(nativeId, out id))
                throw new InvalidOperationException("Не удалось сопоставить ID вершины: " + nativeId + ".");
            return id;
        }

        private static void AddPoint(AnalyticSketchEntity entity, double x, double y)
        {
            if (!IsFinite(x) || !IsFinite(y))
                throw new InvalidOperationException("Геометрия содержит некорректные координаты.");
            entity.DefinitionPoints.Add(new AnalyticPoint2D(x, y));
        }

        private static void RequirePositive(double value, string caption)
        {
            if (!IsFinite(value) || value <= Epsilon)
                throw new InvalidOperationException(caption + " должна быть положительной.");
        }

        private static bool IsFinite(double value)
        {
            return !Double.IsNaN(value) && !Double.IsInfinity(value);
        }
    }
}
