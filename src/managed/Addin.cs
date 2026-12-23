// Pattern Mapper — Iteration 56
// Full source includes the analytic geometry kernel, topology, constraint solver,
// rendering engine, and the new WinForms sketch editor host.
// The SOLIDWORKS integration and temporary profile bridge remain preserved.
using System;
using System.IO;
using System.Runtime.InteropServices;
using System.Collections.Generic;
using System.Linq;
using System.Globalization;
using System.Text;
using System.Windows.Forms;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Drawing.Imaging;
using Microsoft.Win32;
using SolidWorks.Interop.sldworks;
using SolidWorks.Interop.swconst;
using SolidWorks.Interop.swpublished;

namespace MyPatternMapper
{

    // Быстрый круговой хитбокс: измеряет минимальное расстояние от центра
    // элемента до рёбер выбранной грани. Граница дискретизируется один раз
    // на расчёт массива, а затем проверяется обычными вычислениями C#.
    internal sealed class BoundaryHitbox
    {
        private readonly List<double[]> edgeSamples;
        private readonly double maxSampleArcLength;

        private BoundaryHitbox(List<double[]> samples, double maxArcLength)
        {
            edgeSamples = samples;
            maxSampleArcLength = maxArcLength;
        }

        public static BoundaryHitbox Create(IFace2 face, double requiredClearance)
        {
            if (face == null) throw new ArgumentNullException("face");

            object edgesObject = face.GetEdges();
            Array edges = edgesObject as Array;
            if (edges == null || edges.Length == 0)
                throw new Exception("Не удалось получить рёбра выбранной грани для построения хитбокса.");

            List<double[]> samples = new List<double[]>();
            double maxArcLength = 0.0;
            double targetSampleStep = Math.Min(0.00005,
                Math.Max(0.000005, requiredClearance * 0.1)); // не более 0,05 мм
            const int maxSegmentsPerEdge = 8192;

            int lower = edges.GetLowerBound(0);
            int upper = edges.GetUpperBound(0);
            for (int edgeIndex = lower; edgeIndex <= upper; edgeIndex++)
            {
                object edgeObject = edges.GetValue(edgeIndex);
                if (edgeObject == null) continue;

                dynamic edge = edgeObject;
                dynamic curve = edge.GetCurve();
                if (curve == null)
                    throw new Exception("Не удалось получить кривую одного из рёбер грани.");

                double start = 0.0;
                double end = 0.0;
                bool closed = false;
                bool periodic = false;
                if (!Convert.ToBoolean(curve.GetEndParams(
                    out start, out end, out closed, out periodic), CultureInfo.InvariantCulture))
                    throw new Exception("Не удалось получить диапазон параметров ребра.");

                double length = Convert.ToDouble(
                    curve.GetLength3(start, end), CultureInfo.InvariantCulture);
                if (length <= 1e-12) continue;

                int segments = Math.Max(1, (int)Math.Ceiling(length / targetSampleStep));
                segments = Math.Min(segments, maxSegmentsPerEdge);
                double segmentArcLength = length / segments;
                maxArcLength = Math.Max(maxArcLength, segmentArcLength);

                for (int i = 0; i <= segments; i++)
                {
                    double parameter = start + (end - start) * i / segments;
                    double[] evaluated = curve.Evaluate2(parameter, 0) as double[];
                    if (evaluated == null || evaluated.Length < 3)
                        throw new Exception("Не удалось вычислить точку на граничном ребре.");

                    samples.Add(new double[] { evaluated[0], evaluated[1], evaluated[2] });
                }
            }

            if (samples.Count == 0)
                throw new Exception("Хитбокс не получил ни одной точки границы выбранной грани.");

            return new BoundaryHitbox(samples, maxArcLength);
        }

        public bool HasClearance(double[] point, double requiredClearance)
        {
            if (point == null || point.Length < 3) return false;
            if (requiredClearance <= 1e-9) return true;

            double requiredLowerBound = requiredClearance + maxSampleArcLength;
            double requiredSquared = requiredLowerBound * requiredLowerBound;

            for (int i = 0; i < edgeSamples.Count; i++)
            {
                double[] sample = edgeSamples[i];
                double dx = point[0] - sample[0];
                double dy = point[1] - sample[1];
                double dz = point[2] - sample[2];

                // Если хотя бы одна точка границы ближе порога, гарантировать
                // свободный радиус уже нельзя — элемент не принимаем.
                if (dx * dx + dy * dy + dz * dz < requiredSquared)
                    return false;
            }

            return true;
        }

        // Диагностическое расстояние до ближайшего дискретизированного образца границы.
        // Метод не участвует в принятии решений и не меняет геометрию массива.
        public double GetMinimumDistanceMm(double[] point)
        {
            if (point == null || point.Length < 3 || edgeSamples.Count == 0)
                return double.NaN;
            double minimumSquared = double.MaxValue;
            for (int i = 0; i < edgeSamples.Count; i++)
            {
                double[] sample = edgeSamples[i];
                double dx = point[0] - sample[0];
                double dy = point[1] - sample[1];
                double dz = point[2] - sample[2];
                double squared = dx * dx + dy * dy + dz * dz;
                if (squared < minimumSquared) minimumSquared = squared;
            }
            return Math.Sqrt(minimumSquared) * 1000.0;
        }

        public int SampleCount { get { return edgeSamples.Count; } }
        public double MaxSampleArcLengthMm { get { return maxSampleArcLength * 1000.0; } }
    }


    internal sealed class SurfaceFadeGroupContext
    {
        public readonly double[] AreaCentroid;
        public readonly List<IEdge> OuterEdges;
        public readonly double TotalArea;
        public readonly int FaceCount;
        public readonly int InternalEdgeCount;
        // Для цилиндрической группы затухание считается только вдоль оси цилиндра.
        // Это исключает ошибочное изменение коэффициента при обходе по окружности.
        public readonly bool HasCylinderAxis;
        public readonly double[] CylinderAxisOrigin;
        public readonly double[] CylinderAxisDirection;
        public readonly double CylinderAxisMin;
        public readonly double CylinderAxisMax;

        private SurfaceFadeGroupContext(double[] centroid, List<IEdge> outerEdges,
            double totalArea, int faceCount, int internalEdgeCount,
            bool hasCylinderAxis, double[] cylinderAxisOrigin, double[] cylinderAxisDirection,
            double cylinderAxisMin, double cylinderAxisMax)
        {
            AreaCentroid = centroid;
            OuterEdges = outerEdges;
            TotalArea = totalArea;
            FaceCount = faceCount;
            InternalEdgeCount = internalEdgeCount;
            HasCylinderAxis = hasCylinderAxis;
            CylinderAxisOrigin = cylinderAxisOrigin;
            CylinderAxisDirection = cylinderAxisDirection;
            CylinderAxisMin = cylinderAxisMin;
            CylinderAxisMax = cylinderAxisMax;
        }

        public static SurfaceFadeGroupContext Create(object app, IList<IFace2> faces)
        {
            ISldWorks application = app as ISldWorks;
            if (application == null)
                throw new ArgumentException("Аргумент app не поддерживает типизированный ISldWorks.", "app");
            if (faces == null || faces.Count == 0)
                throw new Exception("Для расчёта затухания не выбраны грани.");

            double weightedX = 0.0, weightedY = 0.0, weightedZ = 0.0, totalArea = 0.0;
            List<IEdge> allEdges = new List<IEdge>();

            for (int i = 0; i < faces.Count; i++)
            {
                IFace2 face = faces[i];
                if (face == null) continue;

                // Все обращения к COM выполняются через типизированные интерфейсы.
                // Это исключает позднее связывание IDispatch/dynamic в SOLIDWORKS 2022.
                Body2 sheetBody = face.ICreateSheetBody();
                if (sheetBody == null)
                    throw new Exception("Не удалось получить поверхностное тело грани №" + (i + 1) + ".");

                Array props = sheetBody.GetMassProperties(1.0) as Array;
                if (props == null || props.Length < 4)
                    throw new Exception("GetMassProperties не вернул центр площади грани №" + (i + 1) + ".");

                int p = props.GetLowerBound(0);
                double cx = Convert.ToDouble(props.GetValue(p), CultureInfo.InvariantCulture);
                double cy = Convert.ToDouble(props.GetValue(p + 1), CultureInfo.InvariantCulture);
                double cz = Convert.ToDouble(props.GetValue(p + 2), CultureInfo.InvariantCulture);
                double area = Convert.ToDouble(props.GetValue(p + 3), CultureInfo.InvariantCulture);
                if (area <= 1e-14 || Double.IsNaN(area) || Double.IsInfinity(area))
                    throw new Exception("Некорректная площадь грани №" + (i + 1) + ".");

                weightedX += cx * area;
                weightedY += cy * area;
                weightedZ += cz * area;
                totalArea += area;

                Array edges = face.GetEdges() as Array;
                if (edges != null)
                {
                    for (int e = edges.GetLowerBound(0); e <= edges.GetUpperBound(0); e++)
                    {
                        IEdge edge = edges.GetValue(e) as IEdge;
                        if (edge == null) continue;

                        bool alreadyAdded = false;
                        for (int k = 0; k < allEdges.Count; k++)
                        {
                            int same = application.IsSame(allEdges[k], edge);
                            if (same == 1)
                            {
                                alreadyAdded = true;
                                break;
                            }
                        }
                        if (!alreadyAdded) allEdges.Add(edge);
                    }
                }
            }

            if (totalArea <= 1e-14)
                throw new Exception("Суммарная площадь выбранных граней равна нулю.");

            double[] centroid = {
                weightedX / totalArea,
                weightedY / totalArea,
                weightedZ / totalArea
            };

            List<IEdge> outerEdges = new List<IEdge>();
            int internalEdges = 0;
            for (int i = 0; i < allEdges.Count; i++)
            {
                IEdge edge = allEdges[i];
                object adjacentObject = edge.GetTwoAdjacentFaces2();
                Array adjacent = adjacentObject as Array;
                int selectedAdjacentCount = 0;

                if (adjacent != null)
                {
                    for (int a = adjacent.GetLowerBound(0); a <= adjacent.GetUpperBound(0); a++)
                    {
                        IFace2 adjacentFace = adjacent.GetValue(a) as IFace2;
                        if (adjacentFace == null) continue;
                        for (int f = 0; f < faces.Count; f++)
                        {
                            IFace2 selectedFace = faces[f];
                            if (selectedFace != null && application.IsSame(adjacentFace, selectedFace) == 1)
                            {
                                selectedAdjacentCount++;
                                break;
                            }
                        }
                    }
                }

                // Ребро внутреннее только если обе его стороны принадлежат
                // выбранной группе граней одного тела.
                if (selectedAdjacentCount >= 2)
                    internalEdges++;
                else
                    outerEdges.Add(edge);
            }

            if (outerEdges.Count == 0)
                throw new Exception("После исключения внутренних стыков не осталось внешних рёбер.");

            bool hasCylinderAxis = false;
            double[] cylinderAxisOrigin = null;
            double[] cylinderAxisDirection = null;
            double cylinderAxisMin = Double.PositiveInfinity;
            double cylinderAxisMax = Double.NegativeInfinity;
            List<string> axisSourceKinds = new List<string>();
            bool axisAnchorsCompatible = true;

            // Общую ось задают аналитические цилиндрические и конические грани.
            // Скругления не обязаны иметь собственную ось: если они выбраны вместе
            // с цилиндром/конусом, их граничные рёбра включаются в общий осевой диапазон.
            for (int i = 0; i < faces.Count; i++)
            {
                IFace2 face = faces[i];
                if (face == null) continue;
                Surface surface = face.GetSurface() as Surface;
                if (surface == null) continue;

                bool isCylinder = false;
                bool isCone = false;
                try { isCylinder = Convert.ToBoolean(surface.IsCylinder(), CultureInfo.InvariantCulture); } catch { }
                try { isCone = Convert.ToBoolean(surface.IsCone(), CultureInfo.InvariantCulture); } catch { }
                if (!isCylinder && !isCone) continue;

                Array axisParams = null;
                try
                {
                    axisParams = isCylinder
                        ? surface.CylinderParams as Array
                        : surface.ConeParams2 as Array;
                }
                catch { axisParams = null; }

                if (axisParams == null || axisParams.Length < 6)
                    throw new Exception("Не удалось получить параметры оси аналитической грани №" + (i + 1) + ".");

                int a = axisParams.GetLowerBound(0);
                double[] origin = {
                    Convert.ToDouble(axisParams.GetValue(a), CultureInfo.InvariantCulture),
                    Convert.ToDouble(axisParams.GetValue(a + 1), CultureInfo.InvariantCulture),
                    Convert.ToDouble(axisParams.GetValue(a + 2), CultureInfo.InvariantCulture)
                };
                double[] direction = Normalize3(
                    Convert.ToDouble(axisParams.GetValue(a + 3), CultureInfo.InvariantCulture),
                    Convert.ToDouble(axisParams.GetValue(a + 4), CultureInfo.InvariantCulture),
                    Convert.ToDouble(axisParams.GetValue(a + 5), CultureInfo.InvariantCulture));

                if (cylinderAxisOrigin == null)
                {
                    cylinderAxisOrigin = origin;
                    cylinderAxisDirection = direction;
                }
                else
                {
                    double parallel = Math.Abs(Dot3(cylinderAxisDirection, direction));
                    double[] delta = { origin[0] - cylinderAxisOrigin[0], origin[1] - cylinderAxisOrigin[1], origin[2] - cylinderAxisOrigin[2] };
                    double perpendicular = Length3(Cross3(delta, cylinderAxisDirection));
                    if (parallel < 0.999999 || perpendicular > 1e-5)
                    {
                        axisAnchorsCompatible = false;
                        break;
                    }
                }
                string kind = isCylinder ? "cylinder" : "cone";
                if (!axisSourceKinds.Contains(kind)) axisSourceKinds.Add(kind);
            }

            if (cylinderAxisOrigin != null && axisAnchorsCompatible)
            {
                // Диапазон строится по границам ВСЕХ выбранных граней, а не только
                // по цилиндрам/конусам. Поэтому торцы скруглений и стыки конусов
                // продолжают одну и ту же координату затухания.
                int sampledEdgeCount = 0;
                for (int i = 0; i < allEdges.Count; i++)
                {
                    IEdge edge = allEdges[i];
                    Curve curve = edge.GetCurve() as Curve;
                    if (curve == null) continue;
                    double t0 = 0.0, t1 = 0.0;
                    bool closed = false, periodic = false;
                    if (!Convert.ToBoolean(curve.GetEndParams(out t0, out t1, out closed, out periodic), CultureInfo.InvariantCulture))
                        continue;

                    const int edgeSamples = 32;
                    for (int sample = 0; sample <= edgeSamples; sample++)
                    {
                        double parameter = t0 + (t1 - t0) * sample / edgeSamples;
                        double[] xyz = curve.Evaluate2(parameter, 0) as double[];
                        if (xyz == null || xyz.Length < 3) continue;
                        double axial = AxisParameter(xyz, cylinderAxisOrigin, cylinderAxisDirection);
                        cylinderAxisMin = Math.Min(cylinderAxisMin, axial);
                        cylinderAxisMax = Math.Max(cylinderAxisMax, axial);
                        sampledEdgeCount++;
                    }
                }

                hasCylinderAxis = sampledEdgeCount > 0 &&
                    cylinderAxisMax - cylinderAxisMin > 1e-8;
                MyPatternMapperAddin.WriteDiagnosticLog(
                    "FADE COAXIAL GROUP AXIS: result=" + (hasCylinderAxis ? "SUCCESS" : "FAILED") +
                    "; faces=" + faces.Count.ToString(CultureInfo.InvariantCulture) +
                    "; axisSources=" + String.Join("+", axisSourceKinds.ToArray()) +
                    "; sampledEdges=" + sampledEdgeCount.ToString(CultureInfo.InvariantCulture) +
                    "; range=[" + (cylinderAxisMin * 1000.0).ToString("F3", CultureInfo.InvariantCulture) +
                    "," + (cylinderAxisMax * 1000.0).ToString("F3", CultureInfo.InvariantCulture) + "]mm.");
            }
            else if (cylinderAxisOrigin != null && !axisAnchorsCompatible)
            {
                MyPatternMapperAddin.WriteDiagnosticLog(
                    "FADE COAXIAL GROUP AXIS: FAILED; cylinder/cone axes are not coaxial. Legacy surface-distance fade retained.");
            }

            if (!hasCylinderAxis)
            {
                cylinderAxisOrigin = null;
                cylinderAxisDirection = null;
                cylinderAxisMin = 0.0;
                cylinderAxisMax = 0.0;
            }

            return new SurfaceFadeGroupContext(centroid, outerEdges,
                totalArea, faces.Count, internalEdges, hasCylinderAxis,
                cylinderAxisOrigin, cylinderAxisDirection, cylinderAxisMin, cylinderAxisMax);
        }

        public bool TryEvaluate(IFace2 placementFace, double[] point, double edgeScale,
            out double projectedCenterDistanceMm, out double boundaryDistanceMm,
            out double normalizedDistance, out double fadeScale, out string diagnostic)
        {
            projectedCenterDistanceMm = 0.0;
            boundaryDistanceMm = 0.0;
            normalizedDistance = 0.0;
            fadeScale = 1.0;
            diagnostic = String.Empty;

            try
            {
                if (placementFace == null || point == null || point.Length < 3)
                    throw new Exception("Нет грани размещения или координат точки.");

                if (HasCylinderAxis)
                {
                    double axial = AxisParameter(point, CylinderAxisOrigin, CylinderAxisDirection);
                    double middle = (CylinderAxisMin + CylinderAxisMax) * 0.5;
                    double halfLength = (CylinderAxisMax - CylinderAxisMin) * 0.5;
                    projectedCenterDistanceMm = Math.Abs(axial - middle) * 1000.0;
                    boundaryDistanceMm = Math.Max(0.0, halfLength - Math.Abs(axial - middle)) * 1000.0;
                    normalizedDistance = halfLength > 1e-12
                        ? Math.Abs(axial - middle) / halfLength : 0.0;
                    normalizedDistance = Math.Max(0.0, Math.Min(1.0, normalizedDistance));
                    fadeScale = 1.0 - (1.0 - edgeScale) * normalizedDistance;
                    diagnostic = "mode=coaxial-group-axial; axial=" + (axial * 1000.0).ToString("F3", CultureInfo.InvariantCulture) +
                        "mm; axisRange=[" + (CylinderAxisMin * 1000.0).ToString("F3", CultureInfo.InvariantCulture) +
                        "," + (CylinderAxisMax * 1000.0).ToString("F3", CultureInfo.InvariantCulture) +
                        "]mm; t=" + normalizedDistance.ToString("F4", CultureInfo.InvariantCulture) +
                        "; localScale=" + fadeScale.ToString("F4", CultureInfo.InvariantCulture);
                    return true;
                }

                double[] c = AreaCentroid;
                Array projected = placementFace.GetClosestPointOn(c[0], c[1], c[2]) as Array;
                if (projected == null || projected.Length < 3)
                    throw new Exception("Не удалось спроецировать общий центр площади на грань размещения.");

                int p = projected.GetLowerBound(0);
                double[] projectedCenter = {
                    Convert.ToDouble(projected.GetValue(p), CultureInfo.InvariantCulture),
                    Convert.ToDouble(projected.GetValue(p + 1), CultureInfo.InvariantCulture),
                    Convert.ToDouble(projected.GetValue(p + 2), CultureInfo.InvariantCulture)
                };
                projectedCenterDistanceMm = Distance(point, projectedCenter) * 1000.0;

                double minDistance = Double.PositiveInfinity;
                for (int i = 0; i < OuterEdges.Count; i++)
                {
                    IEdge edge = OuterEdges[i];
                    Array closest = edge.GetClosestPointOn(point[0], point[1], point[2]) as Array;
                    if (closest == null || closest.Length < 3) continue;
                    int q = closest.GetLowerBound(0);
                    double[] nearest = {
                        Convert.ToDouble(closest.GetValue(q), CultureInfo.InvariantCulture),
                        Convert.ToDouble(closest.GetValue(q + 1), CultureInfo.InvariantCulture),
                        Convert.ToDouble(closest.GetValue(q + 2), CultureInfo.InvariantCulture)
                    };
                    double d = Distance(point, nearest);
                    if (d < minDistance) minDistance = d;
                }

                if (Double.IsInfinity(minDistance) || Double.IsNaN(minDistance))
                    throw new Exception("Не удалось вычислить расстояние до внешнего контура группы.");

                boundaryDistanceMm = minDistance * 1000.0;
                double sum = projectedCenterDistanceMm + boundaryDistanceMm;
                normalizedDistance = sum > 1e-9 ? projectedCenterDistanceMm / sum : 0.0;
                normalizedDistance = Math.Max(0.0, Math.Min(1.0, normalizedDistance));
                fadeScale = 1.0 - (1.0 - edgeScale) * normalizedDistance;
                diagnostic = "dCenter=" + projectedCenterDistanceMm.ToString("F3", CultureInfo.InvariantCulture) +
                    "mm; dOuterBoundary=" + boundaryDistanceMm.ToString("F3", CultureInfo.InvariantCulture) +
                    "mm; t=" + normalizedDistance.ToString("F4", CultureInfo.InvariantCulture) +
                    "; localScale=" + fadeScale.ToString("F4", CultureInfo.InvariantCulture);
                return true;
            }
            catch (Exception ex)
            {
                diagnostic = ex.GetType().Name + ": " + ex.Message;
                return false;
            }
        }

        private static double[] Normalize3(double x, double y, double z)
        {
            double length = Math.Sqrt(x * x + y * y + z * z);
            if (length < 1e-12) throw new Exception("Ось цилиндра имеет нулевую длину.");
            return new double[] { x / length, y / length, z / length };
        }

        private static double Dot3(double[] a, double[] b)
        {
            return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        }

        private static double[] Cross3(double[] a, double[] b)
        {
            return new double[] { a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0] };
        }

        private static double Length3(double[] v)
        {
            return Math.Sqrt(Dot3(v, v));
        }

        private static double AxisParameter(double[] point, double[] origin, double[] direction)
        {
            return (point[0] - origin[0]) * direction[0] +
                (point[1] - origin[1]) * direction[1] +
                (point[2] - origin[2]) * direction[2];
        }

        private static double Distance(double[] a, double[] b)
        {
            double x = a[0] - b[0], y = a[1] - b[1], z = a[2] - b[2];
            return Math.Sqrt(x * x + y * y + z * z);
        }
    }

    internal sealed class SurfacePatternPlacement
    {
        public readonly double[] SurfaceEval;
        public readonly bool FaceInSurfaceSense;
        public readonly double LocalScale;

        public SurfacePatternPlacement(double[] surfaceEval, bool faceInSurfaceSense, double localScale)
        {
            SurfaceEval = surfaceEval;
            FaceInSurfaceSense = faceInSurfaceSense;
            LocalScale = Math.Max(0.01, Math.Min(1.0, localScale));
        }
    }

    [ComVisible(true)]
    [Guid("A7D45B21-8F32-4C91-9E63-2B5F8A10C741")]
    [ProgId("MyPatternMapper.Addin")]
    public class MyPatternMapperAddin : ISwAddin
    {
        private static MyPatternMapperAddin activeInstance;
        private SldWorks swApp;
        private int addinCookie;
        private ICommandManager commandManager;
        private ICommandGroup commandGroup;
        private PatternMapperPageHandler pageHandler;
        private readonly List<Body2> kernelTestBodies = new List<Body2>();

        // Возвращаем стандартную вкладку SOLIDWORKS после открытия/создания Part.
        private bool commandTabEventsAttached;

        private const int CommandGroupID = 50001;
        private const int PatternSelectionMark = 1;
        internal const string MacroFeatureProgId = "MyPatternMapper.SurfacePatternMacroFeature";

        // Сравнивает тела средствами SOLIDWORKS. Имена Body2 не являются
        // надёжным идентификатором: после перестроения они могут измениться.
        internal static bool AreSameBodies(SldWorks application, Body2 first, Body2 second, string context)
        {
            if (application == null || first == null || second == null)
            {
                WriteDiagnosticLog("BODY IDENTITY [" + context + "]: один из объектов Body2 или SldWorks равен null.");
                return false;
            }

            int equality = application.IsSame(first, second);
            WriteDiagnosticLog("BODY IDENTITY [" + context + "]: IsSame=" + equality +
                "; first='" + first.Name + "'; second='" + second.Name + "'.");
            // swObjectSame = 1; swObjectNotSame = 0; unsupported/unknown != 1.
            return equality == 1;
        }

        // Persistent Reference ID сохраняет ссылку на топологический объект в документе.
        // Для Macro Feature храним список ID граней как Base64, разделённый символом '|'.
        internal static string EncodeFacePersistentReferences(ModelDoc2 model, IList<IFace2> faces)
        {
            if (model == null || faces == null || faces.Count == 0)
                throw new Exception("Невозможно сохранить Persistent Reference ID: документ или список граней пуст.");

            ModelDocExtension extension = (ModelDocExtension)model.Extension;
            List<string> encoded = new List<string>();
            for (int i = 0; i < faces.Count; i++)
            {
                object referenceObject = extension.GetPersistReference3(faces[i]);
                byte[] referenceBytes = referenceObject as byte[];
                if (referenceBytes == null && referenceObject is Array)
                {
                    Array referenceArray = (Array)referenceObject;
                    referenceBytes = new byte[referenceArray.Length];
                    for (int b = 0; b < referenceArray.Length; b++)
                        referenceBytes[b] = Convert.ToByte(referenceArray.GetValue(referenceArray.GetLowerBound(0) + b), CultureInfo.InvariantCulture);
                }
                if (referenceBytes == null || referenceBytes.Length == 0)
                    throw new Exception("SOLIDWORKS не вернул Persistent Reference ID для грани " + (i + 1) + ".");

                string value = Convert.ToBase64String(referenceBytes);
                encoded.Add(value);
                WriteDiagnosticLog("PERSIST FACE SAVE: index=" + i + "; bytes=" + referenceBytes.Length +
                    "; base64Length=" + value.Length + "; faceArea=" + faces[i].GetArea().ToString("R", CultureInfo.InvariantCulture) + ".");
            }
            return String.Join("|", encoded.ToArray());
        }

        internal static List<IFace2> ResolveFacePersistentReferences(ModelDoc2 model, string serializedReferences)
        {
            List<IFace2> resolved = new List<IFace2>();
            if (model == null || String.IsNullOrWhiteSpace(serializedReferences))
                return resolved;

            ModelDocExtension extension = (ModelDocExtension)model.Extension;
            string[] entries = serializedReferences.Split(new char[] { '|' }, StringSplitOptions.RemoveEmptyEntries);
            for (int i = 0; i < entries.Length; i++)
            {
                try
                {
                    byte[] referenceBytes = Convert.FromBase64String(entries[i]);
                    int status = -1;
                    object restoredObject = extension.GetObjectByPersistReference3(referenceBytes, out status);
                    IFace2 restoredFace = restoredObject as IFace2;
                    Body2 restoredBody = restoredFace == null ? null : restoredFace.GetBody() as Body2;
                    WriteDiagnosticLog("PERSIST FACE RESOLVE: index=" + i + "; status=" + status +
                        "; objectType=" + (restoredObject == null ? "null" : restoredObject.GetType().FullName) +
                        "; isFace=" + (restoredFace != null) +
                        "; body='" + (restoredBody == null ? "<null>" : restoredBody.Name) + "'.");
                    if (restoredFace == null)
                        return new List<IFace2>();
                    resolved.Add(restoredFace);
                }
                catch (Exception ex)
                {
                    WriteDiagnosticLog("PERSIST FACE RESOLVE ERROR: index=" + i + "; " + ex.Message);
                    return new List<IFace2>();
                }
            }
            return resolved;
        }

        // Проверяет именно ту COM-активацию, которую SOLIDWORKS должен выполнить
        // по ProgID при создании Macro Feature.
        internal static string DiagnoseMacroFeatureComClass()
        {
            try
            {
                Type callbackType = typeof(SurfacePatternMacroFeature);
                string generatedProgId = Marshal.GenerateProgIdForType(callbackType);
                Type registeredType = Type.GetTypeFromProgID(MacroFeatureProgId, false);

                if (registeredType == null)
                {
                    return "ProgID не найден в COM-реестре: " + MacroFeatureProgId +
                        ". Атрибут ProgId класса: " + generatedProgId +
                        ". GUID класса: {" + callbackType.GUID + "}.";
                }

                object instance = null;
                try
                {
                    instance = Activator.CreateInstance(registeredType);
                    if (!(instance is ISwComFeature))
                    {
                        return "COM-класс найден, но созданный объект не поддерживает ISwComFeature. " +
                            "Тип COM: " + registeredType.FullName +
                            "; CLR-класс надстройки: " + callbackType.FullName + ".";
                    }

                    return "OK: COM-класс активируется и поддерживает ISwComFeature. ProgID=" +
                        MacroFeatureProgId + "; CLSID={" + callbackType.GUID + "}.";
                }
                finally
                {
                    if (instance != null && Marshal.IsComObject(instance))
                        Marshal.ReleaseComObject(instance);
                }
            }
            catch (Exception ex)
            {
                return "Ошибка COM-проверки Macro Feature: " + ex.GetType().FullName +
                    "; HRESULT=0x" + ex.HResult.ToString("X8") + "; " + ex.Message;
            }
        }

        // Диагностическое журналирование отключено для Release-сборки.
        // Путь оставлен пустым, чтобы надстройка не создавала папки и файлы диагностики.
        private static readonly bool DiagnosticLoggingEnabled = false;
        private static readonly string DiagnosticLogPath = String.Empty;
        private static readonly string IconFolder = CreateIconFolder();

        private static string CreateIconFolder()
        {
            string folder = Path.Combine(
                System.Environment.GetFolderPath(System.Environment.SpecialFolder.LocalApplicationData),
                "MyPatternMapper", "Icons");
            Directory.CreateDirectory(folder);
            return folder;
        }

        internal static string GetDiagnosticLogPath() { return "диагностика отключена"; }

        internal static void WriteDiagnosticLog(string message)
        {
            if (!DiagnosticLoggingEnabled)
                return;

            try
            {
                string line = DateTime.Now.ToString("yyyy-MM-dd HH:mm:ss.fff") +
                    " | " + message + System.Environment.NewLine;
                string directory = Path.GetDirectoryName(DiagnosticLogPath);
                if (!Directory.Exists(directory)) Directory.CreateDirectory(directory);
                File.AppendAllText(DiagnosticLogPath, line);
            }
            catch { }
        }

        // Иконка Pattern Mapper: семь отчётливо различимых кругов.
        // Три круга лежат на центральной диагонали; две параллельные диагонали
        // смещены симметрично по обе стороны от неё.
        private string[] CreateIconFiles()
        {
            string folder = Path.Combine(
                System.Environment.GetFolderPath(
                    System.Environment.SpecialFolder.LocalApplicationData),
                "MyPatternMapper",
                "Icons");

            Directory.CreateDirectory(folder);

            int[] sizes = { 20, 32, 40, 64, 96, 128 };

            string[] paths = new string[sizes.Length];

            for (int i = 0; i < sizes.Length; i++)
            {
                int size = sizes[i];

                string path = Path.Combine(
                    folder,
                    "PatternMapper_" + size + ".png");

                using (Bitmap bitmap = new Bitmap(size, size))
                using (Graphics graphics = Graphics.FromImage(bitmap))
                {
                    graphics.SmoothingMode =
                        SmoothingMode.AntiAlias;

                    graphics.Clear(Color.Transparent);

                    float scale = size / 32f;

                    using (GraphicsPath background =
                        new GraphicsPath())
                    {
                        float radius = 6 * scale;

                        background.AddArc(
                            1 * scale, 1 * scale,
                            radius, radius, 180, 90);

                        background.AddArc(
                            31 * scale - radius,
                            1 * scale,
                            radius, radius, 270, 90);

                        background.AddArc(
                            31 * scale - radius,
                            31 * scale - radius,
                            radius, radius, 0, 90);

                        background.AddArc(
                            1 * scale,
                            31 * scale - radius,
                            radius, radius, 90, 90);

                        background.CloseFigure();

                        using (SolidBrush brush =
                            new SolidBrush(Color.FromArgb(
                                30, 110, 190)))
                        {
                            graphics.FillPath(brush, background);
                        }
                    }

                    using (SolidBrush brush =
                        new SolidBrush(Color.White))
                    {
                        float dotSize = 4 * scale;

                        float[] positions =
                        {
                            8 * scale,
                            14 * scale,
                            20 * scale
                        };

                        foreach (float x in positions)
                        {
                            foreach (float y in positions)
                            {
                                graphics.FillEllipse(
                                    brush,
                                    x,
                                    y,
                                    dotSize,
                                    dotSize);
                            }
                        }
                    }

                    bitmap.Save(path, ImageFormat.Png);
                }

                paths[i] = path;
            }

            return paths;
        }

        [ComRegisterFunction]
        public static void RegisterFunction(Type t)
        {
            string guid = "{" + t.GUID.ToString() + "}";
            using (RegistryKey key = Registry.LocalMachine.CreateSubKey(@"SOFTWARE\SolidWorks\Addins\" + guid))
            {
                key.SetValue(null, 0);
                key.SetValue("Title", "MyPatternMapper");
                key.SetValue("Description", "Pattern Mapper for SOLIDWORKS");
            }
            using (RegistryKey key = Registry.CurrentUser.CreateSubKey(@"Software\SolidWorks\AddInsStartup\" + guid))
                key.SetValue(null, 1);
        }

        [ComUnregisterFunction]
        public static void UnregisterFunction(Type t)
        {
            Registry.LocalMachine.DeleteSubKeyTree(@"SOFTWARE\SolidWorks\Addins\" + "{" + t.GUID.ToString() + "}", false);
            Registry.CurrentUser.DeleteSubKeyTree(@"Software\SolidWorks\AddInsStartup\" + "{" + t.GUID.ToString() + "}", false);
        }

        public bool ConnectToSW(object ThisSW, int Cookie)
        {
            try
            {
                swApp = (SldWorks)ThisSW;
                addinCookie = Cookie;
                swApp.SetAddinCallbackInfo2(0, this, addinCookie);
                activeInstance = this;
                commandManager = swApp.GetCommandManager(addinCookie);
                if (commandManager == null) throw new Exception("Не удалось получить CommandManager.");
                CreateCommandMenu();

                // Подключаем события только после создания собственной вкладки.
                // При открытии/создании детали выбираем стандартную вкладку Features.
                AttachCommandTabEvents();
                RestoreStandardPartTab(swApp.ActiveDoc as ModelDoc2);
                return true;
            }
            catch (Exception ex)
            {
                if (ReferenceEquals(activeInstance, this)) activeInstance = null;
                MessageBox.Show("Ошибка подключения MyPatternMapper:\n\n" + ex,
                    "MyPatternMapper", MessageBoxButtons.OK, MessageBoxIcon.Error);
                return false;
            }
        }

        private void AttachCommandTabEvents()
        {
            if (swApp == null || commandTabEventsAttached) return;
            swApp.FileOpenPostNotify += OnFileOpenPostNotify;
            swApp.FileNewNotify2 += OnFileNewNotify2;
            swApp.ActiveModelDocChangeNotify += OnActiveModelDocChangeNotify;
            commandTabEventsAttached = true;
        }

        private void DetachCommandTabEvents()
        {
            if (swApp == null || !commandTabEventsAttached) return;
            try { swApp.FileOpenPostNotify -= OnFileOpenPostNotify; } catch { }
            try { swApp.FileNewNotify2 -= OnFileNewNotify2; } catch { }
            try { swApp.ActiveModelDocChangeNotify -= OnActiveModelDocChangeNotify; } catch { }
            commandTabEventsAttached = false;
        }

        private int OnFileOpenPostNotify(string fileName)
        {
            try { RestoreStandardPartTab(swApp == null ? null : swApp.ActiveDoc as ModelDoc2); }
            catch (Exception ex) { WriteDiagnosticLog("COMMAND TAB: FileOpenPostNotify error: " + ex.Message); }
            return 0;
        }

        private int OnFileNewNotify2(object newDoc, int docType, string templateName)
        {
            try
            {
                if (docType == (int)swDocumentTypes_e.swDocPART)
                    RestoreStandardPartTab(newDoc as ModelDoc2);
            }
            catch (Exception ex) { WriteDiagnosticLog("COMMAND TAB: FileNewNotify2 error: " + ex.Message); }
            return 0;
        }

        private int OnActiveModelDocChangeNotify()
        {
            try { RestoreStandardPartTab(swApp == null ? null : swApp.ActiveDoc as ModelDoc2); }
            catch (Exception ex) { WriteDiagnosticLog("COMMAND TAB: ActiveModelDocChangeNotify error: " + ex.Message); }
            return 0;
        }

        private void RestoreStandardPartTab(ModelDoc2 model)
        {
            if (model == null || model.GetType() != (int)swDocumentTypes_e.swDocPART) return;
            try
            {
                object tabsObject = model.Extension.GetCommandTabs();
                Array tabs = tabsObject as Array;
                if (tabs == null || tabs.Length == 0)
                {
                    WriteDiagnosticLog("COMMAND TAB: GetCommandTabs returned no tabs for " + model.GetTitle());
                    return;
                }

                int featuresIndex = -1;
                List<string> tabNames = new List<string>();
                int lower = tabs.GetLowerBound(0);
                int upper = tabs.GetUpperBound(0);
                for (int i = lower; i <= upper; i++)
                {
                    string tabName = Convert.ToString(tabs.GetValue(i), CultureInfo.InvariantCulture) ?? "";
                    tabNames.Add(i + "=" + tabName);
                    if (string.Equals(tabName, "Features", StringComparison.OrdinalIgnoreCase) ||
                        string.Equals(tabName, "Элементы", StringComparison.OrdinalIgnoreCase))
                        featuresIndex = i;
                }

                WriteDiagnosticLog("COMMAND TAB: document tabs for " + model.GetTitle() + ": " + string.Join("; ", tabNames));
                if (featuresIndex < 0)
                {
                    WriteDiagnosticLog("COMMAND TAB: Features tab not found in document tab list.");
                    return;
                }

                model.Extension.ActiveCommandTabIndex = featuresIndex;
                int actualIndex = model.Extension.ActiveCommandTabIndex;
                string actualName = "";
                try { actualName = model.Extension.ActiveCommandTab; } catch { }
                WriteDiagnosticLog("COMMAND TAB: requested Features index=" + featuresIndex +
                    "; actual index=" + actualIndex + "; actual name=" + actualName +
                    "; document=" + model.GetTitle());
            }
            catch (Exception ex)
            {
                WriteDiagnosticLog("COMMAND TAB: restore by index failed: " + ex);
            }
        }

        private void CreateCommandMenu()
        {
            int errors = 0;
            commandGroup = commandManager.CreateCommandGroup2(
                CommandGroupID, "MyPatternMapper", "Pattern Mapper",
                "MyPatternMapper commands", -1, true, ref errors);
            if (commandGroup == null)
                throw new Exception("Не удалось создать группу команд. Код: " + errors);

            string[] iconPaths = CreateIconFiles();
            commandGroup.IconList = iconPaths;
            commandGroup.MainIconList = iconPaths;
            commandGroup.ShowInDocumentType = (int)swDocumentTypes_e.swDocPART;
            commandGroup.HasMenu = true;
            commandGroup.HasToolbar = true;

            int index = commandGroup.AddCommandItem2(
                "Pattern Mapper", -1, "Открыть настройки массива на поверхности",
                "Pattern Mapper", 0, "ShowTestMessage", "", 1,
                (int)swCommandItemType_e.swMenuItem |
                (int)swCommandItemType_e.swToolbarItem);
            if (index < 0) throw new Exception("Не удалось добавить кнопку Pattern Mapper.");
            if (!commandGroup.Activate()) throw new Exception("Не удалось активировать группу команд.");

            int partDocumentType = (int)swDocumentTypes_e.swDocPART;
            ICommandTab oldTab = commandManager.GetCommandTab(partDocumentType, "MyPatternMapper");
            if (oldTab != null)
            {
                if (!commandManager.RemoveCommandTab((CommandTab)oldTab))
                    throw new Exception("Не удалось обновить старую вкладку MyPatternMapper.");
                WriteDiagnosticLog("COMMAND TAB: previous MyPatternMapper tab removed before recreation.");
            }

            ICommandTab patternMapperTab = commandManager.AddCommandTab(partDocumentType, "MyPatternMapper");
            if (patternMapperTab == null)
                throw new Exception("SOLIDWORKS не создал вкладку MyPatternMapper.");
            ICommandTabBox tabBox = patternMapperTab.AddCommandTabBox();
            if (tabBox == null)
                throw new Exception("Не удалось создать панель кнопок вкладки MyPatternMapper.");

            int[] commandIds = new int[] { commandGroup.get_CommandID(index) };
            int[] textDisplayStyles = new int[]
            {
                (int)swCommandTabButtonTextDisplay_e.swCommandTabButton_TextBelow
            };
            if (!tabBox.AddCommands(commandIds, textDisplayStyles))
                throw new Exception("Не удалось добавить кнопку Pattern Mapper на вкладку MyPatternMapper.");

            commandGroup.SetToolbarVisibility(true, 0);
            WriteDiagnosticLog("COMMAND TAB: MyPatternMapper tab created; command button added; toolbar visible.");
        }

        // Read-only исследователь штатной модели Sketcher SOLIDWORKS.
        // Ничего не создаёт, не изменяет и не перестраивает в документе.
        public void RunSketchKernelInspector()
        {
            ModelDoc2 model = null;
            try
            {
                model = swApp.ActiveDoc as ModelDoc2;
                if (model == null)
                    throw new Exception("Нет активного документа SOLIDWORKS.");
                if (model.GetType() != (int)swDocumentTypes_e.swDocPART)
                    throw new Exception("Для первого исследования откройте документ Part.");

                Sketch sketch = null;
                try { sketch = model.GetActiveSketch2() as Sketch; } catch { }
                if (sketch == null)
                    throw new Exception("Сначала войдите в редактирование штатного эскиза (Edit Sketch), затем запустите команду снова.");

                WriteDiagnosticLog("========== PATTERN MAPPER ITERATION 50 BEGIN ==========");
                WriteDiagnosticLog("SKETCH INSPECTOR: document=" + model.GetTitle() +
                    "; sketchType=" + sketch.GetType().FullName +
                    "; SOLIDWORKS API read-only inspection.");
                WriteDiagnosticLog("PATTERN MAPPER BUILD: iteration=50; buildId=PM50-20261211-ANALYTIC-GRAPH-01; source=Iteration49; mode=readOnly-inspector; sampledGeometryCreated=false");

                object segmentsObject = null;
                try { segmentsObject = sketch.GetSketchSegments(); }
                catch (Exception ex)
                { WriteDiagnosticLog("SKETCH INSPECTOR: GetSketchSegments ERROR: " + ex.Message); }
                Array segments = segmentsObject as Array;
                int segmentCount = segments == null ? 0 : segments.Length;
                WriteDiagnosticLog("SKETCH INSPECTOR: segmentCount=" + segmentCount);

                if (segments != null)
                {
                    int lower = segments.GetLowerBound(0);
                    int upper = segments.GetUpperBound(0);
                    int ordinal = 0;
                    for (int i = lower; i <= upper; i++)
                    {
                        ISketchSegment segment = segments.GetValue(i) as ISketchSegment;
                        if (segment == null) continue;
                        ordinal++;
                        int type = -1;
                        string id = SafeSketchId(SafeComMethod(segment, "GetID"));
                        double length = double.NaN;
                        bool construction = false;
                        try { type = segment.GetType(); } catch { }
                        try { length = segment.GetLength(); } catch { }
                        try { construction = segment.ConstructionGeometry; } catch { }
                        WriteDiagnosticLog("SKETCH SEGMENT: index=" + ordinal + "; id=" + id +
                            "; swType=" + type + "; clrType=" + ((object)segment).GetType().FullName +
                            "; lengthMeters=" + length.ToString("R", CultureInfo.InvariantCulture) +
                            "; construction=" + construction + "; status=" + SafeComProperty(segment, "Status"));

                        object curveObject = null;
                        try { curveObject = segment.GetCurve(); } catch { }
                        Curve curve = curveObject as Curve;
                        WriteSketchSegmentGeometry(segment, type, id);

                        if (curve != null)
                        {
                            string identity = "unknown";
                            try { identity = curve.Identity().ToString(CultureInfo.InvariantCulture); } catch { }
                            double t0 = double.NaN, t1 = double.NaN;
                            bool closed = false, periodic = false;
                            bool paramsOk = false;
                            try { paramsOk = Convert.ToBoolean(curve.GetEndParams(out t0, out t1, out closed, out periodic)); } catch { }
                            WriteDiagnosticLog("SKETCH CURVE: segmentId=" + id + "; identity=" + identity +
                                "; paramsOK=" + paramsOk + "; t0=" + t0.ToString("R", CultureInfo.InvariantCulture) +
                                "; t1=" + t1.ToString("R", CultureInfo.InvariantCulture) +
                                "; closed=" + closed + "; periodic=" + periodic +
                                "; clrType=" + ((object)curve).GetType().FullName);
                        }
                        else
                        {
                            WriteDiagnosticLog("SKETCH CURVE: segmentId=" + id + "; underlyingCurve=NULL");
                        }

                        object relationsObject = null;
                        try { relationsObject = segment.GetRelations(); } catch { }
                        Array relations = relationsObject as Array;
                        WriteDiagnosticLog("SKETCH SEGMENT RELATIONS: segmentId=" + id +
                            "; count=" + (relations == null ? 0 : relations.Length));
                        if (relations != null)
                        {
                            for (int ri = relations.GetLowerBound(0); ri <= relations.GetUpperBound(0); ri++)
                            {
                                object relation = relations.GetValue(ri);
                                if (relation == null) continue;
                                int relationType = SafeInt(SafeComMethod(relation, "GetRelationType"), -1);
                                object relationEntities = SafeComMethod(relation, "GetEntities");
                                object definitionEntities = SafeComMethod(relation, "GetDefinitionEntities2");
                                WriteDiagnosticLog("SKETCH RELATION: segmentId=" + id +
                                    "; clrType=" + relation.GetType().FullName +
                                    "; relationType=" + relationType +
                                    "; relationTypeName=" + SketchRelationTypeName(relationType) +
                                    "; entitiesCount=" + SafeArrayCount(relationEntities) +
                                    "; definitionEntitiesCount=" + SafeArrayCount(definitionEntities) +
                                    "; declaredEntityCount=" + SafeComProperty(relation, "GetEntitiesCount"));
                                WriteSketchRelationEntities("RELATION ENTITIES", relationEntities);
                                WriteSketchRelationEntities("RELATION DEFINITION ENTITIES", definitionEntities);
                            }
                        }
                    }
                }

                // Iteration 46: exact ellipse arc parameters and native B-spline data.
                // Геометрия не дискретизируется: для каждой сущности сохраняется ссылка
                // на исходную ICurve, аналитические параметры и ordinal-идентификатор.
                NativeSketchImportSnapshot nativeSnapshot = BuildNativeSketchImportSnapshot(sketch);
                WriteNativeSketchImportSnapshot(nativeSnapshot);

                // Iteration 47: convert the native snapshot into a unified, independent
                // analytic model. This remains diagnostic-only; the existing editor,
                // persistence format and production feature pipeline are not switched.
                UnifiedAnalyticSketchModel unifiedModel = UnifiedAnalyticSketchAdapter.Build(nativeSnapshot, 1e-7);
                UnifiedAnalyticSketchValidator.Validate(unifiedModel);
                WriteUnifiedAnalyticSketchModel(unifiedModel);

                // Transfer the native SOLIDWORKS sketch snapshot into the independent C model.
                string nativeImportReport = ImportUnifiedSketchIntoNativeC(unifiedModel);
                WriteDiagnosticLog("SOLIDWORKS SKETCH -> NATIVE C IMPORT:\r\n" + nativeImportReport);

                object pointsObject = null;
                try { pointsObject = sketch.GetSketchPoints2(); }
                catch (Exception ex)
                { WriteDiagnosticLog("SKETCH INSPECTOR: GetSketchPoints2 ERROR: " + ex.Message); }
                Array points = pointsObject as Array;
                WriteDiagnosticLog("SKETCH INSPECTOR: sketchPointCount=" + (points == null ? 0 : points.Length));
                if (points != null)
                {
                    int pIndex = 0;
                    for (int i = points.GetLowerBound(0); i <= points.GetUpperBound(0); i++)
                    {
                        ISketchPoint point = points.GetValue(i) as ISketchPoint;
                        if (point == null) continue;
                        pIndex++;
                        double x = double.NaN, y = double.NaN, z = double.NaN;
                        try { x = point.X; y = point.Y; z = point.Z; } catch { }
                        string pointId = SafeSketchId(SafeComMethod(point, "GetID"));
                        WriteDiagnosticLog("SKETCH POINT: index=" + pIndex + "; id=" + pointId +
                            "; xyzMeters=(" + x.ToString("R", CultureInfo.InvariantCulture) + "," +
                            y.ToString("R", CultureInfo.InvariantCulture) + "," +
                            z.ToString("R", CultureInfo.InvariantCulture) + ")" +
                            "; relations=" + SafeComProperty(point, "GetRelationsCount"));
                        object pointRelations = SafeComMethod(point, "GetRelations");
                        if (pointRelations != null) WriteSketchRelationCollection("POINT RELATIONS", pointRelations);
                    }
                }

                try
                {
                    int contourCount = sketch.GetSketchContourCount();
                    object contourObject = sketch.GetSketchContours();
                    Array contours = contourObject as Array;
                    WriteDiagnosticLog("SKETCH CONTOURS: reportedCount=" + contourCount +
                        "; arrayCount=" + (contours == null ? 0 : contours.Length));
                    if (contours != null)
                    {
                        int ci = 0;
                        for (int i = contours.GetLowerBound(0); i <= contours.GetUpperBound(0); i++)
                        {
                            object contour = contours.GetValue(i);
                            if (contour == null) continue;
                            ci++;
                            object contourSegmentsObject = SafeComMethod(contour, "GetSketchSegments");
                            Array contourSegments = contourSegmentsObject as Array;
                            WriteDiagnosticLog("SKETCH CONTOUR: index=" + ci +
                                "; clrType=" + contour.GetType().FullName +
                                "; segmentCount=" + SafeComProperty(contour, "GetSketchSegmentsCount") +
                                "; isClosed=" + SafeComProperty(contour, "IsClosed") +
                                "; segmentArrayCount=" + (contourSegments == null ? 0 : contourSegments.Length));
                            if (contourSegments != null)
                            {
                                for (int csi = contourSegments.GetLowerBound(0); csi <= contourSegments.GetUpperBound(0); csi++)
                                {
                                    object contourSegment = contourSegments.GetValue(csi);
                                    if (contourSegment == null) continue;
                                    string contourSegmentId = SafeSketchId(SafeComMethod(contourSegment, "GetID"));
                                    int contourSegmentType = SafeInt(SafeComMethod(contourSegment, "GetType"), -1);
                                    WriteDiagnosticLog("SKETCH CONTOUR SEGMENT: contour=" + ci +
                                        "; index=" + (csi - contourSegments.GetLowerBound(0) + 1) +
                                        "; id=" + contourSegmentId + "; swType=" + contourSegmentType +
                                        "; typeName=" + SketchSegmentTypeName(contourSegmentType));
                                }
                            }
                        }
                    }
                }
                catch (Exception ex)
                { WriteDiagnosticLog("SKETCH CONTOURS ERROR: " + ex.Message); }

                try
                {
                    ISketchRelationManager manager = sketch.RelationManager;
                    object allRelationsObject = manager == null ? null : manager.GetRelations((int)swSketchRelationFilterType_e.swAll);
                    Array allRelations = allRelationsObject as Array;
                    WriteDiagnosticLog("SKETCH RELATION MANAGER: allRelations=" + (allRelations == null ? 0 : allRelations.Length));
                    if (allRelations != null)
                    {
                        int relationIndex = 0;
                        for (int ri = allRelations.GetLowerBound(0); ri <= allRelations.GetUpperBound(0); ri++)
                        {
                            object relation = allRelations.GetValue(ri);
                            if (relation == null) continue;
                            relationIndex++;
                            int relationType = SafeInt(SafeComMethod(relation, "GetRelationType"), -1);
                            object entities = SafeComMethod(relation, "GetEntities");
                            object definition = SafeComMethod(relation, "GetDefinitionEntities2");
                            WriteDiagnosticLog("SKETCH MANAGER RELATION: index=" + relationIndex +
                                "; type=" + relationType + "; typeName=" + SketchRelationTypeName(relationType) +
                                "; entities=" + SafeArrayCount(entities) +
                                "; definitionEntities=" + SafeArrayCount(definition));
                            WriteSketchRelationEntities("MANAGER RELATION ENTITIES", entities);
                            WriteSketchRelationEntities("MANAGER RELATION DEFINITION", definition);
                        }
                    }
                }
                catch (Exception ex)
                { WriteDiagnosticLog("SKETCH RELATION MANAGER NOTE: " + ex.Message); }

                WriteDiagnosticLog("SKETCH INSPECTOR SUMMARY: segments=" + segmentCount +
                    "; points=" + (points == null ? 0 : points.Length) +
                    "; contours=" + SafeSketchContourCount(sketch));
                WriteDiagnosticLog("========== PATTERN MAPPER ITERATION 50 END ==========");
                MessageBox.Show("Исследование штатного эскиза завершено.",
                    "Sketch Kernel Inspector",
                    MessageBoxButtons.OK, MessageBoxIcon.Information);
            }
            catch (Exception ex)
            {
                WriteDiagnosticLog("SKETCH INSPECTOR ERROR: " + ex);
                MessageBox.Show("Не удалось исследовать эскиз:\n\n" + ex.Message,
                    "Sketch Kernel Inspector", MessageBoxButtons.OK, MessageBoxIcon.Warning);
            }
        }

        private NativeSketchImportSnapshot BuildNativeSketchImportSnapshot(Sketch sketch)
        {
            NativeSketchImportSnapshot snapshot = new NativeSketchImportSnapshot();
            object rawSegments = null;
            try { rawSegments = sketch.GetSketchSegments(); } catch { }
            Array segments = rawSegments as Array;
            if (segments != null)
            {
                int ordinal = 0;
                for (int i = segments.GetLowerBound(0); i <= segments.GetUpperBound(0); i++)
                {
                    ISketchSegment segment = segments.GetValue(i) as ISketchSegment;
                    if (segment == null) continue;
                    ordinal++;
                    NativeSketchEntityRecord record = new NativeSketchEntityRecord();
                    record.Ordinal = ordinal;
                    record.NativeId = SafeSketchId(SafeComMethod(segment, "GetID"));
                    record.SwType = SafeInt(SafeComMethod(segment, "GetType"), -1);
                    record.TypeName = SketchSegmentTypeName(record.SwType);
                    record.IsConstruction = false;
                    try { record.IsConstruction = segment.ConstructionGeometry; } catch { }
                    record.NativeCurve = null;
                    try { record.NativeCurve = segment.GetCurve(); } catch { }
                    record.CurveIdentity = SafeSketchId(SafeComMethod(record.NativeCurve, "Identity"));

                    if (record.SwType == 0)
                    {
                        record.Start = ReadSketchPoint(SafeComMethod(segment, "GetStartPoint2"));
                        record.End = ReadSketchPoint(SafeComMethod(segment, "GetEndPoint2"));
                    }
                    else if (record.SwType == 1)
                    {
                        record.Center = ReadSketchPoint(SafeComMethod(segment, "GetCenterPoint2"));
                        record.Start = ReadSketchPoint(SafeComMethod(segment, "GetStartPoint2"));
                        record.End = ReadSketchPoint(SafeComMethod(segment, "GetEndPoint2"));
                        record.Radius = SafeDouble(SafeComMethod(segment, "GetRadius"));
                        record.RotationDirection = SafeSketchId(SafeComMethod(segment, "GetRotationDir"));
                        record.IsFullCircle = SafeBool(SafeComMethod(segment, "IsCircle"));
                    }
                    else if (record.SwType == 2)
                    {
                        record.Center = ReadSketchPoint(SafeComMethod(segment, "GetCenterPoint2"));
                        record.MajorPoint = ReadSketchPoint(SafeComMethod(segment, "GetMajorPoint2"));
                        record.MinorPoint = ReadSketchPoint(SafeComMethod(segment, "GetMinorPoint2"));
                        record.Start = ReadSketchPoint(SafeComMethod(segment, "GetStartPoint2"));
                        record.End = ReadSketchPoint(SafeComMethod(segment, "GetEndPoint2"));
                        record.RotationDirection = SafeSketchId(SafeComMethod(segment, "GetRotationDir"));
                        record.IsFullEllipse = record.Start != null && record.End != null &&
                            Distance3(record.Start, record.End) <= 1e-9;
                        ComputeEllipseArcParameters(record);
                    }
                    else if (record.SwType == 3)
                    {
                        record.Start = ReadSketchPoint(SafeComMethod(segment, "GetStartPoint2"));
                        record.End = ReadSketchPoint(SafeComMethod(segment, "GetEndPoint2"));
                        // Exact B-spline/NURBS data from ICurve.GetBCurveParams.
                        // This is the native control polygon + knot vector, not tessellation.
                        record.NativeSplineCurvePreserved = record.NativeCurve != null;
                        ExtractNativeBSplineParameters(record);
                    }

                    snapshot.Entities.Add(record);
                }
            }

            object rawContours = null;
            try { rawContours = sketch.GetSketchContours(); } catch { }
            Array contours = rawContours as Array;
            if (contours != null)
            {
                int contourOrdinal = 0;
                for (int i = contours.GetLowerBound(0); i <= contours.GetUpperBound(0); i++)
                {
                    object contour = contours.GetValue(i);
                    if (contour == null) continue;
                    contourOrdinal++;
                    NativeSketchContourRecord cr = new NativeSketchContourRecord();
                    cr.Ordinal = contourOrdinal;
                    cr.IsClosed = SafeBool(SafeComPropertyObject(contour, "IsClosed"));
                    object contourSegmentsObject = SafeComMethod(contour, "GetSketchSegments");
                    Array contourSegments = contourSegmentsObject as Array;
                    if (contourSegments != null)
                    {
                        for (int si = contourSegments.GetLowerBound(0); si <= contourSegments.GetUpperBound(0); si++)
                        {
                            object nativeSegment = contourSegments.GetValue(si);
                            if (nativeSegment == null) continue;
                            cr.EntityOrdinals.Add(FindNativeEntityOrdinal(snapshot.Entities, nativeSegment));
                        }
                    }
                    snapshot.Contours.Add(cr);
                }
            }
            // Preserve native sketch constraints in the same import snapshot.
            try
            {
                ISketchRelationManager manager = sketch.RelationManager;
                Array relations = manager == null ? null :
                    manager.GetRelations((int)swSketchRelationFilterType_e.swAll) as Array;
                if (relations != null)
                {
                    for (int ri = relations.GetLowerBound(0); ri <= relations.GetUpperBound(0); ri++)
                    {
                        object relation = relations.GetValue(ri);
                        if (relation == null) continue;
                        NativeSketchRelationRecord rr = new NativeSketchRelationRecord();
                        rr.Type = SafeInt(SafeComMethod(relation, "GetRelationType"), -1);
                        rr.Name = SketchRelationTypeName(rr.Type);
                        Array related = SafeComMethod(relation, "GetEntities") as Array;
                        if (related != null)
                        {
                            for (int ei = related.GetLowerBound(0); ei <= related.GetUpperBound(0); ei++)
                            {
                                object item = related.GetValue(ei);
                                if (item == null) continue;
                                int itemType = SafeInt(SafeComMethod(item, "GetType"), -1);
                                string itemId = SafeSketchId(SafeComMethod(item, "GetID"));
                                int entityOrdinal = -1;
                                for (int si = 0; si < snapshot.Entities.Count; si++)
                                {
                                    NativeSketchEntityRecord candidate = snapshot.Entities[si];
                                    if (candidate.SwType == itemType && candidate.NativeId == itemId)
                                    { entityOrdinal = candidate.Ordinal; break; }
                                }
                                if (entityOrdinal > 0)
                                {
                                    if (!rr.EntityOrdinals.Contains(entityOrdinal))
                                        rr.EntityOrdinals.Add(entityOrdinal);
                                }
                                else
                                {
                                    NativeSketchPointRecord point = ReadSketchPoint(item);
                                    if (point != null) rr.Points.Add(point);
                                    else rr.UnresolvedEntityCount++;
                                }
                            }
                        }
                        snapshot.Relations.Add(rr);
                    }
                }
            }
            catch (Exception ex)
            {
                snapshot.RelationReadWarning = ex.GetType().Name + ": " + ex.Message;
            }

            return snapshot;
        }

        private void WriteNativeSketchImportSnapshot(NativeSketchImportSnapshot snapshot)
        {
            WriteDiagnosticLog("NATIVE ANALYTIC IMPORT: entities=" + snapshot.Entities.Count +
                "; contours=" + snapshot.Contours.Count + "; relations=" + snapshot.Relations.Count +
                "; sampledGeometryCreated=false");
            if (!String.IsNullOrEmpty(snapshot.RelationReadWarning))
                WriteDiagnosticLog("NATIVE RELATION IMPORT WARNING: " + snapshot.RelationReadWarning);
            for (int i = 0; i < snapshot.Entities.Count; i++)
            {
                NativeSketchEntityRecord e = snapshot.Entities[i];
                WriteDiagnosticLog("NATIVE IMPORT ENTITY: ordinal=" + e.Ordinal +
                    "; nativeId=" + e.NativeId + "; type=" + e.TypeName +
                    "; construction=" + e.IsConstruction +
                    "; curveIdentity=" + e.CurveIdentity +
                    "; nativeCurvePreserved=" + (e.NativeCurve != null));
                if (e.Start != null) WriteDiagnosticLog("NATIVE IMPORT START: entity=" + e.Ordinal + "; " + e.Start.ToLogString());
                if (e.End != null) WriteDiagnosticLog("NATIVE IMPORT END: entity=" + e.Ordinal + "; " + e.End.ToLogString());
                if (e.Center != null) WriteDiagnosticLog("NATIVE IMPORT CENTER: entity=" + e.Ordinal + "; " + e.Center.ToLogString());
                if (e.MajorPoint != null) WriteDiagnosticLog("NATIVE IMPORT MAJOR: entity=" + e.Ordinal + "; " + e.MajorPoint.ToLogString());
                if (e.MinorPoint != null) WriteDiagnosticLog("NATIVE IMPORT MINOR: entity=" + e.Ordinal + "; " + e.MinorPoint.ToLogString());
                WriteDiagnosticLog("NATIVE IMPORT PARAMETERS: entity=" + e.Ordinal +
                    "; radiusMeters=" + e.Radius.ToString("R", CultureInfo.InvariantCulture) +
                    "; rotation=" + e.RotationDirection +
                    "; fullCircle=" + e.IsFullCircle +
                    "; fullEllipse=" + e.IsFullEllipse +
                    "; ellipseStartRad=" + FormatNativeDouble(e.EllipseStartParameter) +
                    "; ellipseEndRad=" + FormatNativeDouble(e.EllipseEndParameter) +
                    "; ellipseSweepRad=" + FormatNativeDouble(e.EllipseSweep) +
                    "; ellipseParameterStatus=" + e.EllipseParameterStatus +
                    "; splineCurvePreserved=" + e.NativeSplineCurvePreserved +
                    "; splineParams=" + e.SplineParameterData);
                if (e.SplineControlPoints != null)
                    WriteDiagnosticLog("NATIVE SPLINE DATA: entity=" + e.Ordinal +
                        "; dimension=" + e.SplineDimension + "; order=" + e.SplineOrder +
                        "; controlPointCount=" + e.SplineControlPointCount +
                        "; periodicity=" + e.SplinePeriodicity +
                        "; knotCount=" + (e.SplineKnots == null ? 0 : e.SplineKnots.Length) +
                        "; controlValueCount=" + e.SplineControlPoints.Length +
                        "; knots=" + FormatNativeArray(e.SplineKnots) +
                        "; controlValues=" + FormatNativeArray(e.SplineControlPoints));
            }
            for (int i = 0; i < snapshot.Contours.Count; i++)
            {
                NativeSketchContourRecord c = snapshot.Contours[i];
                WriteDiagnosticLog("NATIVE IMPORT CONTOUR: ordinal=" + c.Ordinal +
                    "; closed=" + c.IsClosed +
                    "; entityOrdinals=" + string.Join(",", c.EntityOrdinals.Select(x => x.ToString(CultureInfo.InvariantCulture)).ToArray()));
            }
        }

        private void WriteUnifiedAnalyticSketchModel(UnifiedAnalyticSketchModel model)
        {
            WriteDiagnosticLog("UNIFIED ANALYTIC MODEL BUILD: iteration=50; buildId=PM50-20261211-ANALYTIC-GRAPH-01; validator=extended-contour-relation-nurbs-v1");
            WriteDiagnosticLog("UNIFIED ANALYTIC MODEL: entities=" + model.Entities.Count +
                "; contours=" + model.Contours.Count + "; nodes=" + model.Nodes.Count + "; relations=" + model.Relations.Count +
                "; sampledGeometryCreated=false; source=NativeSketchImportSnapshot");
            foreach (UnifiedAnalyticEntity entity in model.Entities)
            {
                WriteDiagnosticLog("UNIFIED ANALYTIC ENTITY: ordinal=" + entity.Ordinal +
                    "; kind=" + entity.Kind + "; startNode=" + (entity.StartNode == null ? "none" : entity.StartNode.Id.ToString(CultureInfo.InvariantCulture)) +
                    "; endNode=" + (entity.EndNode == null ? "none" : entity.EndNode.Id.ToString(CultureInfo.InvariantCulture)) +
                    "; isClosed=" + entity.IsClosed + "; nativeId=" + entity.NativeId +
                    "; nurbs=" + (entity.Nurbs == null ? "none" : entity.Nurbs.ToLogString()));
            }
            foreach (UnifiedAnalyticContour contour in model.Contours)
                WriteDiagnosticLog("UNIFIED ANALYTIC CONTOUR: ordinal=" + contour.Ordinal +
                    "; closed=" + contour.IsClosed + "; entityOrdinals=" +
                    string.Join(",", contour.EntityOrdinals.Select(x => x.ToString(CultureInfo.InvariantCulture)).ToArray()) +
                    "; topologyValid=" + contour.TopologyValid + "; note=" + contour.ValidationNote);
            foreach (UnifiedAnalyticNode node in model.Nodes)
                WriteDiagnosticLog("UNIFIED ANALYTIC NODE: id=" + node.Id + "; xyzMeters=" + node.Point.ToLogString() +
                    "; incidentEntities=" + string.Join(",", node.IncidentEntityOrdinals.Select(x => x.ToString(CultureInfo.InvariantCulture)).ToArray()));
            foreach (UnifiedAnalyticRelation relation in model.Relations)
                WriteDiagnosticLog("UNIFIED ANALYTIC RELATION: type=" + relation.TypeName +
                    "; apiType=" + relation.Type +
                    "; entities=" + String.Join(",", relation.EntityOrdinals.Select(x => x.ToString(CultureInfo.InvariantCulture)).ToArray()) +
                    "; points=" + relation.Points.Count +
                    "; pointNodeIds=" + String.Join(",", relation.PointNodeIds.Select(x => x.ToString(CultureInfo.InvariantCulture)).ToArray()) +
                    "; unresolved=" + relation.UnresolvedEntityCount +
                    "; constraintIndependentFromTopology=true");
            WriteDiagnosticLog("UNIFIED ANALYTIC GRAPH SEMANTICS: topologyNodesAreNotConstraints=true; coincidentRelationsAreImportedOnlyWhenPresentInNativeSketch=true; sampledGeometryCreated=false");
            WriteDiagnosticLog("UNIFIED ANALYTIC VALIDATION: errors=" + model.ValidationErrors.Count +
                "; warnings=" + model.ValidationWarnings.Count +
                "; errorsText=" + string.Join(" | ", model.ValidationErrors.ToArray()) +
                "; warningsText=" + string.Join(" | ", model.ValidationWarnings.ToArray()));
        }

        // Copies the supported analytic subset into Native C Geometry API v2.
        // SOLIDWORKS uses metres; the 2D kernel currently uses millimetres.
        // Topology nodes are shared points. Circle/arc centres and ellipse axes
        // are additional model points. Unsupported curves are reported, never tessellated.
        private static string ImportUnifiedSketchIntoNativeC(UnifiedAnalyticSketchModel model)
        {
            if (model == null) throw new ArgumentNullException("model");

            Dictionary<int, ulong> pointIds = new Dictionary<int, ulong>();
            Dictionary<int, ulong> curveIds = new Dictionary<int, ulong>();
            List<string> skipped = new List<string>();
            List<string> constraintWarnings = new List<string>();
            int importedCurves = 0, importedConstraints = 0;

            using (MyPatternMapper.Geometry.GeometryDocument native =
                new MyPatternMapper.Geometry.GeometryDocument())
            {
                foreach (UnifiedAnalyticNode node in model.Nodes)
                {
                    if (node == null || !node.Point.IsFinite) continue;
                    pointIds[node.Id] = native.AddPoint(node.Point.X * 1000.0, node.Point.Y * 1000.0);
                }

                foreach (UnifiedAnalyticEntity entity in model.Entities)
                {
                    try
                    {
                        ulong nativeCurveId;
                        if (entity.Kind == "Line")
                        {
                            if (entity.StartNode == null || entity.EndNode == null ||
                                !pointIds.ContainsKey(entity.StartNode.Id) || !pointIds.ContainsKey(entity.EndNode.Id))
                                throw new InvalidOperationException("Не найдены общие узлы концов линии.");
                            nativeCurveId = native.AddLine(pointIds[entity.StartNode.Id], pointIds[entity.EndNode.Id]);
                        }
                        else if (entity.Kind == "Circle" || entity.Kind == "CircularArc")
                        {
                            if (!entity.Center.IsFinite || !AnalyticFinite.IsFinite(entity.Radius) || entity.Radius <= 0)
                                throw new InvalidOperationException("Некорректный центр или радиус.");
                            ulong center = native.AddPoint(entity.Center.X * 1000.0, entity.Center.Y * 1000.0);
                            if (entity.Kind == "Circle")
                                nativeCurveId = native.AddCircle(center, entity.Radius * 1000.0);
                            else
                            {
                                if (!entity.StartPoint.IsFinite || !entity.EndPoint.IsFinite)
                                    throw new InvalidOperationException("Не заданы концы дуги.");
                                ulong start = native.AddPoint(entity.StartPoint.X * 1000.0, entity.StartPoint.Y * 1000.0);
                                ulong end = native.AddPoint(entity.EndPoint.X * 1000.0, entity.EndPoint.Y * 1000.0);
                                nativeCurveId = native.AddArc(center, start, end);
                            }
                        }
                        else if (entity.Kind == "Ellipse")
                        {
                            if (!entity.Center.IsFinite || !entity.AxisU.IsFinite || !entity.AxisV.IsFinite)
                                throw new InvalidOperationException("Некорректные параметры эллипса.");
                            double a = Math.Sqrt(entity.AxisU.X * entity.AxisU.X + entity.AxisU.Y * entity.AxisU.Y);
                            double b = Math.Sqrt(entity.AxisV.X * entity.AxisV.X + entity.AxisV.Y * entity.AxisV.Y);
                            AnalyticVector3 majorAxis = a >= b ? entity.AxisU : entity.AxisV;
                            double minor = Math.Min(a, b);
                            if (minor <= 1e-12) throw new InvalidOperationException("Нулевая малая полуось.");
                            ulong center = native.AddPoint(entity.Center.X * 1000.0, entity.Center.Y * 1000.0);
                            ulong major = native.AddPoint(
                                (entity.Center.X + majorAxis.X) * 1000.0,
                                (entity.Center.Y + majorAxis.Y) * 1000.0);
                            nativeCurveId = native.AddEllipse(center, major, minor * 1000.0);
                        }
                        else
                        {
                            skipped.Add("entity " + entity.Ordinal + " (" + entity.Kind +
                                "): API v2 пока не принимает этот тип без потери аналитических данных.");
                            continue;
                        }

                        curveIds[entity.Ordinal] = nativeCurveId;
                        importedCurves++;
                    }
                    catch (Exception ex)
                    {
                        skipped.Add("entity " + entity.Ordinal + " (" + entity.Kind + "): " + ex.Message);
                    }
                }

                foreach (UnifiedAnalyticRelation relation in model.Relations)
                {
                    try
                    {
                        uint kind = 0;
                        ulong pointA = 0, pointB = 0, curveA = 0, curveB = 0;
                        if (relation.UnresolvedEntityCount != 0)
                            throw new InvalidOperationException("Есть неразрешённые ссылки на сущности.");

                        if (relation.Type == 4) kind = MyPatternMapper.Geometry.GeometryDocument.Horizontal;
                        else if (relation.Type == 5) kind = MyPatternMapper.Geometry.GeometryDocument.Vertical;
                        else if (relation.Type == 7) kind = MyPatternMapper.Geometry.GeometryDocument.Parallel;
                        else if (relation.Type == 8) kind = MyPatternMapper.Geometry.GeometryDocument.Perpendicular;
                        else if (relation.Type == 6) kind = MyPatternMapper.Geometry.GeometryDocument.Tangent;
                        else if (relation.Type == 9)
                        {
                            kind = MyPatternMapper.Geometry.GeometryDocument.Coincident;
                            List<ulong> nodes = relation.PointNodeIds.Where(id => id > 0 && pointIds.ContainsKey(id))
                                .Select(id => pointIds[id]).Distinct().ToList();
                            if (nodes.Count < 2) throw new InvalidOperationException("Не удалось сопоставить две точки Coincident.");
                            pointA = nodes[0]; pointB = nodes[1];
                        }
                        else if (relation.Type == 17)
                        {
                            kind = MyPatternMapper.Geometry.GeometryDocument.Fixed;
                            ulong fixedNode = relation.PointNodeIds.Where(id => id > 0 && pointIds.ContainsKey(id))
                                .Select(id => pointIds[id]).FirstOrDefault();
                            if (fixedNode == 0) throw new InvalidOperationException("Fixed не привязан к топологическому узлу.");
                            pointA = fixedNode;
                        }
                        else if (relation.Type == 14)
                            kind = MyPatternMapper.Geometry.GeometryDocument.Equal;
                        else
                            continue; // Relation is known to SOLIDWORKS but not represented by API v2.

                        if (relation.EntityOrdinals.Count > 0)
                        {
                            int first = relation.EntityOrdinals[0];
                            if (!curveIds.ContainsKey(first))
                                throw new InvalidOperationException("Первая кривая не импортирована.");
                            curveA = curveIds[first];
                        }
                        if (relation.EntityOrdinals.Count > 1)
                        {
                            int second = relation.EntityOrdinals[1];
                            if (!curveIds.ContainsKey(second))
                                throw new InvalidOperationException("Вторая кривая не импортирована.");
                            curveB = curveIds[second];
                        }

                        if ((kind == MyPatternMapper.Geometry.GeometryDocument.Parallel ||
                             kind == MyPatternMapper.Geometry.GeometryDocument.Perpendicular ||
                             kind == MyPatternMapper.Geometry.GeometryDocument.Tangent ||
                             kind == MyPatternMapper.Geometry.GeometryDocument.Equal) &&
                            (curveA == 0 || curveB == 0))
                            throw new InvalidOperationException("Ограничению требуются две импортированные кривые.");

                        native.AddConstraint(kind, pointA, pointB, curveA, curveB, 0.0);
                        importedConstraints++;
                    }
                    catch (Exception ex)
                    {
                        constraintWarnings.Add(relation.TypeName + ": " + ex.Message);
                    }
                }

                // Read back every successfully imported curve to verify the ABI and references.
                for (ulong i = 0; i < native.CurveCount; i++)
                {
                    MyPatternMapper.Geometry.GeometryDocument.CurveInfo info = native.GetCurve(i);
                    if (info.Id == 0) throw new InvalidOperationException("C-ядро вернуло кривую без ID.");
                }

                StringBuilder report = new StringBuilder();
                report.AppendLine("Импорт штатного эскиза SOLIDWORKS → Native C Geometry API v2");
                report.AppendLine("Узлов-точек: " + native.PointCount);
                report.AppendLine("Кривых передано: " + importedCurves + " из " + model.Entities.Count);
                report.AppendLine("Кривых прочитано обратно: " + native.CurveCount);
                report.AppendLine("Ограничений передано: " + importedConstraints + " из " + model.Relations.Count);
                report.AppendLine("Единицы: миллиметры; исходный эскиз SOLIDWORKS не изменялся.");

                if (skipped.Count > 0)
                {
                    report.AppendLine();
                    report.AppendLine("Пропущенные кривые (без аппроксимации):");
                    foreach (string item in skipped) report.AppendLine("- " + item);
                }
                if (constraintWarnings.Count > 0)
                {
                    report.AppendLine();
                    report.AppendLine("Не переданные ограничения:");
                    foreach (string item in constraintWarnings) report.AppendLine("- " + item);
                }
                return report.ToString();
            }
        }

        private static string FormatNativeDouble(double value)
        {
            return double.IsNaN(value) ? "n/a" : value.ToString("R", CultureInfo.InvariantCulture);
        }

        private static string FormatNativeArray(double[] values)
        {
            if (values == null) return "null";
            return string.Join(",", values.Select(v => v.ToString("R", CultureInfo.InvariantCulture)).ToArray());
        }

        private static double NormalizeAnglePositive(double angle)
        {
            double twoPi = Math.PI * 2.0;
            angle %= twoPi;
            if (angle < 0.0) angle += twoPi;
            return angle;
        }

        private static void ComputeEllipseArcParameters(NativeSketchEntityRecord record)
        {
            if (record == null) return;
            record.EllipseStartParameter = double.NaN;
            record.EllipseEndParameter = double.NaN;
            record.EllipseSweep = double.NaN;
            record.EllipseParameterStatus = "insufficientData";
            if (record.Center == null || record.MajorPoint == null ||
                record.MinorPoint == null || record.Start == null || record.End == null)
                return;

            // Major/minor points are points on the two ellipse axes. Solve the
            // 2x2 Gram system so the calculation also tolerates tiny non-orthogonality.
            double ax = record.MajorPoint.X - record.Center.X;
            double ay = record.MajorPoint.Y - record.Center.Y;
            double az = record.MajorPoint.Z - record.Center.Z;
            double bx = record.MinorPoint.X - record.Center.X;
            double by = record.MinorPoint.Y - record.Center.Y;
            double bz = record.MinorPoint.Z - record.Center.Z;
            double aa = ax * ax + ay * ay + az * az;
            double bb = bx * bx + by * by + bz * bz;
            double ab = ax * bx + ay * by + az * bz;
            double determinant = aa * bb - ab * ab;
            if (aa <= 1e-24 || bb <= 1e-24 || Math.Abs(determinant) <= 1e-30)
            {
                record.EllipseParameterStatus = "degenerateAxisBasis";
                return;
            }

            double startU, startV, endU, endV;
            if (!TryEllipseCoordinates(record.Start, record.Center, ax, ay, az, bx, by, bz,
                aa, bb, ab, determinant, out startU, out startV) ||
                !TryEllipseCoordinates(record.End, record.Center, ax, ay, az, bx, by, bz,
                aa, bb, ab, determinant, out endU, out endV))
            {
                record.EllipseParameterStatus = "coordinateSolveFailed";
                return;
            }

            double t0 = NormalizeAnglePositive(Math.Atan2(startV, startU));
            double t1 = NormalizeAnglePositive(Math.Atan2(endV, endU));
            int direction = 0;
            int.TryParse(record.RotationDirection, NumberStyles.Integer,
                CultureInfo.InvariantCulture, out direction);
            if (direction == 0) direction = 1;

            double sweep;
            if (record.IsFullEllipse)
                sweep = direction * Math.PI * 2.0;
            else if (direction > 0)
                sweep = NormalizeAnglePositive(t1 - t0);
            else
                sweep = -NormalizeAnglePositive(t0 - t1);

            record.EllipseStartParameter = t0;
            record.EllipseEndParameter = t1;
            record.EllipseSweep = sweep;
            record.EllipseParameterStatus = "ok;direction=" + direction +
                ";startResidualMeters=" + FormatNativeDouble(EllipseEndpointResidual(record.Start,
                    record.Center, ax, ay, az, bx, by, bz, t0)) +
                ";endResidualMeters=" + FormatNativeDouble(EllipseEndpointResidual(record.End,
                    record.Center, ax, ay, az, bx, by, bz, t1));
        }

        private static bool TryEllipseCoordinates(NativeSketchPointRecord point,
            NativeSketchPointRecord center, double ax, double ay, double az,
            double bx, double by, double bz, double aa, double bb, double ab,
            double determinant, out double u, out double v)
        {
            double dx = point.X - center.X, dy = point.Y - center.Y, dz = point.Z - center.Z;
            double ad = ax * dx + ay * dy + az * dz;
            double bd = bx * dx + by * dy + bz * dz;
            u = (ad * bb - bd * ab) / determinant;
            v = (bd * aa - ad * ab) / determinant;
            return !(double.IsNaN(u) || double.IsInfinity(u) || double.IsNaN(v) || double.IsInfinity(v));
        }

        private static double EllipseEndpointResidual(NativeSketchPointRecord point,
            NativeSketchPointRecord center, double ax, double ay, double az,
            double bx, double by, double bz, double parameter)
        {
            double x = center.X + ax * Math.Cos(parameter) + bx * Math.Sin(parameter);
            double y = center.Y + ay * Math.Cos(parameter) + by * Math.Sin(parameter);
            double z = center.Z + az * Math.Cos(parameter) + bz * Math.Sin(parameter);
            double dx = point.X - x, dy = point.Y - y, dz = point.Z - z;
            return Math.Sqrt(dx * dx + dy * dy + dz * dz);
        }

        private static int ReadPackedInt(double packed, int byteOffset)
        {
            byte[] bytes = BitConverter.GetBytes(packed);
            return BitConverter.ToInt32(bytes, byteOffset);
        }

        private static void ExtractNativeBSplineParameters(NativeSketchEntityRecord record)
        {
            record.SplineParameterData = "nativeCurveUnavailable";
            if (record.NativeCurve == null) return;
            try
            {
                // GetBCurveParams(false) returns the native B-curve parameterization:
                // packed dimension/order, packed control-point count/periodicity,
                // knot vector, then homogeneous control points (x,y,z[,w]).
                object raw = record.NativeCurve.GetType().InvokeMember("GetBCurveParams",
                    System.Reflection.BindingFlags.InvokeMethod, null, record.NativeCurve,
                    new object[] { false });
                double[] data = raw as double[];
                if (data == null || data.Length < 2)
                {
                    record.SplineParameterData = "GetBCurveParamsReturnedNoDoubleArray";
                    return;
                }

                int dimension = ReadPackedInt(data[0], 0);
                int order = ReadPackedInt(data[0], 4);
                int controlCount = ReadPackedInt(data[1], 0);
                int periodicity = ReadPackedInt(data[1], 4);
                if (dimension < 2 || dimension > 4 || order < 2 ||
                    controlCount < 2 || controlCount > 100000)
                {
                    record.SplineParameterData = "invalidPackedHeader;rawCount=" + data.Length +
                        ";header=" + FormatNativeDouble(data[0]) + "," + FormatNativeDouble(data[1]);
                    return;
                }

                int knotCount = periodicity == 1 ? controlCount + 1 : controlCount + order;
                int controlValueCount = controlCount * dimension;
                int expectedCount = 2 + knotCount + controlValueCount;
                if (knotCount < 0 || expectedCount > data.Length)
                {
                    record.SplineParameterData = "packedLengthMismatch;rawCount=" + data.Length +
                        ";expected=" + expectedCount + ";dimension=" + dimension +
                        ";order=" + order + ";controlCount=" + controlCount +
                        ";periodicity=" + periodicity;
                    return;
                }

                record.SplineDimension = dimension;
                record.SplineOrder = order;
                record.SplineControlPointCount = controlCount;
                record.SplinePeriodicity = periodicity;
                record.SplineKnots = new double[knotCount];
                Array.Copy(data, 2, record.SplineKnots, 0, knotCount);
                record.SplineControlPoints = new double[controlValueCount];
                Array.Copy(data, 2 + knotCount, record.SplineControlPoints, 0, controlValueCount);
                record.SplineParameterData = "exactBCurveParams;rawCount=" + data.Length +
                    ";parsedCount=" + expectedCount + ";extraValues=" + (data.Length - expectedCount);
            }
            catch (Exception ex)
            {
                record.SplineParameterData = "GetBCurveParamsFailed:" + ex.GetType().Name + ":" + ex.Message;
            }
        }

        private static NativeSketchPointRecord ReadSketchPoint(object pointObject)
        {
            if (pointObject == null) return null;
            double x = SafeDouble(SafeComPropertyObject(pointObject, "X"));
            double y = SafeDouble(SafeComPropertyObject(pointObject, "Y"));
            double z = SafeDouble(SafeComPropertyObject(pointObject, "Z"));
            if (double.IsNaN(x) || double.IsNaN(y) || double.IsNaN(z)) return null;
            return new NativeSketchPointRecord(x, y, z, SafeSketchId(SafeComMethod(pointObject, "GetID")));
        }

        private static double Distance3(NativeSketchPointRecord a, NativeSketchPointRecord b)
        {
            if (a == null || b == null) return double.PositiveInfinity;
            double dx = a.X - b.X, dy = a.Y - b.Y, dz = a.Z - b.Z;
            return Math.Sqrt(dx * dx + dy * dy + dz * dz);
        }

        private static bool SafeBool(object value)
        {
            try { return Convert.ToBoolean(value, CultureInfo.InvariantCulture); }
            catch { return false; }
        }

        private static int FindNativeEntityOrdinal(List<NativeSketchEntityRecord> entities, object nativeSegment)
        {
            for (int i = 0; i < entities.Count; i++)
            {
                // COM wrapper identity may differ, so use native ID plus type as a diagnostic
                // association only; ordinal remains unique inside this snapshot.
                string id = SafeSketchId(SafeComMethod(nativeSegment, "GetID"));
                int type = SafeInt(SafeComMethod(nativeSegment, "GetType"), -1);
                if (entities[i].NativeId == id && entities[i].SwType == type) return entities[i].Ordinal;
            }
            return -1;
        }

        private static string SafeSketchId(object idObject)
        {
            Array idArray = idObject as Array;
            if (idArray != null)
            {
                List<string> parts = new List<string>();
                for (int i = idArray.GetLowerBound(0); i <= idArray.GetUpperBound(0); i++)
                {
                    object part = idArray.GetValue(i);
                    parts.Add(part == null ? "null" : Convert.ToString(part, CultureInfo.InvariantCulture));
                }
                return "[" + string.Join(",", parts.ToArray()) + "]";
            }
            return idObject == null ? "n/a" : Convert.ToString(idObject, CultureInfo.InvariantCulture);
        }

        private static int SafeInt(object value, int fallback)
        {
            try { return Convert.ToInt32(value, CultureInfo.InvariantCulture); }
            catch { return fallback; }
        }

        private static string SketchSegmentTypeName(int type)
        {
            switch (type)
            {
                case 0: return "LINE";
                case 1: return "ARC";
                case 2: return "ELLIPSE";
                case 3: return "SPLINE";
                case 4: return "TEXT";
                case 5: return "PARABOLA";
                default: return "UNKNOWN";
            }
        }

        private static string SketchRelationTypeName(int type)
        {
            // Names are deliberately diagnostic labels; numeric API value is always logged too.
            switch (type)
            {
                case 6: return "TANGENT";
                case 9: return "COINCIDENT";
                case 28: return "CORADIAL";
                case 7: return "PARALLEL";
                case 8: return "PERPENDICULAR";
                case 10: return "CONCENTRIC";
                case 11: return "SYMMETRIC";
                case 17: return "FIXED";
                case 4: return "HORIZONTAL";
                case 5: return "VERTICAL";
                case 14: return "SAME_LENGTH";
                case 27: return "COLINEAR";
                case 42: return "MERGE_POINTS";
                default: return "API_ENUM_" + type;
            }
        }

        private void WriteSketchSegmentGeometry(object segment, int type, string id)
        {
            string typeName = SketchSegmentTypeName(type);
            WriteDiagnosticLog("SKETCH SEGMENT GEOMETRY BEGIN: id=" + id + "; type=" + typeName);
            if (type == 0)
            {
                WriteSketchPointObject("LINE START", SafeComMethod(segment, "GetStartPoint2"));
                WriteSketchPointObject("LINE END", SafeComMethod(segment, "GetEndPoint2"));
            }
            else if (type == 1)
            {
                WriteSketchPointObject("ARC CENTER", SafeComMethod(segment, "GetCenterPoint2"));
                WriteSketchPointObject("ARC START", SafeComMethod(segment, "GetStartPoint2"));
                WriteSketchPointObject("ARC END", SafeComMethod(segment, "GetEndPoint2"));
                WriteDiagnosticLog("SKETCH ARC PARAMETERS: id=" + id +
                    "; radiusMeters=" + SafeComProperty(segment, "GetRadius") +
                    "; isCircle=" + SafeComProperty(segment, "IsCircle") +
                    "; rotationDir=" + SafeComProperty(segment, "GetRotationDir"));
            }
            else if (type == 2)
            {
                WriteSketchPointObject("ELLIPSE CENTER", SafeComMethod(segment, "GetCenterPoint2"));
                WriteSketchPointObject("ELLIPSE MAJOR POINT", SafeComMethod(segment, "GetMajorPoint2"));
                WriteSketchPointObject("ELLIPSE MINOR POINT", SafeComMethod(segment, "GetMinorPoint2"));
                WriteSketchPointObject("ELLIPSE START", SafeComMethod(segment, "GetStartPoint2"));
                WriteSketchPointObject("ELLIPSE END", SafeComMethod(segment, "GetEndPoint2"));
                WriteDiagnosticLog("SKETCH ELLIPSE PARAMETERS: id=" + id +
                    "; rotationDir=" + SafeComProperty(segment, "GetRotationDir"));
            }
            else
            {
                WriteDiagnosticLog("SKETCH SEGMENT GEOMETRY: id=" + id +
                    "; specialized analytic extraction not yet implemented for " + typeName +
                    "; GetCurve remains available as underlying geometry.");
            }
            WriteDiagnosticLog("SKETCH SEGMENT GEOMETRY END: id=" + id);
        }

        private void WriteSketchPointObject(string label, object pointObject)
        {
            if (pointObject == null)
            {
                WriteDiagnosticLog("SKETCH GEOMETRY POINT: label=" + label + "; result=NULL");
                return;
            }
            double x = SafeDouble(SafeComProperty(pointObject, "X"));
            double y = SafeDouble(SafeComProperty(pointObject, "Y"));
            double z = SafeDouble(SafeComProperty(pointObject, "Z"));
            string id = SafeSketchId(SafeComMethod(pointObject, "GetID"));
            WriteDiagnosticLog("SKETCH GEOMETRY POINT: label=" + label + "; id=" + id +
                "; xyzMeters=(" + x.ToString("R", CultureInfo.InvariantCulture) + "," +
                y.ToString("R", CultureInfo.InvariantCulture) + "," +
                z.ToString("R", CultureInfo.InvariantCulture) + ")");
        }

        private static double SafeDouble(object value)
        {
            try { return Convert.ToDouble(value, CultureInfo.InvariantCulture); }
            catch { return double.NaN; }
        }

        private void WriteSketchRelationCollection(string label, object relationsObject)
        {
            Array relations = relationsObject as Array;
            if (relations == null)
            {
                WriteDiagnosticLog("SKETCH " + label + ": result=" +
                    (relationsObject == null ? "NULL" : relationsObject.GetType().FullName));
                return;
            }
            int relationIndex = 0;
            for (int i = relations.GetLowerBound(0); i <= relations.GetUpperBound(0); i++)
            {
                object relation = relations.GetValue(i);
                if (relation == null) continue;
                relationIndex++;
                int relationType = SafeInt(SafeComMethod(relation, "GetRelationType"), -1);
                object entities = SafeComMethod(relation, "GetEntities");
                object definition = SafeComMethod(relation, "GetDefinitionEntities2");
                WriteDiagnosticLog("SKETCH " + label + ": index=" + relationIndex +
                    "; type=" + relationType + "; typeName=" + SketchRelationTypeName(relationType) +
                    "; entities=" + SafeArrayCount(entities) +
                    "; definitionEntities=" + SafeArrayCount(definition));
                WriteSketchRelationEntities(label + " ENTITIES", entities);
                WriteSketchRelationEntities(label + " DEFINITION", definition);
            }
        }

        private void WriteSketchRelationEntities(string label, object entitiesObject)
        {
            Array entities = entitiesObject as Array;
            if (entities == null)
            {
                WriteDiagnosticLog("SKETCH " + label + ": result=" + (entitiesObject == null ? "NULL" : entitiesObject.GetType().FullName));
                return;
            }
            int entityIndex = 0;
            for (int i = entities.GetLowerBound(0); i <= entities.GetUpperBound(0); i++)
            {
                object entity = entities.GetValue(i);
                entityIndex++;
                if (entity == null)
                {
                    WriteDiagnosticLog("SKETCH " + label + ": index=" + entityIndex + "; entity=NULL");
                    continue;
                }
                string entityId = SafeSketchId(SafeComMethod(entity, "GetID"));
                string clrType = entity.GetType().FullName;
                string description = "clrType=" + clrType + "; id=" + entityId;
                object xObj = SafeComPropertyObject(entity, "X");
                object yObj = SafeComPropertyObject(entity, "Y");
                object zObj = SafeComPropertyObject(entity, "Z");
                if (xObj != null && yObj != null && zObj != null)
                {
                    description += "; pointXYZMeters=(" + SafeDouble(xObj).ToString("R", CultureInfo.InvariantCulture) + "," +
                        SafeDouble(yObj).ToString("R", CultureInfo.InvariantCulture) + "," +
                        SafeDouble(zObj).ToString("R", CultureInfo.InvariantCulture) + ")";
                }
                else
                {
                    int entityType = SafeInt(SafeComMethod(entity, "GetType"), -1);
                    if (entityType >= 0)
                        description += "; segmentType=" + entityType + "; segmentTypeName=" + SketchSegmentTypeName(entityType);
                }
                WriteDiagnosticLog("SKETCH " + label + ": index=" + entityIndex + "; " + description);
            }
        }

        private static object SafeComPropertyObject(object target, string member)
        {
            if (target == null) return null;
            try
            {
                return target.GetType().InvokeMember(member,
                    System.Reflection.BindingFlags.GetProperty | System.Reflection.BindingFlags.InvokeMethod,
                    null, target, null);
            }
            catch { return null; }
        }

        private static int SafeSketchContourCount(Sketch sketch)
        {
            try { return sketch.GetSketchContourCount(); } catch { return -1; }
        }

        private static int SafeArrayCount(object value)
        {
            Array a = value as Array;
            return a == null ? 0 : a.Length;
        }

        private static object SafeComMethod(object target, string method)
        {
            try
            {
                return target.GetType().InvokeMember(method,
                System.Reflection.BindingFlags.InvokeMethod, null, target, null);
            }
            catch { return null; }
        }

        private static string SafeComProperty(object target, string member)
        {
            if (target == null) return "null";
            try
            {
                object value = target.GetType().InvokeMember(member,
                    System.Reflection.BindingFlags.GetProperty | System.Reflection.BindingFlags.InvokeMethod,
                    null, target, null);
                return value == null ? "null" : Convert.ToString(value, CultureInfo.InvariantCulture);
            }
            catch { return "n/a"; }
        }

        // Диагностический тест: создаём настоящие временные кривые Parasolid
        // через IModeler, превращаем их в wire bodies и показываем в текущей детали.
        // Геометрия документа не изменяется и Feature/Sketch не создаются.
        public void RunKernelGeometryTest()
        {
            ModelDoc2 model = null;
            try
            {
                model = swApp.ActiveDoc as ModelDoc2;
                if (model == null || model.GetType() != (int)swDocumentTypes_e.swDocPART)
                    throw new Exception("Откройте документ детали SOLIDWORKS (Part) перед запуском теста.");

                ClearKernelGeometryTest();

                Modeler modeler = swApp.IGetModeler();
                if (modeler == null)
                    throw new Exception("IModeler недоступен: IGetModeler вернул null.");

                // Определяем центр и характерный размер детали, чтобы тестовые
                // кривые были видны рядом с моделью, а не обязательно в начале координат.
                double[] box = null;
                try { box = ((PartDoc)model).GetPartBox(true) as double[]; } catch { }
                double cx = 0.0, cy = 0.0, cz = 0.0;
                double size = 0.04; // 40 мм по умолчанию
                if (box != null && box.Length >= 6)
                {
                    cx = (box[0] + box[3]) * 0.5;
                    cy = (box[1] + box[4]) * 0.5;
                    cz = (box[2] + box[5]) * 0.5;
                    double dx = box[3] - box[0];
                    double dy = box[4] - box[1];
                    double dz = box[5] - box[2];
                    double diagonal = Math.Sqrt(dx * dx + dy * dy + dz * dz);
                    if (diagonal > 1e-6) size = Math.Max(0.012, Math.Min(0.08, diagonal * 0.12));
                }

                // Все размеры в метрах — единицы геометрического API SOLIDWORKS.
                double[] ellipseCenter = { cx, cy, cz };
                double[] majorAxis = { 1.0, 0.0, 0.0 };
                double[] minorAxis = { 0.0, 1.0, 0.0 };
                Curve ellipse = modeler.ICreateEllipse(ref ellipseCenter[0], size,
                    size * 0.55, ref majorAxis[0], ref minorAxis[0]) as Curve;
                if (ellipse == null)
                    throw new Exception("IModeler.ICreateEllipse не создал эллиптическую кривую.");
                DisplayKernelTestCurve(model, ellipse, ColorTranslator.ToWin32(Color.Lime), "эллипс");

                double[] arcCenter = { cx, cy, cz };
                double[] arcAxis = { 0.0, 0.0, 1.0 };
                double radius = size * 0.42;
                double[] arcStart = { cx + radius, cy, cz };
                double[] arcEnd = { cx, cy + radius, cz };
                Curve arc = modeler.ICreateArc(ref arcCenter[0], ref arcAxis[0], radius,
                    ref arcStart[0], ref arcEnd[0]) as Curve;
                if (arc == null)
                    throw new Exception("IModeler.ICreateArc не создал круговую дугу.");
                DisplayKernelTestCurve(model, arc, ColorTranslator.ToWin32(Color.Yellow), "дугу");

                double[] lineRoot = { cx - size, cy - size * 0.75, cz };
                double[] lineDirection = { size * 2.0, 0.0, 0.0 };
                Curve line = modeler.ICreateLine(ref lineRoot[0], ref lineDirection[0]) as Curve;
                if (line == null)
                    throw new Exception("IModeler.ICreateLine не создал прямую.");
                double[] lineEnd = { lineRoot[0] + lineDirection[0], lineRoot[1], lineRoot[2] };
                line = line.CreateTrimmedCurve2(lineRoot[0], lineRoot[1], lineRoot[2],
                    lineEnd[0], lineEnd[1], lineEnd[2]) as Curve;
                if (line == null)
                    throw new Exception("CreateTrimmedCurve2 не смог ограничить тестовую прямую.");
                DisplayKernelTestCurve(model, line, ColorTranslator.ToWin32(Color.Cyan), "отрезок");

                model.GraphicsRedraw2();
                WriteDiagnosticLog("KERNEL GEOMETRY TEST: SUCCESS; IModeler=OK; ellipse=analytic; arc=analytic; line=analytic; displayedBodies=" + kernelTestBodies.Count + ".");
                MessageBox.Show(
                    "Тест геометрического ядра выполнен.\n\n" +
                    "Созданы и отображены три временные аналитические кривые:\n" +
                    "• зелёный — эллипс;\n• жёлтый — дуга окружности;\n• голубой — отрезок.\n\n" +
                    "Геометрия детали не изменена. Повторный запуск теста удалит предыдущие тестовые кривые.",
                    "MyPatternMapper — тест IModeler", MessageBoxButtons.OK, MessageBoxIcon.Information);
            }
            catch (Exception ex)
            {
                WriteDiagnosticLog("KERNEL GEOMETRY TEST ERROR: " + ex);
                ClearKernelGeometryTest();
                MessageBox.Show("Тест геометрического ядра не пройден:\n\n" + ex,
                    "MyPatternMapper — тест IModeler", MessageBoxButtons.OK, MessageBoxIcon.Error);
            }
        }

        private void DisplayKernelTestCurve(ModelDoc2 model, Curve curve, int color, string label)
        {
            Body2 wire = curve.CreateWireBody() as Body2;
            if (wire == null)
                throw new Exception("CreateWireBody вернул null для кривой: " + label + ".");
            int status = wire.Display3(model, color,
                (int)swTempBodySelectOptions_e.swTempBodySelectOptionNone);
            if (status != 0)
                throw new Exception("Display3 не смог показать кривую " + label + ". Код: " + status + ".");
            kernelTestBodies.Add(wire);
            WriteDiagnosticLog("KERNEL GEOMETRY TEST OBJECT: " + label + "; CreateWireBody=OK; Display3=OK.");
        }

        private void ClearKernelGeometryTest()
        {
            for (int i = kernelTestBodies.Count - 1; i >= 0; i--)
            {
                try { if (kernelTestBodies[i] != null) kernelTestBodies[i].Hide(swApp.ActiveDoc); } catch { }
            }
            kernelTestBodies.Clear();
        }

        // Отдельный тест нативной C DLL. Работает только с временным документом
        // геометрического ядра в памяти и не изменяет модель SOLIDWORKS.
        public void RunNativeGeometrySelfTest()
        {
            try
            {
                string result = MyPatternMapper.Geometry.GeometryDocument.RunSelfTest()
                    .Replace("Rust Geometry v2", "Native C Geometry");
                WriteDiagnosticLog("NATIVE C GEOMETRY SELF-TEST: SUCCESS; " +
                    result.Replace("\r", " ").Replace("\n", " | "));

                MessageBox.Show(
                    result + "\n\n" +
                    "Тест выполнен в отдельном документе ядра в памяти.\n" +
                    "Геометрия детали SOLIDWORKS не изменялась.",
                    "MyPatternMapper — тест нативного C-ядра",
                    MessageBoxButtons.OK, MessageBoxIcon.Information);
            }
            catch (Exception ex)
            {
                WriteDiagnosticLog("NATIVE C GEOMETRY SELF-TEST ERROR: " + ex);
                MessageBox.Show(
                    "Проверка нативного C-ядра не пройдена.\n\n" + ex,
                    "MyPatternMapper — ошибка C-ядра",
                    MessageBoxButtons.OK, MessageBoxIcon.Error);
            }
        }

        public void ShowTestMessage()
        {
            try
            {
                ModelDoc2 model = (ModelDoc2)swApp.ActiveDoc;
                if (model == null)
                {
                    MessageBox.Show("Сначала откройте деталь (Part).", "MyPatternMapper");
                    return;
                }
                if (model.GetType() != (int)swDocumentTypes_e.swDocPART)
                {
                    MessageBox.Show("MyPatternMapper работает с деталями SOLIDWORKS (Part).",
                        "MyPatternMapper", MessageBoxButtons.OK, MessageBoxIcon.Information);
                    return;
                }
                // Temporary Rust self-test is intentionally not run on every button click.
                // The normal Pattern Mapper workflow opens the PropertyManager page.
                OpenPatternMapperPage();
            }
            catch (Exception ex)
            {
                MessageBox.Show("Ошибка открытия Pattern Mapper:\n\n" + ex,
                    "MyPatternMapper", MessageBoxButtons.OK, MessageBoxIcon.Error);
            }
        }

        private void OpenPatternMapperPage()
        {
            int errors = 0;
            pageHandler = new PatternMapperPageHandler(this);
            PropertyManagerPage2 page = (PropertyManagerPage2)swApp.CreatePropertyManagerPage(
                "MyPatternMapper — Настройки массива", 1 | 2, pageHandler, ref errors);

            if (page == null ||
                errors != (int)swPropertyManagerPageStatus_e.swPropertyManagerPage_Okay)
            {
                pageHandler = null;
                throw new Exception("Не удалось создать PropertyManager. Код: " + errors);
            }
            pageHandler.BuildPage(page);
            page.Show2(0);
        }

        internal static bool RequestMacroFeatureEdit(object app, object modelDoc, object feature)
        {
            MyPatternMapperAddin owner = activeInstance;
            if (owner == null)
            {
                MessageBox.Show("Надстройка MyPatternMapper не подключена. Включите её в меню SOLIDWORKS Add-Ins.",
                    "MyPatternMapper", MessageBoxButtons.OK, MessageBoxIcon.Warning);
                return false;
            }
            return owner.OpenMacroFeatureEdit(modelDoc as ModelDoc2, feature as Feature);
        }

        internal bool OpenMacroFeatureEdit(ModelDoc2 model, Feature feature)
        {
            MacroFeatureData macroData = null;
            bool selectionAccess = false;
            try
            {
                if (model == null || feature == null)
                    throw new Exception("Не удалось получить документ или Macro Feature для редактирования.");

                WriteDiagnosticLog("===== MACRO EDIT ROLLBACK DIAGNOSTICS: BEGIN =====");
                WriteDiagnosticLog("MACRO EDIT ROLLBACK: feature='" + feature.Name +
                    "'; type='" + feature.GetTypeName2() + "'; document='" + model.GetTitle() + "'.");

                macroData = feature.GetDefinition() as MacroFeatureData;
                if (macroData == null)
                    throw new Exception("IFeature.GetDefinition не вернул MacroFeatureData.");

                // AccessSelections is the SOLIDWORKS-managed rollback to the state
                // immediately before this Macro Feature. Do not move the rollback bar
                // separately: that would create a second, competing rollback mechanism.
                WriteDiagnosticLog("MACRO EDIT ROLLBACK: до AccessSelections; SelectionCount=" +
                    macroData.GetSelectionCount() + "; EditBodiesCount=" + macroData.GetEditBodiesCount() + ".");
                selectionAccess = macroData.AccessSelections(model, null);
                WriteDiagnosticLog("MACRO EDIT ROLLBACK: AccessSelections=" + selectionAccess + ".");
                if (!selectionAccess)
                    throw new Exception("SOLIDWORKS не предоставил доступ к исходным граням Macro Feature.");

                object editBodiesValue = macroData.EditBodies;
                Array editBodiesArray = editBodiesValue as Array;
                List<Body2> rollbackBodies = new List<Body2>();
                if (editBodiesArray != null)
                {
                    for (int bodyIndex = editBodiesArray.GetLowerBound(0); bodyIndex <= editBodiesArray.GetUpperBound(0); bodyIndex++)
                    {
                        Body2 rollbackBody = editBodiesArray.GetValue(bodyIndex) as Body2;
                        if (rollbackBody != null) rollbackBodies.Add(rollbackBody);
                    }
                }
                else
                {
                    Body2 rollbackBody = editBodiesValue as Body2;
                    if (rollbackBody != null) rollbackBodies.Add(rollbackBody);
                }
                WriteDiagnosticLog("MACRO EDIT ROLLBACK: после AccessSelections; EditBodiesCount=" +
                    macroData.GetEditBodiesCount() + "; COM type=" +
                    (editBodiesValue == null ? "null" : editBodiesValue.GetType().FullName) +
                    "; resolved bodies=" + rollbackBodies.Count + ".");
                for (int bodyIndex = 0; bodyIndex < rollbackBodies.Count; bodyIndex++)
                    WriteDiagnosticLog("MACRO EDIT ROLLBACK: EditBody[" + bodyIndex + "] name='" +
                        rollbackBodies[bodyIndex].Name + "'.");

                List<IFace2> storedFaces =
                    SurfacePatternMacroFeature.GetStoredFaceSelections(macroData, macroData.GetSelectionCount());

                // Эксперимент: сначала пробуем восстановить исходные грани по Persistent Reference ID,
                // сохранённым при создании Macro Feature. Старые ссылки GetSelections3 оставляем
                // резервным вариантом для ранее созданных операций без нового параметра.
                string parentFacePersistRefs = String.Empty;
                try { macroData.GetStringByName("ParentFacePersistRefs", out parentFacePersistRefs); }
                catch { parentFacePersistRefs = String.Empty; }
                if (!String.IsNullOrWhiteSpace(parentFacePersistRefs))
                {
                    List<IFace2> persistentFaces = ResolveFacePersistentReferences(model, parentFacePersistRefs);
                    bool allBelongToRollbackBody = persistentFaces.Count > 0;
                    if (allBelongToRollbackBody)
                    {
                        for (int i = 0; i < persistentFaces.Count; i++)
                        {
                            Body2 restoredBody = persistentFaces[i].GetBody() as Body2;
                            bool belongs = false;
                            for (int b = 0; b < rollbackBodies.Count; b++)
                                if (AreSameBodies(swApp as SldWorks, restoredBody, rollbackBodies[b],
                                    "PERSISTENT FACE " + i + " vs EDITBODY " + b)) belongs = true;
                            if (!belongs) allBelongToRollbackBody = false;
                        }
                    }
                    if (allBelongToRollbackBody)
                    {
                        storedFaces = persistentFaces;
                        WriteDiagnosticLog("MACRO EDIT: выбран способ восстановления Persistent Reference ID; faces=" + storedFaces.Count + ".");
                    }
                    else
                    {
                        WriteDiagnosticLog("MACRO EDIT: Persistent Reference ID не прошёл проверку принадлежности EditBodies; используем сохранённые GetSelections3 ссылки.");
                    }
                }
                else
                {
                    WriteDiagnosticLog("MACRO EDIT: ParentFacePersistRefs отсутствует. Это старая Macro Feature или параметр ещё не сохранён.");
                }

                if (storedFaces.Count == 0)
                    throw new Exception("В Macro Feature не удалось восстановить сохранённые грани ни через Persistent Reference ID, ни через GetSelections3.");

                for (int faceIndex = 0; faceIndex < storedFaces.Count; faceIndex++)
                {
                    IFace2 storedFace = storedFaces[faceIndex];
                    Body2 faceBody = storedFace.GetBody() as Body2;
                    double faceArea = storedFace.GetArea();
                    WriteDiagnosticLog("MACRO EDIT ROLLBACK: StoredFace[" + faceIndex + "]; area=" +
                        faceArea.ToString("R", CultureInfo.InvariantCulture) +
                        "; body='" + (faceBody == null ? "<null>" : faceBody.Name) + "'.");
                    if (faceBody != null)
                    {
                        for (int bodyIndex = 0; bodyIndex < rollbackBodies.Count; bodyIndex++)
                            AreSameBodies(swApp as SldWorks, faceBody, rollbackBodies[bodyIndex],
                                "ACCESS SELECTIONS FACE " + faceIndex + " vs EDITBODY " + bodyIndex);
                    }
                }

                pageHandler = new PatternMapperPageHandler(this);
                pageHandler.InitializeForEdit(model, feature, macroData);

                int errors = 0;
                PropertyManagerPage2 editPage = (PropertyManagerPage2)swApp.CreatePropertyManagerPage(
                    "MyPatternMapper — Редактирование массива", 1 | 2, pageHandler, ref errors);
                if (editPage == null ||
                    errors != (int)swPropertyManagerPageStatus_e.swPropertyManagerPage_Okay)
                    throw new Exception("Не удалось создать PropertyManager редактирования. Код: " + errors + ".");

                pageHandler.BuildPage(editPage);

                // Recreate the saved parent-face selection list with the same mark
                // used by the PropertyManager selection box.
                model.ClearSelection2(true);
                SelectionMgr selectionManager = (SelectionMgr)model.SelectionManager;
                SelectData selectData = (SelectData)selectionManager.CreateSelectData();
                selectData.Mark = PatternSelectionMark;
                List<Face2> selectableFaces = new List<Face2>();
                for (int i = 0; i < storedFaces.Count; i++)
                {
                    Face2 faceObject = storedFaces[i] as Face2;
                    if (faceObject != null) selectableFaces.Add(faceObject);
                }
                if (selectableFaces.Count != storedFaces.Count)
                    throw new Exception("Не все сохранённые грани удалось преобразовать в Face2 для списка выбора.");
                ModelDocExtension extension = (ModelDocExtension)model.Extension;
                int selectedCount = extension.MultiSelect2(selectableFaces.ToArray(), false, selectData);
                WriteDiagnosticLog("MACRO EDIT: восстановлено выделение граней=" +
                    selectedCount.ToString(CultureInfo.InvariantCulture) + "/" +
                    storedFaces.Count.ToString(CultureInfo.InvariantCulture) + ".");
                if (selectedCount != storedFaces.Count)
                    throw new Exception("Не удалось восстановить все сохранённые грани в окне редактирования: " +
                        selectedCount + " из " + storedFaces.Count + ".");

                // Verify the actual selection set presented to the PropertyManager,
                // not only the objects returned by GetSelections3.
                List<IFace2> restoredFaces = pageHandler.GetSelectedFacesForDiagnostics();
                WriteDiagnosticLog("MACRO EDIT ROLLBACK: после MultiSelect2; selected faces=" +
                    restoredFaces.Count + ".");
                for (int faceIndex = 0; faceIndex < restoredFaces.Count; faceIndex++)
                {
                    Body2 faceBody = restoredFaces[faceIndex].GetBody() as Body2;
                    WriteDiagnosticLog("MACRO EDIT ROLLBACK: SelectedFace[" + faceIndex + "]; area=" +
                        restoredFaces[faceIndex].GetArea().ToString("R", CultureInfo.InvariantCulture) +
                        "; body='" + (faceBody == null ? "<null>" : faceBody.Name) + "'.");
                    if (faceBody != null)
                    {
                        for (int bodyIndex = 0; bodyIndex < rollbackBodies.Count; bodyIndex++)
                            AreSameBodies(swApp as SldWorks, faceBody, rollbackBodies[bodyIndex],
                                "MULTISELECT FACE " + faceIndex + " vs EDITBODY " + bodyIndex);
                    }
                }

                WriteDiagnosticLog("MACRO EDIT ROLLBACK: диагностика открытия завершена; " +
                    "SOLIDWORKS rollback remains active until ModifyDefinition/ReleaseSelectionAccess.");
                WriteDiagnosticLog("MACRO EDIT: PropertyManager открыт; граней=" +
                    storedFaces.Count.ToString(CultureInfo.InvariantCulture) + ".");
                editPage.Show2(0);
                return true;
            }
            catch (Exception ex)
            {
                if (selectionAccess && macroData != null)
                {
                    try { macroData.ReleaseSelectionAccess(); } catch { }
                }
                pageHandler = null;
                WriteDiagnosticLog("MACRO EDIT ERROR: " + ex);
                MessageBox.Show("Не удалось открыть редактирование массива:\n\n" + ex.Message,
                    "MyPatternMapper", MessageBoxButtons.OK, MessageBoxIcon.Error);
                return false;
            }
        }

        public bool DisconnectFromSW()
        {
            try
            {
                DetachCommandTabEvents();
                pageHandler = null;
                ClearKernelGeometryTest();
                if (ReferenceEquals(activeInstance, this)) activeInstance = null;
                if (commandManager != null) commandManager.RemoveCommandGroup2(CommandGroupID, true);
                commandGroup = null;
                commandManager = null;
                swApp = null;
                GC.Collect();
                GC.WaitForPendingFinalizers();
                return true;
            }
            catch (Exception ex)
            {
                MessageBox.Show("Ошибка отключения:\n" + ex.Message, "MyPatternMapper");
                return false;
            }
        }

        [ComVisible(true)]
        public class PatternMapperPageHandler : PropertyManagerPage2Handler9
        {
            private readonly MyPatternMapperAddin addin;
            private PropertyManagerPage2 page;
            private bool editMode = false;
            private bool editCommitted = false;
            private ModelDoc2 editModel;
            private Feature editFeature;
            private MacroFeatureData editMacroData;
            private PropertyManagerPageGroup selectionGroup, typeGroup, sketchGroup, autoGroup, manualGroup;
            private PropertyManagerPageSelectionbox selectionBox;
            private PropertyManagerPageCombobox patternTypeBox, elementShapeBox;
            private PropertyManagerPageNumberbox elementScaleBox, elementRotationBox, fadeFactorBox;
            private PropertyManagerPageCheckbox fadeEnabledCheck;
            private PropertyManagerPageLabel elementScaleLabel, elementRotationLabel;
            private PropertyManagerPageButton drawSketchButton;
            private PropertyManagerPageCombobox autoOperationTypeBox, manualOperationTypeBox;
            private PropertyManagerPageNumberbox countXBox, countYBox;
            private PropertyManagerPageNumberbox autoSpacingXBox, autoSpacingYBox, autoOffsetXBox, autoOffsetYBox,
                autoTwistBox, autoMarginBox, autoDepthBox;
            private PropertyManagerPageNumberbox manualSpacingXBox, manualSpacingYBox, manualOffsetXBox, manualOffsetYBox,
                manualMarginBox, manualDepthBox;
            private PropertyManagerPageLabel countXLabel, countYLabel, spacingXLabel, spacingYLabel, marginLabel, depthLabel;
            private PropertyManagerPageLabel autoSpacingXLabel, autoSpacingYLabel, autoTwistLabel, autoMarginLabel;

            private double countX = 5, countY = 5, spacingX = 5, spacingY = 5, edgeMargin = 0, featureDepth = 5;
            private double autoSpacingX = 5, autoSpacingY = 5, autoOffsetX = 0, autoOffsetY = 0,
                autoTwist = 0, autoEdgeMargin = 0, autoFeatureDepth = 5;
            private double manualOffsetX = 0, manualOffsetY = 0;
            private int patternType = 0, operationType = 0, autoOperationType = 0;
            // Параметры профиля элемента сохраняются в Macro Feature и используются
            // общим построителем для предпросмотра, выдавливания и вырезания.
            private int elementShapeType = 0; // 0=круг, 1=треугольник, 2=эллипс, 3=эскиз
            private double elementScale = 1.0;
            private double elementRotationDeg = 0.0;
            private bool fadeEnabled = false;
            private double fadeEdgeScale = 0.5;
            private double elementAnchorXmm = 0.0, elementAnchorYmm = 0.0;
            private string sketchGeometry = String.Empty;
            private string sketchDocumentData = String.Empty;
            private double elementBoundaryRadiusMm = 0.4;
            private bool autoMode = true, changingMode = false;
            private readonly List<Body2> previewBodies = new List<Body2>();
            private bool previewUpdating = false;

            private const int SelectionGroupID = 100, TypeGroupID = 110,
                SketchGroupID = 115, AutoGroupID = 120, ManualGroupID = 130;
            private const int SelectionID = 101, PatternTypeID = 111,
                ElementShapeID = 112, ElementScaleID = 160, ElementScaleBoxID = 161,
                DrawSketchID = 162, ElementRotationLabelID = 163, ElementRotationBoxID = 164,
                FadeEnabledID = 165, FadeFactorID = 166,
                CountXID = 131, CountYID = 132, SpacingXID = 133,
                SpacingYID = 134, MarginID = 135, OperationTypeID = 136, DepthID = 137,
                CountXLabelID = 138, CountYLabelID = 139, SpacingXLabelID = 140,
                SpacingYLabelID = 141, MarginLabelID = 142, DepthLabelID = 143,
                AutoSpacingXID = 121, AutoSpacingYID = 122, AutoTwistID = 123,
                AutoMarginID = 124, AutoOperationTypeID = 125, AutoDepthID = 126,
                AutoSpacingXLabelID = 127, AutoSpacingYLabelID = 128, AutoTwistLabelID = 129,
                AutoMarginLabelID = 150,
                AutoOffsetXID = 151, AutoOffsetYID = 152,
                ManualSpacingXID = 144, ManualSpacingYID = 145, ManualMarginID = 146,
                ManualOperationTypeID = 147, ManualDepthID = 148,
                ManualOffsetXID = 153, ManualOffsetYID = 154;

            public PatternMapperPageHandler(MyPatternMapperAddin owner) { addin = owner; }

            public void InitializeForEdit(ModelDoc2 model, Feature feature, MacroFeatureData macroData)
            {
                editMode = true;
                editModel = model;
                editFeature = feature;
                editMacroData = macroData;

                int storedPatternType = 0;
                int storedOperationType = 0;
                int storedAutoMode = 1;
                double storedCountX = 5.0, storedCountY = 5.0;
                double storedSpacingX = 5.0, storedSpacingY = 5.0;
                double storedOffsetX = 0.0, storedOffsetY = 0.0;
                double storedMargin = 0.0, storedDepth = 5.0;

                macroData.GetIntegerByName("PatternType", out storedPatternType);
                macroData.GetDoubleByName("CountX", out storedCountX);
                macroData.GetDoubleByName("CountY", out storedCountY);
                macroData.GetDoubleByName("SpacingXmm", out storedSpacingX);
                macroData.GetDoubleByName("SpacingYmm", out storedSpacingY);
                macroData.GetDoubleByName("OffsetXmm", out storedOffsetX);
                macroData.GetDoubleByName("OffsetYmm", out storedOffsetY);
                macroData.GetDoubleByName("EdgeMarginMm", out storedMargin);
                macroData.GetDoubleByName("FeatureDepthMm", out storedDepth);
                macroData.GetIntegerByName("OperationType", out storedOperationType);
                macroData.GetIntegerByName("AutoMode", out storedAutoMode);

                if (storedPatternType < 0 || storedPatternType > 2)
                    throw new Exception("Сохранён неизвестный тип массива: " + storedPatternType + ".");

                patternType = storedPatternType;
                operationType = storedOperationType;
                autoOperationType = storedOperationType;
                autoMode = storedAutoMode == 1;

                countX = storedCountX;
                countY = storedCountY;
                spacingX = storedSpacingX;
                spacingY = storedSpacingY;
                manualOffsetX = storedOffsetX;
                manualOffsetY = storedOffsetY;
                edgeMargin = storedMargin;
                featureDepth = storedDepth;

                autoSpacingX = storedSpacingX;
                autoSpacingY = storedSpacingY;
                autoOffsetX = storedOffsetX;
                autoOffsetY = storedOffsetY;
                autoEdgeMargin = storedMargin;
                autoFeatureDepth = storedDepth;
                if (patternType == 1)
                    autoTwist = storedCountX;

                // Старые Macro Feature не содержат параметры профиля — для них
                // используем круг масштаба 1 и пустой эскиз.
                try { macroData.GetIntegerByName("ElementShapeType", out elementShapeType); } catch { elementShapeType = 0; }
                try { macroData.GetDoubleByName("ElementScale", out elementScale); } catch { elementScale = 1.0; }
                try { macroData.GetDoubleByName("ElementRotationDeg", out elementRotationDeg); } catch { elementRotationDeg = 0.0; }
                try { int fadeFlag = 0; macroData.GetIntegerByName("FadeEnabled", out fadeFlag); fadeEnabled = fadeFlag != 0; } catch { fadeEnabled = false; }
                try { macroData.GetDoubleByName("FadeEdgeScale", out fadeEdgeScale); } catch { fadeEdgeScale = 0.5; }
                try { macroData.GetStringByName("SketchGeometry", out sketchGeometry); } catch { sketchGeometry = String.Empty; }
                try { macroData.GetStringByName("SketchDocumentData", out sketchDocumentData); } catch { sketchDocumentData = String.Empty; }
                try { macroData.GetDoubleByName("AnchorPointXmm", out elementAnchorXmm); } catch { elementAnchorXmm = 0.0; }
                try { macroData.GetDoubleByName("AnchorPointYmm", out elementAnchorYmm); } catch { elementAnchorYmm = 0.0; }
                if (elementShapeType < 0 || elementShapeType > 3) elementShapeType = 0;
                if (elementScale <= 0.0 || Double.IsNaN(elementScale) || Double.IsInfinity(elementScale))
                    elementScale = 1.0;
                if (Double.IsNaN(elementRotationDeg) || Double.IsInfinity(elementRotationDeg) ||
                    elementRotationDeg < -179.0 || elementRotationDeg > 179.0) elementRotationDeg = 0.0;
            }

            public void BuildPage(PropertyManagerPage2 propertyPage)
            {
                page = propertyPage;
                WriteDiagnosticLog("PropertyManager открыт. Настройка массива на поверхности.");

                int groupOptions = (int)swAddGroupBoxOptions_e.swGroupBoxOptions_Visible |
                                   (int)swAddGroupBoxOptions_e.swGroupBoxOptions_Expanded;
                int controlOptions = (int)swAddControlOptions_e.swControlOptions_Visible |
                                     (int)swAddControlOptions_e.swControlOptions_Enabled;
                short align = (short)swPropertyManagerPageControlLeftAlign_e.swControlAlign_Indent;

                selectionGroup = (PropertyManagerPageGroup)page.AddGroupBox(SelectionGroupID,
                    "1. Выбор поверхности", groupOptions);
                selectionBox = (PropertyManagerPageSelectionbox)selectionGroup.AddControl2(
                    SelectionID, (short)swPropertyManagerPageControlType_e.swControlType_Selectionbox,
                    "Выберите одну или несколько граней одного тела", align, controlOptions,
                    "Можно выбрать несколько граней, но все они должны принадлежать одному твёрдому телу.");
                if (selectionBox == null) throw new Exception("Не удалось создать поле выбора граней.");
                selectionBox.SingleEntityOnly = false;
                selectionBox.AllowMultipleSelectOfSameEntity = false;
                selectionBox.Height = 35;
                selectionBox.Mark = PatternSelectionMark;
                selectionBox.SetSelectionFilters(new int[] { (int)swSelectType_e.swSelFACES });

                typeGroup = (PropertyManagerPageGroup)page.AddGroupBox(TypeGroupID, "2. Тип массива", groupOptions);
                patternTypeBox = (PropertyManagerPageCombobox)typeGroup.AddControl2(
                    PatternTypeID, (short)swPropertyManagerPageControlType_e.swControlType_Combobox,
                    "Способ распределения", align, controlOptions, "Прямоугольная сетка или круговая раскладка концентрическими кольцами.");
                patternTypeBox.AddItems(new string[] { "Прямоугольный", "Круговой", "Треугольный" });
                patternTypeBox.CurrentSelection = (short)patternType;

                // Новый раздел профиля элемента располагается между типом массива и режимами.
                sketchGroup = (PropertyManagerPageGroup)page.AddGroupBox(
                    SketchGroupID, "3. Эскиз", groupOptions);
                elementShapeBox = (PropertyManagerPageCombobox)sketchGroup.AddControl2(
                    ElementShapeID, (short)swPropertyManagerPageControlType_e.swControlType_Combobox,
                    "Форма элемента", align, controlOptions,
                    "Форма профиля будущих элементов массива.");
                if (elementShapeBox == null) throw new Exception("Не удалось создать список форм элемента.");
                elementShapeBox.AddItems(new string[] { "Круг", "Треугольник", "Эллипс", "Эскиз" });
                elementShapeBox.CurrentSelection = (short)elementShapeType;

                // Явные подписи отделены от числовых полей: это предотвращает
                // исчезновение подписи поворота при скрытии/показе поля затухания.
                elementScaleLabel = AddLabel(sketchGroup, ElementScaleID,
                    "Масштаб", align, controlOptions);
                elementScaleBox = (PropertyManagerPageNumberbox)sketchGroup.AddControl2(
                    ElementScaleBoxID, (short)swPropertyManagerPageControlType_e.swControlType_Numberbox,
                    "", align, controlOptions, "Множитель размера профиля; должен быть больше нуля.");
                if (elementScaleBox == null) throw new Exception("Не удалось создать поле масштаба.");
                elementScaleBox.SetRange2(
                    (short)swNumberboxUnitType_e.swNumberBox_UnitlessDouble,
                    0.0001, 10000.0, true, 0.1, 1.0, 0.1);
                elementScaleBox.Value = elementScale;

                fadeEnabledCheck = (PropertyManagerPageCheckbox)sketchGroup.AddControl2(
                    FadeEnabledID, (short)swPropertyManagerPageControlType_e.swControlType_Checkbox,
                    "Затухание", align, controlOptions,
                    "Уменьшать масштаб элементов по мере удаления от центра каждой выбранной поверхности.");
                if (fadeEnabledCheck == null) throw new Exception("Не удалось создать переключатель затухания.");
                fadeEnabledCheck.Checked = fadeEnabled;

                fadeFactorBox = (PropertyManagerPageNumberbox)sketchGroup.AddControl2(
                    FadeFactorID, (short)swPropertyManagerPageControlType_e.swControlType_Numberbox,
                    "", align, controlOptions,
                    "Множитель масштаба на границе выбранной поверхности.");
                if (fadeFactorBox == null) throw new Exception("Не удалось создать поле коэффициента затухания.");
                fadeFactorBox.SetRange2(
                    (short)swNumberboxUnitType_e.swNumberBox_UnitlessDouble,
                    0.1, 1.0, true, 0.1, 0.5, 0.1);
                fadeFactorBox.Value = fadeEdgeScale;
                ((IPropertyManagerPageControl)fadeFactorBox).Visible = fadeEnabled;

                elementRotationLabel = AddLabel(sketchGroup, ElementRotationLabelID,
                    "Поворот, °", align, controlOptions);
                elementRotationBox = (PropertyManagerPageNumberbox)sketchGroup.AddControl2(
                    ElementRotationBoxID, (short)swPropertyManagerPageControlType_e.swControlType_Numberbox,
                    "", align, controlOptions, "Поворот профиля вокруг его геометрического центра.");
                if (elementRotationBox == null) throw new Exception("Не удалось создать поле поворота профиля.");
                elementRotationBox.SetRange2(
                    (short)swNumberboxUnitType_e.swNumberBox_UnitlessDouble,
                    -179.0, 179.0, true, 1.0, 0.0, 1.0);
                elementRotationBox.Value = elementRotationDeg;

                drawSketchButton = (PropertyManagerPageButton)sketchGroup.AddControl2(
                    DrawSketchID, (short)swPropertyManagerPageControlType_e.swControlType_Button,
                    "Нарисовать эскиз", align, controlOptions,
                    "Открыть редактор 2D-контура элемента.");
                if (drawSketchButton == null) throw new Exception("Не удалось создать кнопку редактора эскиза.");
                UpdateSketchControls();

                // Автоматический режим остаётся включённым по умолчанию,
                // но его группа параметров при открытии PropertyManager свёрнута.
                int checkedGroupOptions = (int)swAddGroupBoxOptions_e.swGroupBoxOptions_Visible |
                                          (int)swAddGroupBoxOptions_e.swGroupBoxOptions_Checkbox |
                                          (int)swAddGroupBoxOptions_e.swGroupBoxOptions_Checked;
                int uncheckedGroupOptions = (int)swAddGroupBoxOptions_e.swGroupBoxOptions_Visible |
                                            (int)swAddGroupBoxOptions_e.swGroupBoxOptions_Checkbox;

                autoGroup = (PropertyManagerPageGroup)page.AddGroupBox(
                    AutoGroupID, "4. Авто", autoMode ? checkedGroupOptions : uncheckedGroupOptions);
                autoGroup.Checked = autoMode;
                autoSpacingXLabel = AddLabel(autoGroup, AutoSpacingXLabelID, "Шаг X, мм", align, controlOptions);
                autoSpacingXBox = AddNumber(autoGroup, AutoSpacingXID, "Шаг X, мм",
                    align, controlOptions, swNumberboxUnitType_e.swNumberBox_UnitlessDouble, 1, 100000, autoSpacingX);
                autoOffsetXBox = AddNumber(autoGroup, AutoOffsetXID, "Смещение по X, мм",
                    align, controlOptions, swNumberboxUnitType_e.swNumberBox_UnitlessDouble, -100000, 100000, autoOffsetX);
                autoSpacingYLabel = AddLabel(autoGroup, AutoSpacingYLabelID, "Шаг Y, мм", align, controlOptions);
                autoSpacingYBox = AddNumber(autoGroup, AutoSpacingYID, "Шаг Y, мм",
                    align, controlOptions, swNumberboxUnitType_e.swNumberBox_UnitlessDouble, 1, 100000, autoSpacingY);
                autoOffsetYBox = AddNumber(autoGroup, AutoOffsetYID, "Смещение по Y, мм",
                    align, controlOptions, swNumberboxUnitType_e.swNumberBox_UnitlessDouble, -100000, 100000, autoOffsetY);
                autoTwistLabel = AddLabel(autoGroup, AutoTwistLabelID, "Закручивание, ° на ряд/кольцо", align, controlOptions);
                autoTwistBox = AddNumber(autoGroup, AutoTwistID, "Закручивание, ° на ряд/кольцо",
                    align, controlOptions, swNumberboxUnitType_e.swNumberBox_UnitlessDouble, -360, 360, autoTwist);
                autoMarginLabel = AddLabel(autoGroup, AutoMarginLabelID, "Отступ от границы, мм", align, controlOptions);
                autoMarginBox = AddNumber(autoGroup, AutoMarginID, "Отступ от границы, мм",
                    align, controlOptions, swNumberboxUnitType_e.swNumberBox_UnitlessDouble, 0, 100000, autoEdgeMargin);
                autoOperationTypeBox = (PropertyManagerPageCombobox)autoGroup.AddControl2(
                    AutoOperationTypeID, (short)swPropertyManagerPageControlType_e.swControlType_Combobox,
                    "Тип операции", align, controlOptions, "Пока доступно добавление материала.");
                autoOperationTypeBox.AddItems(new string[] { "Выдавливание", "Вытянутый вырез" });
                autoOperationTypeBox.CurrentSelection = (short)autoOperationType;
                autoDepthBox = AddNumber(autoGroup, AutoDepthID, "Глубина, мм",
                    align, controlOptions, swNumberboxUnitType_e.swNumberBox_UnitlessDouble, 0.1, 100000, autoFeatureDepth);
                autoDepthBox.SetRange2((short)swNumberboxUnitType_e.swNumberBox_UnitlessDouble,
                    0.1, 100000, true, 0.1, 1.0, 0.1);

                manualGroup = (PropertyManagerPageGroup)page.AddGroupBox(
                    ManualGroupID, "5. Ручное", autoMode ? uncheckedGroupOptions : checkedGroupOptions);
                manualGroup.Checked = !autoMode;
                countXLabel = AddLabel(manualGroup, CountXLabelID, "Количество по X", align, controlOptions);
                countXBox = AddNumber(manualGroup, CountXID, "Количество по X",
                    align, controlOptions, swNumberboxUnitType_e.swNumberBox_UnitlessDouble, 1, 1000, countX);
                countYLabel = AddLabel(manualGroup, CountYLabelID, "Количество по Y", align, controlOptions);
                countYBox = AddNumber(manualGroup, CountYID, "Количество по Y",
                    align, controlOptions, swNumberboxUnitType_e.swNumberBox_UnitlessInteger, 1, 1000, countY);
                spacingXLabel = AddLabel(manualGroup, SpacingXLabelID, "Шаг X, мм", align, controlOptions);
                manualSpacingXBox = AddNumber(manualGroup, ManualSpacingXID, "Шаг X, мм",
                    align, controlOptions, swNumberboxUnitType_e.swNumberBox_UnitlessDouble, 1, 100000, spacingX);
                manualOffsetXBox = AddNumber(manualGroup, ManualOffsetXID, "Смещение по X, мм",
                    align, controlOptions, swNumberboxUnitType_e.swNumberBox_UnitlessDouble, -100000, 100000, manualOffsetX);
                spacingYLabel = AddLabel(manualGroup, SpacingYLabelID, "Шаг Y, мм", align, controlOptions);
                manualSpacingYBox = AddNumber(manualGroup, ManualSpacingYID, "Шаг Y, мм",
                    align, controlOptions, swNumberboxUnitType_e.swNumberBox_UnitlessDouble, 1, 100000, spacingY);
                manualOffsetYBox = AddNumber(manualGroup, ManualOffsetYID, "Смещение по Y, мм",
                    align, controlOptions, swNumberboxUnitType_e.swNumberBox_UnitlessDouble, -100000, 100000, manualOffsetY);
                marginLabel = AddLabel(manualGroup, MarginLabelID, "Отступ от границы, мм", align, controlOptions);
                manualMarginBox = AddNumber(manualGroup, ManualMarginID, "Отступ от границы, мм",
                    align, controlOptions, swNumberboxUnitType_e.swNumberBox_UnitlessDouble, 0, 100000, edgeMargin);
                manualOperationTypeBox = (PropertyManagerPageCombobox)manualGroup.AddControl2(
                    ManualOperationTypeID, (short)swPropertyManagerPageControlType_e.swControlType_Combobox,
                    "Тип операции", align, controlOptions, "Пока доступно добавление материала.");
                manualOperationTypeBox.AddItems(new string[] { "Выдавливание", "Вытянутый вырез" });
                manualOperationTypeBox.CurrentSelection = (short)operationType;
                depthLabel = AddLabel(manualGroup, DepthLabelID, "Глубина, мм", align, controlOptions);
                manualDepthBox = AddNumber(manualGroup, ManualDepthID, "Глубина, мм",
                    align, controlOptions, swNumberboxUnitType_e.swNumberBox_UnitlessDouble, 0.1, 100000, featureDepth);
                manualDepthBox.SetRange2((short)swNumberboxUnitType_e.swNumberBox_UnitlessDouble,
                    0.1, 100000, true, 0.1, 1.0, 0.1);

                UpdateParameterLabels();
            }

            private PropertyManagerPageLabel AddLabel(PropertyManagerPageGroup group, int id,
                string caption, short align, int options)
            {
                PropertyManagerPageLabel label = (PropertyManagerPageLabel)group.AddControl2(
                    id, (short)swPropertyManagerPageControlType_e.swControlType_Label,
                    caption, align, options, "");
                if (label == null) throw new Exception("Не удалось создать подпись: " + caption);
                return label;
            }

            private void ValidateElementProfileParameters()
            {
                if (elementScale <= 0.0 || Double.IsNaN(elementScale) || Double.IsInfinity(elementScale))
                    throw new Exception("Масштаб профиля должен быть больше нуля.");
                if (elementShapeType < 0 || elementShapeType > 3)
                    throw new Exception("Выбран неизвестный тип профиля элемента.");
                if (Double.IsNaN(elementRotationDeg) || Double.IsInfinity(elementRotationDeg) ||
                    elementRotationDeg < -179.0 || elementRotationDeg > 179.0)
                    throw new Exception("Поворот профиля должен находиться в диапазоне от -179 до 179 градусов.");
                PointF anchor = SketchProfileBuilder.GetAnchorPointMm(elementShapeType, sketchGeometry);
                elementAnchorXmm = anchor.X;
                elementAnchorYmm = anchor.Y;
                elementBoundaryRadiusMm = SketchProfileBuilder.GetMaximumRadiusMm(
                    elementShapeType, elementScale, sketchGeometry);
                WriteDiagnosticLog("SKETCH ANCHOR: type=" + SketchProfileBuilder.GetShapeCaption(elementShapeType) +
                    "; X=" + elementAnchorXmm.ToString("F4", CultureInfo.InvariantCulture) +
                    " мм; Y=" + elementAnchorYmm.ToString("F4", CultureInfo.InvariantCulture) +
                    " мм; centroid=area.");
            }

            private void UpdateSketchControls()
            {
                bool customSketch = elementShapeType == 3;
                if (elementScaleLabel != null)
                    ((IPropertyManagerPageControl)elementScaleLabel).Visible = true;
                if (elementScaleBox != null)
                    ((IPropertyManagerPageControl)elementScaleBox).Visible = true;
                if (elementRotationLabel != null)
                    ((IPropertyManagerPageControl)elementRotationLabel).Visible = true;
                if (elementRotationBox != null)
                    ((IPropertyManagerPageControl)elementRotationBox).Visible = true;
                if (drawSketchButton != null)
                    ((IPropertyManagerPageControl)drawSketchButton).Visible = customSketch;
            }

            private void OpenSketchEditor()
            {
                string previousGeometry = sketchGeometry;
                int previousShapeType = elementShapeType;
                double previousAnchorX = elementAnchorXmm;
                double previousAnchorY = elementAnchorYmm;
                double previousBoundaryRadius = elementBoundaryRadiusMm;

                try
                {
                    using (MyPatternMapper.Geometry.GeometryDocument saved = NativeSketchEditor.Run(sketchDocumentData))
                    {
                        if (saved == null)
                        {
                            WriteDiagnosticLog("NATIVE C SKETCH EDITOR: пользователь закрыл редактор без сохранения.");
                            return;
                        }

                        if (saved.CurveCount == 0)
                            throw new InvalidOperationException("Сохранённый эскиз не содержит геометрических объектов.");

                        string converted = NativeSketchGeometryConverter.Convert(saved);
                        string nativeDocumentData = saved.SerializeToBase64();

                        // Commit both representations only after conversion and serialization succeed.
                        sketchGeometry = converted;
                        sketchDocumentData = nativeDocumentData;
                        elementShapeType = 3;
                        ValidateElementProfileParameters();
                        UpdateSketchControls();
                        UpdatePreview();

                        WriteDiagnosticLog("NATIVE C SKETCH EDITOR: геометрия импортирована в Pattern Mapper; points=" +
                            saved.PointCount.ToString(CultureInfo.InvariantCulture) +
                            "; curves=" + saved.CurveCount.ToString(CultureInfo.InvariantCulture) +
                            "; constraints=" + saved.ConstraintCount.ToString(CultureInfo.InvariantCulture) +
                            "; encodedLength=" + sketchGeometry.Length.ToString(CultureInfo.InvariantCulture) +
                            ". Constraints are not transferred in this import stage.");
                    }
                }
                catch (Exception ex)
                {
                    sketchGeometry = previousGeometry;
                    elementShapeType = previousShapeType;
                    elementAnchorXmm = previousAnchorX;
                    elementAnchorYmm = previousAnchorY;
                    elementBoundaryRadiusMm = previousBoundaryRadius;
                    try { UpdateSketchControls(); UpdatePreview(); } catch { }

                    WriteDiagnosticLog("NATIVE C SKETCH IMPORT ERROR: " + ex);
                    MessageBox.Show(ex.Message, "Pattern Mapper — импорт нативного эскиза",
                        MessageBoxButtons.OK, MessageBoxIcon.Error);
                }
            }

            private void UpdateParameterLabels()
            {
                bool circular = patternType == 1;
                bool triangular = patternType == 2;
                countXLabel.Caption = circular ? "Закрученность, ° на кольцо" :
                    (triangular ? "Количество вершин по X" : "Количество по X");
                countXBox.SetRange2(
                    (short)swNumberboxUnitType_e.swNumberBox_UnitlessDouble,
                    circular ? -360.0 : 1.0, circular ? 360.0 : 1000.0,
                    true, 1.0, 10.0, 1.0);
                countYLabel.Caption = circular ? "Количество колец" :
                    (triangular ? "Количество рядов" : "Количество по Y");
                autoTwistLabel.Caption = "Закручивание, ° на кольцо";
                autoSpacingYLabel.Caption = triangular
                    ? "Шаг между рядами, мм (для равносторонней сетки: 0,866 × шаг X)"
                    : "Шаг Y, мм";
                spacingYLabel.Caption = triangular
                    ? "Шаг между рядами, мм (для равносторонней сетки: 0,866 × шаг X)"
                    : "Шаг Y, мм";

                // В Interop 2022 свойство Visible доступно через общий
                // интерфейс IPropertyManagerPageControl, а не через
                // конкретные классы PropertyManagerPageLabel/Numberbox.
                ((IPropertyManagerPageControl)autoTwistLabel).Visible = circular;
                ((IPropertyManagerPageControl)autoTwistBox).Visible = circular;

                // Отступ от границы всегда имеет отдельную подпись
                // и остаётся видимым в обоих типах массива.
                ((IPropertyManagerPageControl)autoMarginLabel).Visible = true;
                ((IPropertyManagerPageControl)autoMarginBox).Visible = true;
                ((IPropertyManagerPageControl)marginLabel).Visible = true;
                ((IPropertyManagerPageControl)manualMarginBox).Visible = true;
            }

            private void SetMode(bool useAuto)
            {
                if (changingMode) return;
                changingMode = true;
                try
                {
                    autoMode = useAuto;
                    if (autoGroup != null) autoGroup.Checked = autoMode;
                    if (manualGroup != null) manualGroup.Checked = !autoMode;
                    UpdatePreview();
                }
                finally { changingMode = false; }
            }

            private PropertyManagerPageNumberbox AddNumber(
                PropertyManagerPageGroup group, int id, string caption, short align, int options,
                swNumberboxUnitType_e unit, double min, double max, double value)
            {
                PropertyManagerPageNumberbox box = (PropertyManagerPageNumberbox)group.AddControl2(
                    id, (short)swPropertyManagerPageControlType_e.swControlType_Numberbox,
                    caption, align, options, "");
                if (box == null) throw new Exception("Не удалось создать числовое поле: " + caption);
                box.SetRange2((short)unit, min, max, true, 1, 10, 1);
                box.Value = value;
                return box;
            }

            internal List<IFace2> GetSelectedFacesForDiagnostics()
            {
                return GetSelectedFaces();
            }

            private List<IFace2> GetSelectedFaces()
            {
                List<IFace2> faces = new List<IFace2>();
                ModelDoc2 model = (ModelDoc2)addin.swApp.ActiveDoc;
                if (model == null) return faces;
                SelectionMgr sm = (SelectionMgr)model.SelectionManager;
                int count = sm.GetSelectedObjectCount2(PatternSelectionMark);
                for (int i = 1; i <= count; i++)
                {
                    if (sm.GetSelectedObjectType3(i, PatternSelectionMark) != (int)swSelectType_e.swSelFACES)
                        continue;
                    IFace2 face = sm.GetSelectedObject6(i, PatternSelectionMark) as IFace2;
                    if (face != null) faces.Add(face);
                }
                return faces;
            }

            private static double VectorLength(double x, double y, double z)
            {
                return Math.Sqrt(x * x + y * y + z * z);
            }

            private static double[] NormalizeVector(double x, double y, double z)
            {
                double length = VectorLength(x, y, z);
                if (length < 1e-12) throw new Exception("Нулевое направление касательной.");
                return new double[] { x / length, y / length, z / length };
            }

            private static double[] GetTangent(double[] eval, bool useU)
            {
                int index = useU ? 3 : 6;
                return NormalizeVector(eval[index], eval[index + 1], eval[index + 2]);
            }

            private static double[] ProjectDirectionToTangent(double[] eval, double[] direction)
            {
                double nx = eval[4] * eval[8] - eval[5] * eval[7];
                double ny = eval[5] * eval[6] - eval[3] * eval[8];
                double nz = eval[3] * eval[7] - eval[4] * eval[6];
                double[] normal = NormalizeVector(nx, ny, nz);
                double dot = direction[0] * normal[0] + direction[1] * normal[1] + direction[2] * normal[2];
                return NormalizeVector(
                    direction[0] - dot * normal[0],
                    direction[1] - dot * normal[1],
                    direction[2] - dot * normal[2]);
            }

            // Приближённое перемещение вдоль поверхности маленькими шагами с повторной
            // проекцией на исходную грань. Это ближе к геодезическому ходу, чем одна
            // проекция из касательной плоскости, но ещё не является точным решением геодезической.
            private double[] WalkOnFace(IFace2 face, dynamic surface, double[] startEval,
                double[] initialDirection, double signedDistance)
            {
                if (Math.Abs(signedDistance) < 1e-12) return startEval;
                const int subdivisions = 12;
                double segment = signedDistance / subdivisions;
                double sign = segment < 0 ? -1.0 : 1.0;
                double length = Math.Abs(segment);
                double[] direction = new double[] {
                    initialDirection[0] * sign,
                    initialDirection[1] * sign,
                    initialDirection[2] * sign
                };
                double[] current = startEval;

                for (int step = 0; step < subdivisions; step++)
                {
                    direction = ProjectDirectionToTangent(current, direction);
                    double tx = current[0] + direction[0] * length;
                    double ty = current[1] + direction[1] * length;
                    double tz = current[2] + direction[2] * length;

                    double[] closest = face.GetClosestPointOn(tx, ty, tz) as double[];
                    if (closest == null || closest.Length < 5)
                        throw new Exception("Не удалось продолжить путь по поверхности.");
                    double[] next = surface.Evaluate(closest[3], closest[4], 1, 1) as double[];
                    if (next == null || next.Length < 9)
                        throw new Exception("Не удалось вычислить поверхность на очередном шаге.");

                    double error = VectorLength(closest[0] - tx, closest[1] - ty, closest[2] - tz);
                    // Более строгий допуск не позволяет проекции «прилипать» к краю обрезанной грани.
                    if (error > Math.Max(length * 0.25, 0.000001))
                        throw new Exception("Точка массива вышла за пределы выбранной грани. Уменьшите шаг или количество элементов.");

                    current = next;
                    direction = ProjectDirectionToTangent(current, direction);
                }
                return current;
            }

            // Возвращает null, если конкретная позиция или промежуточный шаг вышли за грань.
            // Это позволяет пропустить только проблемный элемент, не отменяя весь массив.
            private double[] TryWalkOnFace(IFace2 face, dynamic surface, double[] startEval,
                double[] direction, double distance)
            {
                try { return WalkOnFace(face, surface, startEval, direction, distance); }
                catch { return null; }
            }

            // Проверка единого кругового хитбокса по минимальному расстоянию
            // до предварительно дискретизированной границы грани.
            private bool HasBoundaryClearance(BoundaryHitbox hitbox, double[] point, double margin)
            {
                double elementRadiusMeters = Math.Max(0.000001, elementBoundaryRadiusMm * 0.001);
                double requiredClearance = Math.Max(0.0, margin) * 0.001 + elementRadiusMeters;
                return hitbox != null && hitbox.HasClearance(point, requiredClearance);
            }

            private List<double[]> CalculateSurfacePlacements(IFace2 face, double activeCountX, double activeCountY,
                double activeSpacingX, double activeSpacingY, double activeMargin,
                double activeOffsetX, double activeOffsetY, out bool faceInSurfaceSense,
                bool triangularGrid = false)
            {
                // Присваиваем out-параметр до любых возможных ранних return.
                faceInSurfaceSense = face.FaceInSurfaceSense();
                double[] uv = face.GetUVBounds() as double[];
                if (uv == null || uv.Length < 4)
                    throw new Exception("Не удалось получить UV-границы грани.");

                double uCenter = (uv[0] + uv[1]) * 0.5;
                double vCenter = (uv[2] + uv[3]) * 0.5;
                dynamic surface = face.GetSurface();

                if (autoMode && Math.Abs(activeOffsetX) < 1e-9 && Math.Abs(activeOffsetY) < 1e-9)
                {
                    List<double[]> parametricPlacements;
                    if (SurfacePatternMacroFeature.TryCalculateParametricPlacements(
                        face, (int)Math.Round(activeCountX), (int)Math.Round(activeCountY),
                        activeSpacingX, activeMargin, elementBoundaryRadiusMm, triangularGrid,
                        out parametricPlacements, "PREVIEW"))
                        return parametricPlacements;
                }
                double[] centerEval = surface.Evaluate(uCenter, vCenter, 1, 1) as double[];
                if (centerEval == null || centerEval.Length < 9)
                    throw new Exception("Не удалось вычислить центральную точку поверхности.");

                double[] centerClosest = face.GetClosestPointOn(centerEval[0], centerEval[1], centerEval[2]) as double[];
                if (centerClosest == null || centerClosest.Length < 5)
                    throw new Exception("Не удалось проверить центральную точку на обрезанной грани.");

                double centerError = VectorLength(centerClosest[0] - centerEval[0],
                    centerClosest[1] - centerEval[1], centerClosest[2] - centerEval[2]);
                if (centerError > 0.00001)
                    throw new Exception("Центр UV-области находится вне обрезанной грани. Выберите другую грань.");

                double[] uDirection = GetTangent(centerEval, true);
                double[] vDirection = GetTangent(centerEval, false);
                double dot = uDirection[0] * vDirection[0] + uDirection[1] * vDirection[1] + uDirection[2] * vDirection[2];
                vDirection = NormalizeVector(
                    vDirection[0] - dot * uDirection[0],
                    vDirection[1] - dot * uDirection[1],
                    vDirection[2] - dot * uDirection[2]);

                // Смещаем центр всей сетки по поверхности: сначала по Y,
                // затем по X в новой касательной плоскости.
                if (Math.Abs(activeOffsetY) > 1e-9)
                {
                    double[] shiftedY = TryWalkOnFace(face, surface, centerEval, vDirection, activeOffsetY * 0.001);
                    if (shiftedY == null) return new List<double[]>();
                    centerEval = shiftedY;
                }
                if (Math.Abs(activeOffsetX) > 1e-9)
                {
                    double[] shiftedU = GetTangent(centerEval, true);
                    double[] shiftedX = TryWalkOnFace(face, surface, centerEval, shiftedU, activeOffsetX * 0.001);
                    if (shiftedX == null) return new List<double[]>();
                    centerEval = shiftedX;
                }
                uDirection = GetTangent(centerEval, true);
                vDirection = GetTangent(centerEval, false);
                dot = uDirection[0] * vDirection[0] + uDirection[1] * vDirection[1] + uDirection[2] * vDirection[2];
                vDirection = NormalizeVector(vDirection[0] - dot * uDirection[0],
                    vDirection[1] - dot * uDirection[1], vDirection[2] - dot * uDirection[2]);

                List<double[]> placements = new List<double[]>();
                double previewElementRadiusMm = elementBoundaryRadiusMm;
                BoundaryHitbox boundaryHitbox = BoundaryHitbox.Create(
                    face, (Math.Max(0.0, activeMargin) + previewElementRadiusMm) * 0.001);
                double stepX = activeSpacingX * 0.001;
                double stepY = activeSpacingY * 0.001;
                int nxCount = (int)Math.Round(activeCountX);
                int nyCount = (int)Math.Round(activeCountY);

                // Для полной цилиндрической грани не используем WalkOnFace:
                // движение по касательной около шва может терять часть точек.
                // Раскладываем сетку непосредственно в периодических UV-координатах.
                if (autoMode && nxCount > 0 && nyCount > 0 &&
                    Math.Abs(activeOffsetX) < 1e-9 && Math.Abs(activeOffsetY) < 1e-9)
                {
                    try
                    {
                        if (Convert.ToBoolean(surface.IsCylinder(), CultureInfo.InvariantCulture))
                        {
                            double cylinderUMin = uv[0];
                            double cylinderUMax = uv[1];
                            double cylinderUSpan = Math.Abs(cylinderUMax - cylinderUMin);
                            if (cylinderUSpan >= 2.0 * Math.PI - 1e-3)
                            {
                                double[] centerUv = face.GetClosestPointOn(
                                    centerEval[0], centerEval[1], centerEval[2]) as double[];
                                double vMetric = VectorLength(centerEval[6], centerEval[7], centerEval[8]);
                                if (centerUv != null && centerUv.Length >= 5 && vMetric > 1e-12)
                                {
                                    double uCenterOnFace = centerUv[3];
                                    double vCenterOnFace = centerUv[4];
                                    double uStep = cylinderUSpan / nxCount;

                                    // На цилиндре используем гексагональную упаковку:
                                    // соседние ряды смещены на половину окружного шага,
                                    // а осевой шаг равен sqrt(3)/2 от фактического
                                    // окружного расстояния между соседями.
                                    double uMetric = VectorLength(centerEval[3], centerEval[4], centerEval[5]);
                                    double circumferenceMm = cylinderUSpan * uMetric * 1000.0;
                                    double circumferentialPitchMm = circumferenceMm / nxCount;
                                    double hexRowPitchMm = circumferentialPitchMm * 0.8660254037844386;
                                    double cylinderAxialLengthMm = Math.Abs(uv[3] - uv[2]) * vMetric * 1000.0;
                                    int hexRowCount = Math.Max(1, (int)Math.Floor(cylinderAxialLengthMm / Math.Max(0.001, hexRowPitchMm)) + 1);
                                    int accepted = 0;
                                    for (int row = 0; row < hexRowCount; row++)
                                    {
                                        double rowDistance = (row - (hexRowCount - 1) * 0.5) * hexRowPitchMm * 0.001;
                                        double v = vCenterOnFace + rowDistance / vMetric;
                                        double rowPhase = (row % 2 == 1) ? 0.5 * uStep : 0.0;
                                        for (int column = 0; column < nxCount; column++)
                                        {
                                            double u = uCenterOnFace + (column - (nxCount - 1) * 0.5) * uStep + rowPhase;
                                            double[] pointEval = surface.Evaluate(u, v, 1, 1) as double[];
                                            if (pointEval == null || pointEval.Length < 9) continue;

                                            double[] onFace = face.GetClosestPointOn(
                                                pointEval[0], pointEval[1], pointEval[2]) as double[];
                                            if (onFace == null || onFace.Length < 5) continue;
                                            double faceError = VectorLength(
                                                onFace[0] - pointEval[0],
                                                onFace[1] - pointEval[1],
                                                onFace[2] - pointEval[2]);
                                            if (faceError > 0.00002) continue;
                                            if (!HasBoundaryClearance(boundaryHitbox, pointEval, activeMargin)) continue;
                                            placements.Add(pointEval);
                                            accepted++;
                                        }
                                    }

                                    MyPatternMapperAddin.WriteDiagnosticLog(
                                        "CYLINDER HEX UV PREVIEW: candidates=" +
                                        (nxCount * hexRowCount).ToString(CultureInfo.InvariantCulture) +
                                        "; accepted=" + accepted.ToString(CultureInfo.InvariantCulture) +
                                        "; rows=" + hexRowCount.ToString(CultureInfo.InvariantCulture) +
                                        "; circumferencePitch=" + circumferentialPitchMm.ToString("F3", CultureInfo.InvariantCulture) +
                                        " мм; axialPitch=" + hexRowPitchMm.ToString("F3", CultureInfo.InvariantCulture) +
                                        " мм; stagger=half-step; U-span=" + cylinderUSpan.ToString("F4", CultureInfo.InvariantCulture) +
                                        " rad; V-metric=" + vMetric.ToString("F6", CultureInfo.InvariantCulture) + ".");
                                    return placements;
                                }
                            }
                        }
                    }
                    catch (Exception ex)
                    {
                        MyPatternMapperAddin.WriteDiagnosticLog(
                            "CYLINDER UV PREVIEW FALLBACK: " + ex.Message);
                    }
                }

                // Полный цилиндр замыкается по U: немного корректируем шаг,
                // чтобы элементы равномерно распределились по всей окружности.
                try
                {
                    if (autoMode && Convert.ToBoolean(surface.IsCylinder(), CultureInfo.InvariantCulture))
                    {
                        Array cylinderParams = surface.CylinderParams as Array;
                        if (cylinderParams != null && cylinderParams.Length >= 7)
                        {
                            int cp = cylinderParams.GetLowerBound(0);
                            double cylinderRadius = Convert.ToDouble(cylinderParams.GetValue(cp + 6), CultureInfo.InvariantCulture);
                            double uSpan = Math.Abs(uv[1] - uv[0]);
                            if (uSpan >= 2.0 * Math.PI - 1e-3 && cylinderRadius > 1e-12 && nxCount > 0)
                                stepX = (2.0 * Math.PI * cylinderRadius) / nxCount;
                        }
                    }
                }
                catch { }

                // Диагностика причин отклонения точек. Сами критерии размещения не меняются.
                int previewCandidates = 0, previewRowsRejected = 0;
                int previewWalkRejected = 0, previewBoundaryRejected = 0;
                double previewMinBoundaryMm = double.MaxValue;
                double previewMaxBoundaryMm = 0.0;
                double previewRequiredClearanceMm = Math.Max(0.0, activeMargin) + previewElementRadiusMm;

                // Ряды строятся по поверхности от центральной строки: сначала
                // смещаемся по Y, затем каждый ряд — по X.
                for (int row = 0; row < nyCount; row++)
                {
                    double offsetY = (row - (nyCount - 1) * 0.5) * stepY;
                    double[] rowStart = TryWalkOnFace(face, surface, centerEval, vDirection, offsetY);
                    if (rowStart == null) { previewRowsRejected++; continue; }
                    double[] rowUDirection = GetTangent(rowStart, true);
                    double rowStagger = triangularGrid && nyCount > 1
                        ? ((row % 2 == 0) ? -0.25 : 0.25) * stepX
                        : 0.0;

                    for (int column = 0; column < nxCount; column++)
                    {
                        previewCandidates++;
                        double offsetX = (column - (nxCount - 1) * 0.5) * stepX + rowStagger;
                        double[] point = TryWalkOnFace(face, surface, rowStart, rowUDirection, offsetX);
                        if (point == null) { previewWalkRejected++; continue; }
                        double boundaryDistanceMm = boundaryHitbox.GetMinimumDistanceMm(point);
                        if (!double.IsNaN(boundaryDistanceMm))
                        {
                            previewMinBoundaryMm = Math.Min(previewMinBoundaryMm, boundaryDistanceMm);
                            previewMaxBoundaryMm = Math.Max(previewMaxBoundaryMm, boundaryDistanceMm);
                        }
                        if (!HasBoundaryClearance(boundaryHitbox, point, activeMargin))
                        { previewBoundaryRejected++; continue; }
                        placements.Add(point);
                    }
                }
                MyPatternMapperAddin.WriteDiagnosticLog("PLACEMENT DIAGNOSTIC PREVIEW: candidates=" +
                    previewCandidates.ToString(CultureInfo.InvariantCulture) +
                    "; accepted=" + placements.Count.ToString(CultureInfo.InvariantCulture) +
                    "; rowWalkRejected=" + previewRowsRejected.ToString(CultureInfo.InvariantCulture) +
                    "; pointWalkRejected=" + previewWalkRejected.ToString(CultureInfo.InvariantCulture) +
                    "; boundaryRejected=" + previewBoundaryRejected.ToString(CultureInfo.InvariantCulture) +
                    "; requiredClearance=" + previewRequiredClearanceMm.ToString("F3", CultureInfo.InvariantCulture) +
                    " мм; minBoundaryDistance=" + (previewMinBoundaryMm == double.MaxValue ? "n/a" : previewMinBoundaryMm.ToString("F3", CultureInfo.InvariantCulture)) +
                    " мм; maxBoundaryDistance=" + previewMaxBoundaryMm.ToString("F3", CultureInfo.InvariantCulture) +
                    " мм; boundarySamples=" + boundaryHitbox.SampleCount.ToString(CultureInfo.InvariantCulture) +
                    "; maxSampleArc=" + boundaryHitbox.MaxSampleArcLengthMm.ToString("F4", CultureInfo.InvariantCulture) + " мм.");
                return placements;
            }

            private List<double[]> CalculateCircularSurfacePlacements(IFace2 face, double activeCountX, double activeCountY,
                double activeSpacingX, double activeSpacingY, double activeMargin,
                double activeOffsetX, double activeOffsetY, out bool faceInSurfaceSense)
            {
                // Присваиваем out-параметр до любых возможных ранних return.
                faceInSurfaceSense = face.FaceInSurfaceSense();
                double[] uv = face.GetUVBounds() as double[];
                if (uv == null || uv.Length < 4)
                    throw new Exception("Не удалось получить UV-границы грани.");

                double uCenter = (uv[0] + uv[1]) * 0.5;
                double vCenter = (uv[2] + uv[3]) * 0.5;
                dynamic surface = face.GetSurface();
                double[] centerEval = surface.Evaluate(uCenter, vCenter, 1, 1) as double[];
                if (centerEval == null || centerEval.Length < 9)
                    throw new Exception("Не удалось вычислить центральную точку поверхности.");

                double[] centerClosest = face.GetClosestPointOn(centerEval[0], centerEval[1], centerEval[2]) as double[];
                if (centerClosest == null || centerClosest.Length < 5)
                    throw new Exception("Не удалось проверить центральную точку на обрезанной грани.");

                double centerError = VectorLength(centerClosest[0] - centerEval[0],
                    centerClosest[1] - centerEval[1], centerClosest[2] - centerEval[2]);
                if (centerError > 0.00001)
                    throw new Exception("Центр UV-области находится вне обрезанной грани. Выберите другую грань.");

                double[] axisU = GetTangent(centerEval, true);
                double[] axisV = GetTangent(centerEval, false);
                double dot = axisU[0] * axisV[0] + axisU[1] * axisV[1] + axisU[2] * axisV[2];
                axisV = NormalizeVector(axisV[0] - dot * axisU[0],
                    axisV[1] - dot * axisU[1], axisV[2] - dot * axisU[2]);

                // Смещаем центр круговой раскладки по поверхности.
                if (Math.Abs(activeOffsetY) > 1e-9)
                {
                    double[] shiftedY = TryWalkOnFace(face, surface, centerEval, axisV, activeOffsetY * 0.001);
                    if (shiftedY == null) return new List<double[]>();
                    centerEval = shiftedY;
                }
                if (Math.Abs(activeOffsetX) > 1e-9)
                {
                    double[] shiftedU = GetTangent(centerEval, true);
                    double[] shiftedX = TryWalkOnFace(face, surface, centerEval, shiftedU, activeOffsetX * 0.001);
                    if (shiftedX == null) return new List<double[]>();
                    centerEval = shiftedX;
                }
                axisU = GetTangent(centerEval, true);
                axisV = GetTangent(centerEval, false);
                dot = axisU[0] * axisV[0] + axisU[1] * axisV[1] + axisU[2] * axisV[2];
                axisV = NormalizeVector(axisV[0] - dot * axisU[0],
                    axisV[1] - dot * axisU[1], axisV[2] - dot * axisU[2]);

                List<double[]> positions = new List<double[]>();
                double previewElementRadiusMm = elementBoundaryRadiusMm;
                BoundaryHitbox boundaryHitbox = BoundaryHitbox.Create(
                    face, (Math.Max(0.0, activeMargin) + previewElementRadiusMm) * 0.001);
                // Центральная позиция также должна выдерживать заданный отступ.
                if (HasBoundaryClearance(boundaryHitbox, centerEval, activeMargin))
                    positions.Add(centerEval);

                int rings = (int)Math.Round(activeCountY);
                double radialStep = activeSpacingX * 0.001;
                double circumferentialStep = activeSpacingY * 0.001;

                for (int ring = 1; ring <= rings; ring++)
                {
                    double radius = ring * radialStep;
                    int elementsInRing = Math.Max(6,
                        (int)Math.Round((2.0 * Math.PI * radius) / circumferentialStep));
                    double angularStep = 2.0 * Math.PI / elementsInRing;
                    // Чередуем фазу колец на половину углового шага, чтобы
                    // элементы следующего кольца попадали в промежутки предыдущего.
                    // Базовое шахматное смещение сохраняет заполнение промежутков.
                    // Дополнительный угол закрученности применяется на каждом следующем кольце.
                    double staggerPhase = (ring % 2 == 0) ? angularStep * 0.5 : 0.0;
                    double twistPhase = ring * activeCountX * Math.PI / 180.0;
                    double phase = staggerPhase + twistPhase;

                    for (int i = 0; i < elementsInRing; i++)
                    {
                        double angle = i * angularStep + phase;
                        double dx = Math.Cos(angle);
                        double dy = Math.Sin(angle);
                        double[] radialDirection = NormalizeVector(
                            axisU[0] * dx + axisV[0] * dy,
                            axisU[1] * dx + axisV[1] * dy,
                            axisU[2] * dx + axisV[2] * dy);

                        double[] point = TryWalkOnFace(face, surface, centerEval, radialDirection, radius);
                        if (point == null) continue;
                        if (!HasBoundaryClearance(boundaryHitbox, point, activeMargin)) continue;
                        if (positions.Count >= 100)
                            throw new Exception("Круговой массив превышает ограничение 100 фактически размещаемых элементов.");
                        positions.Add(point);
                    }
                }
                return positions;
            }

            private Body2 CreateTemporaryCylinder(double[] surfaceEval, bool faceInSurfaceSense)
            {
                double x = surfaceEval[0], y = surfaceEval[1], z = surfaceEval[2];
                double nx = surfaceEval[4] * surfaceEval[8] - surfaceEval[5] * surfaceEval[7];
                double ny = surfaceEval[5] * surfaceEval[6] - surfaceEval[3] * surfaceEval[8];
                double nz = surfaceEval[3] * surfaceEval[7] - surfaceEval[4] * surfaceEval[6];
                double[] normal = NormalizeVector(nx, ny, nz);
                nx = normal[0]; ny = normal[1]; nz = normal[2];
                if (faceInSurfaceSense) { nx = -nx; ny = -ny; nz = -nz; }

                const double overlap = 0.00025;
                const double radius = 0.0004;
                double depth = featureDepth * 0.001;
                double[] cylinderData = {
                    x - nx * overlap, y - ny * overlap, z - nz * overlap,
                    nx, ny, nz, radius, depth + overlap
                };
                dynamic modeler = addin.swApp.GetModeler();
                Body2 body = modeler.CreateBodyFromCyl(cylinderData) as Body2;
                if (body == null) throw new Exception("Не удалось создать временное тело предпросмотра.");
                return body;
            }

            private void ClearPreview()
            {
                ModelDoc2 model = null;
                try { model = (ModelDoc2)addin.swApp.ActiveDoc; } catch { }
                foreach (Body2 body in previewBodies)
                {
                    try { if (body != null && model != null) body.Hide(model); } catch { }
                }
                previewBodies.Clear();
                // Перерисовка выполняется один раз после построения нового предпросмотра.
                // Промежуточный GraphicsRedraw2 здесь вызывал мигание пустой модели.
            }

            private void UpdatePreview()
            {
                if (previewUpdating || page == null) return;
                previewUpdating = true;
                System.Diagnostics.Stopwatch previewTotalTimer = System.Diagnostics.Stopwatch.StartNew();
                double clearPreviewMs = 0.0, autoCountMs = 0.0, placementMs = 0.0, wireDisplayMs = 0.0;
                int previewPlacementCount = 0;
                try
                {
                    PointF previewAnchor = SketchProfileBuilder.GetAnchorPointMm(elementShapeType, sketchGeometry);
                    elementAnchorXmm = previewAnchor.X;
                    elementAnchorYmm = previewAnchor.Y;
                    elementBoundaryRadiusMm = SketchProfileBuilder.GetMaximumRadiusMm(
                        elementShapeType, elementScale, sketchGeometry);
                    System.Diagnostics.Stopwatch phaseTimer = System.Diagnostics.Stopwatch.StartNew();
                    ClearPreview();
                    clearPreviewMs = phaseTimer.Elapsed.TotalMilliseconds;

                    if (elementShapeType == 3)
                    {
                        SketchProfileBuilder.ProfileDiagnostics geometryInfo =
                            SketchProfileBuilder.GetProfileDiagnostics(sketchGeometry);
                        WriteDiagnosticLog("SKETCH GEOMETRY DIAGNOSTICS: " + geometryInfo.ToLogString());
                        // Защитный предел диагностической сборки: не запускаем тысячи
                        // операций CreateWireBody/Display3 для чрезмерно детализированного профиля.
                        bool analyticConicProfile = SketchProfileBuilder.CanBuildAnalyticConicProfile(sketchGeometry);
                        // Mixed UV contours (ellipse/circular arcs + Catmull-Rom spline +
                        // optional lines) are built by the exact same solid builder used
                        // by Macro Feature. Allow them through the safety gate; the preview
                        // below will display the resulting B-rep edges as temporary wires.
                        bool mixedUvPreviewProfile = SketchProfileBuilder.CanBuildMixedUvContourPreview(sketchGeometry);
                        if (geometryInfo.TotalContourVertices > 120 && !analyticConicProfile && !mixedUvPreviewProfile)
                        {
                            WriteDiagnosticLog("PREVIEW SAFETY STOP: профиль содержит " +
                                geometryInfo.TotalContourVertices.ToString(CultureInfo.InvariantCulture) +
                                " вершин контуров и не распознан как поддерживаемый аналитический или смешанный UV-контур. " +
                                "Тяжёлое построение остановлено для защиты SOLIDWORKS.");
                            return;
                        }
                        if (analyticConicProfile)
                            WriteDiagnosticLog("ANALYTIC PROFILE: дуги окружностей/эллипсов и линии будут переданы SOLIDWORKS без полигональной аппроксимации.");
                        if (mixedUvPreviewProfile)
                            WriteDiagnosticLog("MIXED UV PREVIEW: профиль допущен защитным фильтром; предпросмотр будет построен через общий UV-маршрут и рёбра временного тела; tessellation=false.");
                    }

                    double activeSpacingX = autoMode ? autoSpacingX : spacingX;
                    double activeSpacingY = autoMode ? autoSpacingY : spacingY;
                    double activeMargin = autoMode ? autoEdgeMargin : edgeMargin;
                    double activeOffsetX = autoMode ? autoOffsetX : manualOffsetX;
                    double activeOffsetY = autoMode ? autoOffsetY : manualOffsetY;
                    double activeDepth = autoMode ? autoFeatureDepth : featureDepth;
                    int activeOperation = autoMode ? autoOperationType : operationType;
                    WriteDiagnosticLog("PREVIEW DEPTH: mode=" + (autoMode ? "Auto" : "Manual") +
                        "; depth=" + activeDepth.ToString("F3", CultureInfo.InvariantCulture) + " мм.");
                    WriteDiagnosticLog("PREVIEW OPERATION: mode=" + (autoMode ? "Auto" : "Manual") +
                        "; operation=" + (activeOperation == 1 ? "Cut" : "Extrude") +
                        "; profileScale=" + elementScale.ToString("F2", CultureInfo.InvariantCulture) +
                        "; profileRotationDeg=" + elementRotationDeg.ToString("F0", CultureInfo.InvariantCulture) + ".");
                    if ((activeOperation != 0 && activeOperation != 1) ||
                        activeSpacingX <= 0 || activeSpacingY <= 0 || activeDepth < 0.1) return;

                    List<IFace2> faces = GetSelectedFaces();
                    if (faces.Count == 0) return;
                    Body2 previewSourceBody = faces[0].GetBody() as Body2;
                    if (previewSourceBody == null) return;
                    for (int faceIndex = 1; faceIndex < faces.Count; faceIndex++)
                    {
                        Body2 faceBody = faces[faceIndex].GetBody() as Body2;
                        if (!MyPatternMapperAddin.AreSameBodies(addin.swApp, faceBody, previewSourceBody, "PREVIEW"))
                        {
                            WriteDiagnosticLog("Предпросмотр: выберите грани одного твёрдого тела.");
                            return;
                        }
                    }
                    ModelDoc2 model = (ModelDoc2)addin.swApp.ActiveDoc;
                    if (model == null || model.GetType() != (int)swDocumentTypes_e.swDocPART) return;

                    SurfaceFadeGroupContext previewFadeContext = null;
                    if (fadeEnabled)
                    {
                        try
                        {
                            previewFadeContext = SurfaceFadeGroupContext.Create(addin.swApp as ISldWorks, faces);
                            WriteDiagnosticLog("PREVIEW FADE GROUP CONTEXT: result=SUCCESS; faces=" +
                                previewFadeContext.FaceCount.ToString(CultureInfo.InvariantCulture) +
                                "; internalEdges=" + previewFadeContext.InternalEdgeCount.ToString(CultureInfo.InvariantCulture) +
                                "; outerEdges=" + previewFadeContext.OuterEdges.Count.ToString(CultureInfo.InvariantCulture) +
                                "; centroid=(" + (previewFadeContext.AreaCentroid[0] * 1000.0).ToString("F3", CultureInfo.InvariantCulture) +
                                "," + (previewFadeContext.AreaCentroid[1] * 1000.0).ToString("F3", CultureInfo.InvariantCulture) +
                                "," + (previewFadeContext.AreaCentroid[2] * 1000.0).ToString("F3", CultureInfo.InvariantCulture) + ")mm.");
                        }
                        catch (Exception fadeContextError)
                        {
                            WriteDiagnosticLog("PREVIEW FADE GROUP CONTEXT: FAILED; " + fadeContextError);
                            return;
                        }
                    }

                    List<KeyValuePair<double[], bool>> allPlacements = new List<KeyValuePair<double[], bool>>();
                    List<double> allPlacementFadeScales = new List<double>();
                    // Значения для итоговой записи должны быть доступны после завершения цикла по граням.
                    double diagnosticCountX = countX;
                    double diagnosticCountY = countY;
                    for (int faceIndex = 0; faceIndex < faces.Count; faceIndex++)
                    {
                        IFace2 activeFace = faces[faceIndex];
                        double activeCountX = countX;
                        double activeCountY = countY;

                        if (autoMode)
                        {
                            if (patternType == 1) activeCountX = autoTwist;
                            System.Diagnostics.Stopwatch autoTimer = System.Diagnostics.Stopwatch.StartNew();
                            SurfacePatternMacroFeature.CalculateAutoCounts(
                                activeFace, patternType, activeSpacingX, activeSpacingY,
                                out activeCountX, out activeCountY);
                            autoCountMs += autoTimer.Elapsed.TotalMilliseconds;
                            if (patternType == 1) activeCountX = autoTwist;
                        }
                        else
                        {
                            if ((patternType == 0 || patternType == 2) &&
                                (int)Math.Round(activeCountX) * (int)Math.Round(activeCountY) > 100)
                                return;
                        }

                        if (previewFadeContext != null && autoMode && (patternType == 0 || patternType == 2))
                        {
                            double densityFactor = SurfacePatternMacroFeature.GetFadeAdaptiveDensityFactor(
                                activeSpacingX, activeSpacingY, elementBoundaryRadiusMm, fadeEdgeScale,
                                activeCountX, activeCountY);
                            activeCountX = Math.Min(5000.0, Math.Ceiling(activeCountX * densityFactor));
                            activeCountY = Math.Min(5000.0, Math.Ceiling(activeCountY * densityFactor));
                            if (activeCountX * activeCountY > 5000.0)
                            {
                                double cap = Math.Sqrt(5000.0 / (activeCountX * activeCountY));
                                activeCountX = Math.Max(1.0, Math.Floor(activeCountX * cap));
                                activeCountY = Math.Max(1.0, Math.Floor(activeCountY * cap));
                            }
                            WriteDiagnosticLog("FADE ADAPTIVE DENSITY PREVIEW: factor=" + densityFactor.ToString("F3", CultureInfo.InvariantCulture) +
                                "; candidateCounts=" + activeCountX.ToString("F0", CultureInfo.InvariantCulture) + "x" +
                                activeCountY.ToString("F0", CultureInfo.InvariantCulture) + "; baseSpacing=" +
                                activeSpacingX.ToString("F3", CultureInfo.InvariantCulture) + "x" +
                                activeSpacingY.ToString("F3", CultureInfo.InvariantCulture) + " мм.");
                        }
                        diagnosticCountX = activeCountX;
                        diagnosticCountY = activeCountY;

                        if ((patternType == 0 || patternType == 2) &&
                            (int)Math.Round(activeCountX) * (int)Math.Round(activeCountY) > 5000)
                            return;

                        bool faceSense;
                        System.Diagnostics.Stopwatch oneFacePlacementTimer = System.Diagnostics.Stopwatch.StartNew();
                        List<double[]> facePlacements;
                        if (patternType == 1)
                        {
                            facePlacements = CalculateCircularSurfacePlacements(activeFace, activeCountX, activeCountY,
                                activeSpacingX, activeSpacingY, activeMargin, activeOffsetX, activeOffsetY, out faceSense);
                        }
                        else
                        {
                            facePlacements = CalculateSurfacePlacements(activeFace, activeCountX, activeCountY,
                                activeSpacingX, activeSpacingY, activeMargin, activeOffsetX, activeOffsetY,
                                out faceSense, patternType == 2);
                        }
                        placementMs += oneFacePlacementTimer.Elapsed.TotalMilliseconds;

                        if (patternType == 2)
                        {
                            WriteDiagnosticLog("TRIANGULAR GRID PREVIEW: face=" +
                                (faceIndex + 1).ToString(CultureInfo.InvariantCulture) +
                                "; uniqueVertices=" + facePlacements.Count.ToString(CultureInfo.InvariantCulture) +
                                "; rows=" + Math.Round(activeCountY).ToString(CultureInfo.InvariantCulture) +
                                "; stepX=" + activeSpacingX.ToString("F3", CultureInfo.InvariantCulture) +
                                " мм; stepY=" + activeSpacingY.ToString("F3", CultureInfo.InvariantCulture) +
                                " мм; stagger=half-step; vertices are generated once per row/column.");
                        }

                        double[] facePreviewFadeScales = new double[facePlacements.Count];
                        for (int i = 0; i < facePreviewFadeScales.Length; i++)
                            facePreviewFadeScales[i] = 1.0;
                        if (previewFadeContext != null)
                        {
                            for (int fadeIndex = 0; fadeIndex < facePlacements.Count; fadeIndex++)
                            {
                                double dCenter, dBoundary, fadeT, localScale;
                                string fadeDiagnostic;
                                bool fadeOk = previewFadeContext.TryEvaluate(activeFace, facePlacements[fadeIndex],
                                    fadeEdgeScale, out dCenter, out dBoundary, out fadeT, out localScale, out fadeDiagnostic);
                                WriteDiagnosticLog("PREVIEW FADE GROUP SAMPLE: face=" +
                                    (faceIndex + 1).ToString(CultureInfo.InvariantCulture) +
                                    "; element=" + (fadeIndex + 1).ToString(CultureInfo.InvariantCulture) +
                                    "; result=" + (fadeOk ? "SUCCESS" : "FAILED") + "; " + fadeDiagnostic + ".");
                                if (!fadeOk) return;
                                facePreviewFadeScales[fadeIndex] = localScale;
                            }
                        }
                        if (previewFadeContext != null && autoMode && (patternType == 0 || patternType == 2))
                        {
                            List<double[]> adaptivePoints;
                            List<double> adaptiveScales;
                            SurfacePatternMacroFeature.FilterFadeAdaptivePlacements(
                                facePlacements, new List<double>(facePreviewFadeScales),
                                activeSpacingX, activeSpacingY, elementBoundaryRadiusMm,
                                out adaptivePoints, out adaptiveScales);
                            WriteDiagnosticLog("FADE ADAPTIVE SPACING PREVIEW: candidates=" + facePlacements.Count.ToString(CultureInfo.InvariantCulture) +
                                "; accepted=" + adaptivePoints.Count.ToString(CultureInfo.InvariantCulture) +
                                "; rejected=" + (facePlacements.Count - adaptivePoints.Count).ToString(CultureInfo.InvariantCulture) + ".");
                            facePlacements = adaptivePoints;
                            facePreviewFadeScales = adaptiveScales.ToArray();
                        }
                        for (int i = 0; i < facePlacements.Count; i++)
                        {
                            allPlacements.Add(new KeyValuePair<double[], bool>(facePlacements[i], faceSense));
                            allPlacementFadeScales.Add(facePreviewFadeScales[i]);
                        }
                        // Live preview has its own safety limit. The final Macro Feature
                        // supports up to 5000 placements; preview is intentionally capped
                        // lower because every displayed wire body is a temporary COM object.
                        const int MaxPreviewPlacements = 1000;
                        if (allPlacements.Count > MaxPreviewPlacements)
                        {
                            WriteDiagnosticLog("PREVIEW SAFETY STOP: рассчитано " +
                                allPlacements.Count.ToString(CultureInfo.InvariantCulture) +
                                " элементов; безопасный предел предпросмотра=" +
                                MaxPreviewPlacements.ToString(CultureInfo.InvariantCulture) +
                                ". Увеличьте шаг массива или уменьшите количество элементов.");
                            return;
                        }
                    }
                    previewPlacementCount = allPlacements.Count;
                    if (allPlacements.Count == 0)
                    {
                        WriteDiagnosticLog("PREVIEW PLACEMENTS: нет допустимых точек размещения; count=" +
                            diagnosticCountX.ToString("F0", CultureInfo.InvariantCulture) + "x" + diagnosticCountY.ToString("F0", CultureInfo.InvariantCulture) +
                            "; auto=" + autoMode.ToString() + "; margin=" + activeMargin.ToString("F3", CultureInfo.InvariantCulture) + " мм; shape=" +
                            SketchProfileBuilder.GetShapeCaption(elementShapeType) +
                            "; boundaryRadius=" + elementBoundaryRadiusMm.ToString("F3", CultureInfo.InvariantCulture) +
                            " мм; spacingX=" + activeSpacingX.ToString("F3", CultureInfo.InvariantCulture) +
                            " мм; spacingY=" + activeSpacingY.ToString("F3", CultureInfo.InvariantCulture) +
                            " мм; проверьте размер грани, масштаб/размер эскиза и отступ от границы.");
                        return;
                    }

                    phaseTimer.Restart();
                    for (int i = 0; i < allPlacements.Count; i++)
                    {
                        // A periodic cylindrical face has only two topological edges
                        // (the two circular rims). Its longitudinal generators are
                        // not B-rep edges, so draw them explicitly in the wire preview.
                        // Initialize out variables explicitly for definite-assignment
                        // analysis; TryGetSingleCirclePreviewProfile may return false.
                        float customCircleRadiusMm = 0.0f;
                        PointF customCircleCenterOffsetMm = PointF.Empty;
                        bool isSingleCustomCircle = elementShapeType == 3 &&
                            TryGetSingleCirclePreviewProfile(sketchGeometry,
                                new PointF((float)elementAnchorXmm, (float)elementAnchorYmm),
                                out customCircleCenterOffsetMm, out customCircleRadiusMm);
                        if (i == 0)
                        {
                            // Only the first placement gets the complete wire body:
                            // both profile contours plus all connecting side edges.
                            if (elementShapeType == 0 || isSingleCustomCircle)
                            {
                                double previewElementScale = elementScale * allPlacementFadeScales[i];
                                double radiusMm = isSingleCustomCircle ? customCircleRadiusMm * previewElementScale : 0.4 * previewElementScale;
                                double centerXmm = isSingleCustomCircle ? customCircleCenterOffsetMm.X * previewElementScale : 0.0;
                                double centerYmm = isSingleCustomCircle ? customCircleCenterOffsetMm.Y * previewElementScale : 0.0;
                                DisplayCylinderWirePreview(model, allPlacements[i].Key, allPlacements[i].Value,
                                    i + 1, activeDepth, activeOperation, radiusMm, centerXmm, centerYmm);
                            }
                            else
                                DisplayProfileWirePreview(model, allPlacements[i].Key, allPlacements[i].Value,
                                    i + 1, activeDepth, activeOperation, allPlacementFadeScales[i]);
                        }
                        else
                        {
                            // All subsequent placements display only the native
                            // analytic profile contour on the face; no extrusion,
                            // second rim, or side generators are created.
                            DisplayProfileContourPreview(model, allPlacements[i].Key, allPlacements[i].Value,
                                i + 1, activeOperation, allPlacementFadeScales[i]);
                        }
                    }
                    wireDisplayMs = phaseTimer.Elapsed.TotalMilliseconds;
                    previewTotalTimer.Stop();
                    WriteDiagnosticLog("PREVIEW TIMING: total=" + previewTotalTimer.Elapsed.TotalMilliseconds.ToString("F1", CultureInfo.InvariantCulture) +
                        " ms; clear=" + clearPreviewMs.ToString("F1", CultureInfo.InvariantCulture) +
                        " ms; autoCounts=" + autoCountMs.ToString("F1", CultureInfo.InvariantCulture) +
                        " ms; placements+boundary=" + placementMs.ToString("F1", CultureInfo.InvariantCulture) +
                        " ms; profileCreate+analyticWireDisplay=" + wireDisplayMs.ToString("F1", CultureInfo.InvariantCulture) +
                        " ms; elements=" + previewPlacementCount + "; displayedWireBodies=" + previewBodies.Count + ".");
                    WriteDiagnosticLog("Предпросмотр обновлён (Iteration 17 analytic-circle): режим=" + (autoMode ? "Авто" : "Ручное") +
                        "; контуров элементов=" + allPlacements.Count + "; временных проволочных тел=" + previewBodies.Count +
                        "; первый=полный каркас; остальные=только контур.");
                }
                catch (Exception ex)
                {
                    ClearPreview();
                    WriteDiagnosticLog("Предпросмотр: " + ex.Message);
                }
                finally
                {
                    // Одна итоговая перерисовка вместо промежуточной очистки
                    // и последующего повторного отображения геометрии.
                    try
                    {
                        ModelDoc2 redrawModel = (ModelDoc2)addin.swApp.ActiveDoc;
                        if (redrawModel != null) redrawModel.GraphicsRedraw2();
                    }
                    catch { }
                    previewUpdating = false;
                }
            }

            // Detect the common custom-sketch case consisting of one complete circle.
            // Its centre is normalized against the stored profile anchor, so it remains
            // aligned with the same origin used by Macro Feature regeneration.
            private static bool TryGetSingleCirclePreviewProfile(string encodedGeometry,
                PointF anchorMm, out PointF centerOffsetMm, out float radiusMm)
            {
                centerOffsetMm = PointF.Empty;
                radiusMm = 0.0f;
                try
                {
                    List<Sketch2DEntity> items = SketchGeometryCodec.Deserialize(encodedGeometry);
                    Sketch2DEntity circle = null;
                    for (int i = 0; i < items.Count; i++)
                    {
                        Sketch2DEntity item = items[i];
                        if (item == null || item.Construction) continue;
                        if (circle != null || item.Kind != "circle" || item.Points == null || item.Points.Count < 2)
                            return false;
                        circle = item;
                    }
                    if (circle == null) return false;
                    PointF center = circle.Points[0];
                    radiusMm = PreviewDistance(center, circle.Points[1]);
                    if (radiusMm <= 1e-5f) return false;
                    centerOffsetMm = new PointF(center.X - anchorMm.X, center.Y - anchorMm.Y);
                    return true;
                }
                catch { return false; }
            }

            // Build lightweight preview directly from the same analytic sketch curves
            // used by Macro Feature. This path handles trimmed circles/ellipses joined
            // by lines, without creating an extruded solid or displaying tessellated edges.
            private static float PreviewDistance(PointF a, PointF b)
            {
                float dx = a.X - b.X, dy = a.Y - b.Y;
                return (float)Math.Sqrt(dx * dx + dy * dy);
            }

            private void DisplayProfileContourPreview(ModelDoc2 model, double[] surfaceEval,
                bool faceInSurfaceSense, int elementNumber, int previewOperationType, double previewLocalScale)
            {
                double previewElementScale = elementScale * previewLocalScale;
                ISldWorks swApplication = addin.swApp as ISldWorks;
                if (swApplication == null) throw new Exception("Не удалось получить ISldWorks для контурного предпросмотра.");
                Modeler modeler = swApplication.IGetModeler();
                if (modeler == null) throw new Exception("IGetModeler вернул null для контурного предпросмотра.");

                double nx = surfaceEval[4] * surfaceEval[8] - surfaceEval[5] * surfaceEval[7];
                double ny = surfaceEval[5] * surfaceEval[6] - surfaceEval[3] * surfaceEval[8];
                double nz = surfaceEval[3] * surfaceEval[7] - surfaceEval[4] * surfaceEval[6];
                double[] normal = NormalizeVector(nx, ny, nz);
                nx = normal[0]; ny = normal[1]; nz = normal[2];
                if (faceInSurfaceSense) { nx = -nx; ny = -ny; nz = -nz; }
                double directionSign = previewOperationType == 1 ? -1.0 : 1.0;
                double[] axisN = { nx * directionSign, ny * directionSign, nz * directionSign };

                double ux = surfaceEval[3], uy = surfaceEval[4], uz = surfaceEval[5];
                double dot = ux * nx + uy * ny + uz * nz;
                ux -= dot * nx; uy -= dot * ny; uz -= dot * nz;
                double uLength = Math.Sqrt(ux * ux + uy * uy + uz * uz);
                if (uLength < 1e-10)
                {
                    ux = surfaceEval[6]; uy = surfaceEval[7]; uz = surfaceEval[8];
                    dot = ux * nx + uy * ny + uz * nz;
                    ux -= dot * nx; uy -= dot * ny; uz -= dot * nz;
                    uLength = Math.Sqrt(ux * ux + uy * uy + uz * uz);
                }
                if (uLength < 1e-10) throw new Exception("Не удалось определить локальную ось контурного предпросмотра.");
                double[] frameU = { ux / uLength, uy / uLength, uz / uLength };
                double[] frameV = {
                    ny * frameU[2] - nz * frameU[1],
                    nz * frameU[0] - nx * frameU[2],
                    nx * frameU[1] - ny * frameU[0]
                };
                double vLength = Math.Sqrt(frameV[0] * frameV[0] + frameV[1] * frameV[1] + frameV[2] * frameV[2]);
                if (vLength < 1e-10) throw new Exception("Не удалось определить вторую локальную ось контурного предпросмотра.");
                frameV[0] /= vLength; frameV[1] /= vLength; frameV[2] /= vLength;
                SketchProfileBuilder.RotateProfileFrame(frameU, frameV, elementRotationDeg);

                // Contours are drawn directly at the evaluated face point, not
                // at the overlap offset used by the extruded solid preview.
                double[] root = { surfaceEval[0], surfaceEval[1], surfaceEval[2] };
                PointF anchor = new PointF((float)elementAnchorXmm, (float)elementAnchorYmm);
                int color = ColorTranslator.ToWin32(Color.Yellow);
                int displayed = 0;

                if (elementShapeType == 3 && SketchProfileBuilder.CanBuildMixedUvContourPreview(sketchGeometry))
                {
                    Body2 sheet = SketchProfileBuilder.CreateMixedUvContourSheet(swApplication, modeler,
                        root, axisN, sketchGeometry, previewElementScale, elementAnchorXmm, elementAnchorYmm,
                        frameU, frameV, elementNumber);
                    if (sheet == null) throw new Exception("Не удалось создать плоский лист смешанного профиля для контурного предпросмотра.");
                    Array edges = sheet.GetEdges() as Array;
                    if (edges == null || edges.Length == 0)
                        throw new Exception("У листа смешанного профиля нет рёбер контура.");
                    for (int i = edges.GetLowerBound(0); i <= edges.GetUpperBound(0); i++)
                    {
                        object edgeObject = edges.GetValue(i);
                        if (edgeObject == null) continue;
                        dynamic edge = edgeObject;
                        Curve curve = edge.GetCurve() as Curve;
                        if (curve == null) continue;
                        DisplayAnalyticCurve(model, curve, color, elementNumber, "контур смешанного профиля");
                        displayed++;
                    }
                }
                else if (elementShapeType == 0 || elementShapeType == 2)
                {
                    double major = 0.0004 * previewElementScale;
                    double minor = elementShapeType == 0 ? major : 0.0002 * previewElementScale;
                    Curve curve = modeler.CreateEllipse(root, major, minor, frameU, frameV) as Curve;
                    if (curve == null) throw new Exception("Не удалось создать аналитический контур окружности/эллипса.");
                    DisplayAnalyticCurve(model, curve, color, elementNumber, "контур окружности/эллипса");
                    displayed++;
                }
                else if (elementShapeType == 1)
                {
                    PointF[] triangle = new PointF[3];
                    for (int i = 0; i < 3; i++)
                    {
                        double a = -Math.PI * (170.0 / 180.0) + i * Math.PI * 2.0 / 3.0;
                        triangle[i] = new PointF((float)(0.4 * previewElementScale * Math.Cos(a)),
                            (float)(0.4 * previewElementScale * Math.Sin(a)));
                    }
                    for (int i = 0; i < 3; i++)
                    {
                        double[] p0 = PreviewLocalToModel(root, frameU, frameV, triangle[i], PointF.Empty);
                        double[] p1 = PreviewLocalToModel(root, frameU, frameV, triangle[(i + 1) % 3], PointF.Empty);
                        DisplayPreviewLine(model, p0, p1, color, elementNumber);
                        displayed++;
                    }
                }
                else if (elementShapeType == 3)
                {
                    List<Curve> curves = new List<Curve>();
                    bool ok = SketchProfileBuilder.AppendAnalyticCustomCurveLoops(modeler, curves,
                        sketchGeometry, root, frameU, frameV, previewElementScale, anchor, elementNumber);
                    if (!ok) throw new Exception("Для контурного предпросмотра этого эскиза пока нет аналитического маршрута.");
                    for (int i = 0; i < curves.Count; i++)
                    {
                        if (curves[i] == null) continue;
                        DisplayAnalyticCurve(model, curves[i], color, elementNumber, "контур пользовательского эскиза");
                        displayed++;
                    }
                }

                if (displayed == 0) throw new Exception("Не удалось отобразить контур элемента №" + elementNumber + ".");
                WriteDiagnosticLog("PREVIEW CONTOUR ONLY: element=" + elementNumber.ToString(CultureInfo.InvariantCulture) +
                    "; displayedCurves=" + displayed.ToString(CultureInfo.InvariantCulture) +
                    "; fullBody=false; secondContour=false; sideEdges=false; tessellation=false.");
            }

            private void DisplayPreviewLine(ModelDoc2 model, double[] p0, double[] p1,
                int color, int elementNumber)
            {
                double[] direction = { p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2] };
                Curve curve = (addin.swApp as ISldWorks).IGetModeler().ICreateLine(ref p0[0], ref direction[0]) as Curve;
                if (curve == null) throw new Exception("Не удалось создать ребро треугольного контура элемента №" + elementNumber + ".");
                curve = curve.CreateTrimmedCurve2(p0[0], p0[1], p0[2], p1[0], p1[1], p1[2]) as Curve;
                if (curve == null) throw new Exception("Не удалось ограничить ребро треугольного контура элемента №" + elementNumber + ".");
                DisplayAnalyticCurve(model, curve, color, elementNumber, "ребро треугольного контура");
            }

            private bool DisplayAnalyticCustomWirePreview(ModelDoc2 model, double[] surfaceEval,
                bool faceInSurfaceSense, int elementNumber, double previewDepthMm, int previewOperationType)
            {
                // Keep preview geometry identical to the final solid builder.
                // Trimmed ellipse arcs are polygonized there because the
                // point-based SOLIDWORKS trim API cannot preserve their sweep.
                // Therefore route these profiles through the same solid-edge
                // preview path instead of displaying potentially complementary arcs.
                try
                {
                    List<Sketch2DEntity> previewEntities = SketchGeometryCodec.Deserialize(sketchGeometry);
                    for (int i = 0; i < previewEntities.Count; i++)
                    {
                        Sketch2DEntity item = previewEntities[i];
                        if (item != null && !item.Construction && item.Kind == "ellipseArc")
                            return false;
                    }
                }
                catch { return false; }

                ISldWorks swApplication = addin.swApp as ISldWorks;
                if (swApplication == null) return false;
                Modeler modeler = swApplication.IGetModeler();
                if (modeler == null) throw new Exception("IGetModeler вернул null для аналитического предпросмотра элемента №" + elementNumber + ".");

                double nx = surfaceEval[4] * surfaceEval[8] - surfaceEval[5] * surfaceEval[7];
                double ny = surfaceEval[5] * surfaceEval[6] - surfaceEval[3] * surfaceEval[8];
                double nz = surfaceEval[3] * surfaceEval[7] - surfaceEval[4] * surfaceEval[6];
                double[] normal = NormalizeVector(nx, ny, nz);
                nx = normal[0]; ny = normal[1]; nz = normal[2];
                if (faceInSurfaceSense) { nx = -nx; ny = -ny; nz = -nz; }
                double directionSign = previewOperationType == 1 ? -1.0 : 1.0;
                double[] extrusionAxis = { nx * directionSign, ny * directionSign, nz * directionSign };

                double ux = surfaceEval[3], uy = surfaceEval[4], uz = surfaceEval[5];
                double dot = ux * nx + uy * ny + uz * nz;
                ux -= dot * nx; uy -= dot * ny; uz -= dot * nz;
                double uLength = Math.Sqrt(ux * ux + uy * uy + uz * uz);
                if (uLength < 1e-10)
                {
                    ux = surfaceEval[6]; uy = surfaceEval[7]; uz = surfaceEval[8];
                    dot = ux * nx + uy * ny + uz * nz;
                    ux -= dot * nx; uy -= dot * ny; uz -= dot * nz;
                    uLength = Math.Sqrt(ux * ux + uy * uy + uz * uz);
                }
                if (uLength < 1e-10) throw new Exception("Не удалось определить локальную ось аналитического предпросмотра.");
                double[] frameU = { ux / uLength, uy / uLength, uz / uLength };
                double[] frameV = {
                    ny * frameU[2] - nz * frameU[1],
                    nz * frameU[0] - nx * frameU[2],
                    nx * frameU[1] - ny * frameU[0]
                };
                double vLength = Math.Sqrt(frameV[0] * frameV[0] + frameV[1] * frameV[1] + frameV[2] * frameV[2]);
                if (vLength < 1e-10) throw new Exception("Не удалось определить вторую локальную ось аналитического предпросмотра.");
                frameV[0] /= vLength; frameV[1] /= vLength; frameV[2] /= vLength;

                const double overlap = 0.00025;
                double[] baseRoot = {
                    surfaceEval[0] - extrusionAxis[0] * overlap,
                    surfaceEval[1] - extrusionAxis[1] * overlap,
                    surfaceEval[2] - extrusionAxis[2] * overlap
                };
                double[] topRoot = {
                    baseRoot[0] + extrusionAxis[0] * (previewDepthMm * 0.001 + overlap),
                    baseRoot[1] + extrusionAxis[1] * (previewDepthMm * 0.001 + overlap),
                    baseRoot[2] + extrusionAxis[2] * (previewDepthMm * 0.001 + overlap)
                };
                PointF anchor = new PointF((float)elementAnchorXmm, (float)elementAnchorYmm);
                List<Curve> lowerCurves = new List<Curve>();
                List<Curve> upperCurves = new List<Curve>();
                bool lowerOk = SketchProfileBuilder.AppendAnalyticCustomCurveLoops(modeler, lowerCurves,
                    sketchGeometry, baseRoot, frameU, frameV, 1.0, anchor, elementNumber);
                if (!lowerOk) return false;
                bool upperOk = SketchProfileBuilder.AppendAnalyticCustomCurveLoops(modeler, upperCurves,
                    sketchGeometry, topRoot, frameU, frameV, 1.0, anchor, elementNumber);
                if (!upperOk) return false;

                List<PointF> connectorPoints = GetAnalyticPreviewConnectorPoints(sketchGeometry);
                if (connectorPoints.Count == 0) return false;
                // Avoid excessive side generators on very detailed freeform profiles.
                const int maxSideGenerators = 48;
                if (connectorPoints.Count > maxSideGenerators)
                {
                    List<PointF> reduced = new List<PointF>();
                    for (int i = 0; i < maxSideGenerators; i++)
                    {
                        int index = (int)Math.Round(i * (connectorPoints.Count - 1.0) / (maxSideGenerators - 1.0));
                        PointF candidate = connectorPoints[index];
                        if (reduced.Count == 0 || PreviewDistance(reduced[reduced.Count - 1], candidate) > 0.01f)
                            reduced.Add(candidate);
                    }
                    connectorPoints = reduced;
                }

                int displayed = 0;
                int color = ColorTranslator.ToWin32(Color.Yellow);
                DisplayAnalyticCurveList(model, lowerCurves, color, ref displayed, elementNumber, "нижний контур");
                DisplayAnalyticCurveList(model, upperCurves, color, ref displayed, elementNumber, "верхний контур");
                for (int i = 0; i < connectorPoints.Count; i++)
                {
                    double[] p0 = PreviewLocalToModel(baseRoot, frameU, frameV, connectorPoints[i], anchor);
                    double[] p1 = PreviewLocalToModel(topRoot, frameU, frameV, connectorPoints[i], anchor);
                    double[] direction = { p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2] };
                    Curve line = modeler.ICreateLine(ref p0[0], ref direction[0]) as Curve;
                    if (line == null) continue;
                    line = line.CreateTrimmedCurve2(p0[0], p0[1], p0[2], p1[0], p1[1], p1[2]) as Curve;
                    if (line == null) continue;
                    DisplayAnalyticCurve(model, line, color, elementNumber, "боковая образующая");
                    displayed++;
                }
                WriteDiagnosticLog("PREVIEW ANALYTIC CUSTOM: element=" + elementNumber.ToString(CultureInfo.InvariantCulture) +
                    "; lowerCurves=" + lowerCurves.Count.ToString(CultureInfo.InvariantCulture) +
                    "; upperCurves=" + upperCurves.Count.ToString(CultureInfo.InvariantCulture) +
                    "; sideGenerators=" + connectorPoints.Count.ToString(CultureInfo.InvariantCulture) +
                    "; displayedCurves=" + displayed.ToString(CultureInfo.InvariantCulture) + ".");
                return displayed > 0;
            }

            private static List<PointF> GetAnalyticPreviewConnectorPoints(string encoded)
            {
                List<PointF> result = new List<PointF>();
                List<Sketch2DEntity> items = SketchGeometryCodec.Deserialize(encoded);
                for (int i = 0; i < items.Count; i++)
                {
                    Sketch2DEntity e = items[i];
                    if (e == null || e.Construction || e.Points == null) continue;
                    List<PointF> candidates = new List<PointF>();
                    if (e.Kind == "ellipseArc" && e.Points.Count >= 5)
                    {
                        candidates.Add(e.Points[3]); candidates.Add(e.Points[4]);
                    }
                    else if (e.Kind == "line" && e.Points.Count >= 2)
                    {
                        candidates.Add(e.Points[0]); candidates.Add(e.Points[1]);
                    }
                    else if (e.Kind == "chain" || e.Kind == "poly")
                        candidates.AddRange(e.Points);
                    for (int j = 0; j < candidates.Count; j++)
                    {
                        PointF p = candidates[j];
                        bool exists = false;
                        for (int k = 0; k < result.Count; k++)
                            if (PreviewDistance(result[k], p) <= 0.015f) { exists = true; break; }
                        if (!exists) result.Add(p);
                    }
                }
                return result;
            }

            private static double[] PreviewLocalToModel(double[] root, double[] frameU, double[] frameV,
                PointF localMm, PointF anchor)
            {
                double x = (localMm.X - anchor.X) * 0.001;
                double y = (localMm.Y - anchor.Y) * 0.001;
                return new double[] {
                    root[0] + frameU[0] * x + frameV[0] * y,
                    root[1] + frameU[1] * x + frameV[1] * y,
                    root[2] + frameU[2] * x + frameV[2] * y
                };
            }

            private void DisplayAnalyticCurveList(ModelDoc2 model, List<Curve> curves, int color,
                ref int displayed, int elementNumber, string description)
            {
                for (int i = 0; i < curves.Count; i++)
                {
                    if (curves[i] == null) continue; // null separates independent closed loops
                    DisplayAnalyticCurve(model, curves[i], color, elementNumber, description);
                    displayed++;
                }
            }

            private void DisplayAnalyticCurve(ModelDoc2 model, Curve curve, int color,
                int elementNumber, string description)
            {
                const int maxAnalyticPreviewObjects = 1200;
                if (previewBodies.Count >= maxAnalyticPreviewObjects)
                    throw new Exception("Защитная остановка аналитического предпросмотра: достигнут лимит " +
                        maxAnalyticPreviewObjects.ToString(CultureInfo.InvariantCulture) + " проволочных объектов.");
                Body2 wireBody = curve.CreateWireBody() as Body2;
                if (wireBody == null)
                    throw new Exception("Не удалось создать проволочную кривую (" + description + ") элемента №" + elementNumber + ".");
                int status = wireBody.Display3(model, color,
                    (int)swTempBodySelectOptions_e.swTempBodySelectOptionNone);
                if (status != 0)
                {
                    try { wireBody.Hide(model); } catch { }
                    throw new Exception("Display3 не смог показать кривую (" + description + ") элемента №" + elementNumber + ". Код: " + status);
                }
                previewBodies.Add(wireBody);
            }

            // Отображаем не закрашенное временное тело, а его реальные рёбра.
            // Геометрия рёбер берётся из того же объёмного профиля, который затем
            // использует Macro Feature: поэтому каркас повторяет форму эскиза,
            // включая верхний/нижний контур и боковые соединения.
            private void DisplayProfileWirePreview(ModelDoc2 model, double[] surfaceEval,
                bool faceInSurfaceSense, int elementNumber, double previewDepthMm, int previewOperationType, double previewLocalScale)
            {
                double previewElementScale = elementScale * previewLocalScale;
                ISldWorks swApplication = addin.swApp as ISldWorks;
                if (swApplication == null)
                    throw new Exception("Не удалось получить ISldWorks для каркасного предпросмотра элемента №" + elementNumber + ".");
                Modeler modeler = swApplication.IGetModeler();
                if (modeler == null)
                    throw new Exception("IGetModeler вернул null при построении каркасного предпросмотра элемента №" + elementNumber + ".");

                System.Diagnostics.Stopwatch bodyTimer = System.Diagnostics.Stopwatch.StartNew();
                Body2 profileBody = SketchProfileBuilder.CreateExtrudedToolBody(
                    swApplication, modeler, surfaceEval, faceInSurfaceSense,
                    previewDepthMm * 0.001, previewOperationType == 1,
                    elementShapeType, previewElementScale, elementRotationDeg, sketchGeometry, elementNumber,
                    elementAnchorXmm, elementAnchorYmm);
                double bodyBuildMs = bodyTimer.Elapsed.TotalMilliseconds;
                if (profileBody == null)
                    throw new Exception("Не удалось создать геометрию профиля для каркасного предпросмотра элемента №" + elementNumber + ".");

                System.Diagnostics.Stopwatch edgesTimer = System.Diagnostics.Stopwatch.StartNew();
                Array edges = profileBody.GetEdges() as Array;
                double getEdgesMs = edgesTimer.Elapsed.TotalMilliseconds;
                if (edges == null || edges.Length == 0)
                    throw new Exception("У профиля элемента №" + elementNumber + " не удалось получить рёбра для каркасного предпросмотра.");
                WriteDiagnosticLog("PREVIEW ELEMENT GEOMETRY: element=" + elementNumber.ToString(CultureInfo.InvariantCulture) +
                    "; solidBuild=" + bodyBuildMs.ToString("F1", CultureInfo.InvariantCulture) + " ms; GetEdges=" +
                    getEdgesMs.ToString("F1", CultureInfo.InvariantCulture) + " ms; solidEdges=" +
                    edges.Length.ToString(CultureInfo.InvariantCulture) + ".");
                if (edges.Length > 500)
                    throw new Exception("Защитная остановка предпросмотра: одно временное тело содержит " +
                        edges.Length.ToString(CultureInfo.InvariantCulture) + " рёбер (лимит 500). Подробности записаны в журнал.");
                if (previewBodies.Count + edges.Length > 600)
                    throw new Exception("Защитная остановка предпросмотра: общий лимит 600 временных проволочных объектов " +
                        "будет превышен. Текущий профиль слишком детализирован для прежнего способа отображения.");

                int color = ColorTranslator.ToWin32(Color.Yellow);
                int displayedEdges = 0;
                int lower = edges.GetLowerBound(0);
                int upper = edges.GetUpperBound(0);
                for (int edgeIndex = lower; edgeIndex <= upper; edgeIndex++)
                {
                    object edgeObject = edges.GetValue(edgeIndex);
                    if (edgeObject == null) continue;
                    dynamic edge = edgeObject;
                    Curve edgeCurve = edge.GetCurve() as Curve;
                    if (edgeCurve == null) continue;
                    Body2 wireBody = edgeCurve.CreateWireBody() as Body2;
                    if (wireBody == null)
                        throw new Exception("Не удалось создать проволочное ребро №" + (edgeIndex - lower + 1) +
                            " элемента №" + elementNumber + ".");
                    int status = wireBody.Display3(model, color,
                        (int)swTempBodySelectOptions_e.swTempBodySelectOptionNone);
                    if (status != 0)
                    {
                        try { wireBody.Hide(model); } catch { }
                        throw new Exception("Display3 не смог показать каркасное ребро элемента №" + elementNumber +
                            ". Код: " + status);
                    }
                    previewBodies.Add(wireBody);
                    displayedEdges++;
                }
                if (displayedEdges == 0)
                    throw new Exception("Не удалось отобразить ни одного каркасного ребра элемента №" + elementNumber + ".");
                WriteDiagnosticLog("PREVIEW ELEMENT WIRE DISPLAY: element=" + elementNumber.ToString(CultureInfo.InvariantCulture) +
                    "; displayedEdges=" + displayedEdges.ToString(CultureInfo.InvariantCulture) + ".");
            }

            // Лёгкий аналитический каркас цилиндра: две замкнутые окружности
            // (каждая представлена двумя полуокружностями) и две образующие.
            private void DisplayCylinderWirePreview(ModelDoc2 model, double[] surfaceEval,
                bool faceInSurfaceSense, int elementNumber, double previewDepthMm, int previewOperationType,
                double radiusMm, double centerOffsetXmm, double centerOffsetYmm)
            {
                double x = surfaceEval[0], y = surfaceEval[1], z = surfaceEval[2];
                double nx = surfaceEval[4] * surfaceEval[8] - surfaceEval[5] * surfaceEval[7];
                double ny = surfaceEval[5] * surfaceEval[6] - surfaceEval[3] * surfaceEval[8];
                double nz = surfaceEval[3] * surfaceEval[7] - surfaceEval[4] * surfaceEval[6];
                double[] normal = NormalizeVector(nx, ny, nz);
                nx = normal[0]; ny = normal[1]; nz = normal[2];
                if (faceInSurfaceSense) { nx = -nx; ny = -ny; nz = -nz; }

                // Строим устойчивую ортонормированную систему в плоскости торца.
                double[] helper = Math.Abs(nz) < 0.9
                    ? new double[] { 0.0, 0.0, 1.0 }
                    : new double[] { 0.0, 1.0, 0.0 };
                double[] axisU = NormalizeVector(
                    helper[1] * nz - helper[2] * ny,
                    helper[2] * nx - helper[0] * nz,
                    helper[0] * ny - helper[1] * nx);
                double[] axisV = NormalizeVector(
                    ny * axisU[2] - nz * axisU[1],
                    nz * axisU[0] - nx * axisU[2],
                    nx * axisU[1] - ny * axisU[0]);

                const double overlap = 0.00025;
                double radius = Math.Max(0.000001, radiusMm * 0.001);
                double depth = previewDepthMm * 0.001;
                // Extrude: start slightly inside the face and extend outward.
                // Cut: start slightly outside the face and extend inward.
                double directionSign = previewOperationType == 1 ? -1.0 : 1.0;
                double ax = nx * directionSign;
                double ay = ny * directionSign;
                double az = nz * directionSign;
                double centerOffsetX = centerOffsetXmm * 0.001;
                double centerOffsetY = centerOffsetYmm * 0.001;
                double[] baseCenter = {
                    x + axisU[0] * centerOffsetX + axisV[0] * centerOffsetY - ax * overlap,
                    y + axisU[1] * centerOffsetX + axisV[1] * centerOffsetY - ay * overlap,
                    z + axisU[2] * centerOffsetX + axisV[2] * centerOffsetY - az * overlap
                };
                double[] topCenter = {
                    baseCenter[0] + ax * (depth + overlap),
                    baseCenter[1] + ay * (depth + overlap),
                    baseCenter[2] + az * (depth + overlap)
                };
                double[] axis = { ax, ay, az };
                double[] startBase = {
                    baseCenter[0] + axisU[0] * radius,
                    baseCenter[1] + axisU[1] * radius,
                    baseCenter[2] + axisU[2] * radius
                };
                double[] oppositeBase = {
                    baseCenter[0] - axisU[0] * radius,
                    baseCenter[1] - axisU[1] * radius,
                    baseCenter[2] - axisU[2] * radius
                };
                double[] startTop = {
                    topCenter[0] + axisU[0] * radius,
                    topCenter[1] + axisU[1] * radius,
                    topCenter[2] + axisU[2] * radius
                };
                double[] oppositeTop = {
                    topCenter[0] - axisU[0] * radius,
                    topCenter[1] - axisU[1] * radius,
                    topCenter[2] - axisU[2] * radius
                };

                Modeler modeler = addin.swApp.IGetModeler();
                if (modeler == null) throw new Exception("IGetModeler вернул null при построении контуров предпросмотра.");

                List<Curve> curves = new List<Curve>();
                Curve curve;
                // ICreateArc/ICreateLine создают базовые кривые. Для временного
                // проволочного предпросмотра обязательно обрезаем их по конечным
                // точкам, иначе SOLIDWORKS может отобразить неограниченные линии
                // и они визуально сходятся/уходят далеко за пределы модели.
                curve = modeler.ICreateArc(ref baseCenter[0], ref axis[0], radius,
                    ref startBase[0], ref oppositeBase[0]);
                if (curve == null) throw new Exception("Не удалось создать нижнюю дугу элемента №" + elementNumber + ".");
                curve = curve.CreateTrimmedCurve2(
                    startBase[0], startBase[1], startBase[2],
                    oppositeBase[0], oppositeBase[1], oppositeBase[2]);
                if (curve == null) throw new Exception("Не удалось обрезать нижнюю дугу элемента №" + elementNumber + ".");
                curves.Add(curve);

                Curve secondBaseArc = modeler.ICreateArc(ref baseCenter[0], ref axis[0], radius,
                    ref oppositeBase[0], ref startBase[0]);
                if (secondBaseArc == null) throw new Exception("Не удалось создать вторую нижнюю дугу элемента №" + elementNumber + ".");
                secondBaseArc = secondBaseArc.CreateTrimmedCurve2(
                    oppositeBase[0], oppositeBase[1], oppositeBase[2],
                    startBase[0], startBase[1], startBase[2]);
                if (secondBaseArc == null) throw new Exception("Не удалось обрезать вторую нижнюю дугу элемента №" + elementNumber + ".");
                curves.Add(secondBaseArc);

                curve = modeler.ICreateArc(ref topCenter[0], ref axis[0], radius,
                    ref startTop[0], ref oppositeTop[0]);
                if (curve == null) throw new Exception("Не удалось создать верхнюю дугу элемента №" + elementNumber + ".");
                curve = curve.CreateTrimmedCurve2(
                    startTop[0], startTop[1], startTop[2],
                    oppositeTop[0], oppositeTop[1], oppositeTop[2]);
                if (curve == null) throw new Exception("Не удалось обрезать верхнюю дугу элемента №" + elementNumber + ".");
                curves.Add(curve);

                Curve secondTopArc = modeler.ICreateArc(ref topCenter[0], ref axis[0], radius,
                    ref oppositeTop[0], ref startTop[0]);
                if (secondTopArc == null) throw new Exception("Не удалось создать вторую верхнюю дугу элемента №" + elementNumber + ".");
                secondTopArc = secondTopArc.CreateTrimmedCurve2(
                    oppositeTop[0], oppositeTop[1], oppositeTop[2],
                    startTop[0], startTop[1], startTop[2]);
                if (secondTopArc == null) throw new Exception("Не удалось обрезать вторую верхнюю дугу элемента №" + elementNumber + ".");
                curves.Add(secondTopArc);

                // Для ICreateLine второй массив — это ВЕКТОР направления,
                // а не конечная точка. Ранее сюда передавались абсолютные
                // координаты top, из-за чего линия не проходила через top
                // и CreateTrimmedCurve2 возвращал null.
                double[] firstGeneratorDirection = {
                    startTop[0] - startBase[0],
                    startTop[1] - startBase[1],
                    startTop[2] - startBase[2]
                };
                curve = modeler.ICreateLine(ref startBase[0], ref firstGeneratorDirection[0]);
                if (curve == null) throw new Exception("Не удалось создать первую образующую элемента №" + elementNumber + ".");
                curve = curve.CreateTrimmedCurve2(
                    startBase[0], startBase[1], startBase[2],
                    startTop[0], startTop[1], startTop[2]);
                if (curve == null) throw new Exception("Не удалось обрезать первую образующую элемента №" + elementNumber + ".");
                curves.Add(curve);

                double[] secondGeneratorDirection = {
                    oppositeTop[0] - oppositeBase[0],
                    oppositeTop[1] - oppositeBase[1],
                    oppositeTop[2] - oppositeBase[2]
                };
                Curve secondGenerator = modeler.ICreateLine(ref oppositeBase[0], ref secondGeneratorDirection[0]);
                if (secondGenerator == null) throw new Exception("Не удалось создать вторую образующую элемента №" + elementNumber + ".");
                secondGenerator = secondGenerator.CreateTrimmedCurve2(
                    oppositeBase[0], oppositeBase[1], oppositeBase[2],
                    oppositeTop[0], oppositeTop[1], oppositeTop[2]);
                if (secondGenerator == null) throw new Exception("Не удалось обрезать вторую образующую элемента №" + elementNumber + ".");
                curves.Add(secondGenerator);

                int color = ColorTranslator.ToWin32(Color.Yellow);
                foreach (Curve previewCurve in curves)
                {
                    Body2 wireBody = previewCurve.CreateWireBody() as Body2;
                    if (wireBody == null)
                        throw new Exception("Не удалось создать проволочное тело предпросмотра элемента №" + elementNumber + ".");
                    int status = wireBody.Display3(model, color,
                        (int)swTempBodySelectOptions_e.swTempBodySelectOptionNone);
                    if (status != 0)
                    {
                        try { wireBody.Hide(model); } catch { }
                        throw new Exception("Display3 не смог показать контур элемента №" + elementNumber +
                            ". Код: " + status);
                    }
                    previewBodies.Add(wireBody);
                }
                WriteDiagnosticLog("PREVIEW ANALYTIC CIRCLE: element=" + elementNumber.ToString(CultureInfo.InvariantCulture) +
                    "; radius=" + radiusMm.ToString("F3", CultureInfo.InvariantCulture) +
                    " мм; centerOffset=(" + centerOffsetXmm.ToString("F3", CultureInfo.InvariantCulture) + "," +
                    centerOffsetYmm.ToString("F3", CultureInfo.InvariantCulture) + ") мм; curves=6 (2 rims + 2 generators). ");
            }

            private Body2 CreateCylinderBody(double[] surfaceEval, bool faceInSurfaceSense, int elementNumber)
            {
                double x = surfaceEval[0], y = surfaceEval[1], z = surfaceEval[2];
                double nx = surfaceEval[4] * surfaceEval[8] - surfaceEval[5] * surfaceEval[7];
                double ny = surfaceEval[5] * surfaceEval[6] - surfaceEval[3] * surfaceEval[8];
                double nz = surfaceEval[3] * surfaceEval[7] - surfaceEval[4] * surfaceEval[6];
                double normalLength = Math.Sqrt(nx * nx + ny * ny + nz * nz);
                if (normalLength < 1e-12)
                    throw new Exception("Не удалось вычислить нормаль элемента №" + elementNumber + ".");

                nx /= normalLength; ny /= normalLength; nz /= normalLength;
                if (faceInSurfaceSense) { nx = -nx; ny = -ny; nz = -nz; }

                const double overlap = 0.00025;
                const double radius = 0.0004;
                double depth = featureDepth * 0.001;
                double[] cylinderData = {
                    x - nx * overlap, y - ny * overlap, z - nz * overlap,
                    nx, ny, nz, radius, depth + overlap
                };

                dynamic modeler = addin.swApp.GetModeler();
                if (modeler == null) throw new Exception("GetModeler вернул null.");
                Body2 body = modeler.CreateBodyFromCyl(cylinderData) as Body2;
                if (body == null)
                    throw new Exception("CreateBodyFromCyl вернул null для элемента №" + elementNumber + ".");
                return body;
            }

            private IFeature CreateAndCombineAll(ModelDoc2 model, PartDoc part, bool faceInSurfaceSense,
                List<double[]> placements)
            {
                // Сначала импортируем все инструментальные тела, не перестраивая деталь после каждого элемента.
                for (int i = 0; i < placements.Count; i++)
                {
                    Body2 toolBody = CreateCylinderBody(placements[i], faceInSurfaceSense, i + 1);
                    IFeature importedFeature = (IFeature)part.CreateFeatureFromBody3(toolBody, false, 0);
                    if (importedFeature == null)
                        throw new Exception("CreateFeatureFromBody3 вернул null для элемента №" + (i + 1) + ".");
                }

                object[] bodies = part.GetBodies2((int)swBodyType_e.swSolidBody, false) as object[];
                int expectedBodies = placements.Count + 1; // исходное тело + все цилиндры
                if (bodies == null || bodies.Length != expectedBodies)
                    throw new Exception("Перед общим Combine ожидалось " + expectedBodies +
                        " твёрдых тел, найдено: " + (bodies == null ? "null" : bodies.Length.ToString()) + ".");

                model.ClearSelection2(true);
                ModelDocExtension extension = (ModelDocExtension)model.Extension;
                if (extension == null) throw new Exception("ModelDocExtension вернул null.");

                for (int i = 0; i < bodies.Length; i++)
                {
                    Body2 body = bodies[i] as Body2;
                    if (body == null) throw new Exception("Элемент массива тел не является Body2.");
                    string bodyName = body.Name;
                    if (string.IsNullOrEmpty(bodyName)) throw new Exception("У тела пустое имя.");

                    bool selected = extension.SelectByID2(bodyName, "SOLIDBODY",
                        0.0, 0.0, 0.0, i > 0, 2, null,
                        (int)swSelectOption_e.swSelectOptionDefault);
                    if (!selected)
                        throw new Exception("Не удалось выбрать тело '" + bodyName + "' для общего Combine.");
                }

                SelectionMgr selectionManager = (SelectionMgr)model.SelectionManager;
                int selectedCount = selectionManager.GetSelectedObjectCount2(2);
                if (selectedCount != expectedBodies)
                    throw new Exception("Для общего Combine выбрано тел: " + selectedCount +
                        ", ожидалось " + expectedBodies + ".");

                FeatureManager featureManager = (FeatureManager)model.FeatureManager;
                IFeature combineFeature = (IFeature)featureManager.InsertCombineFeature(
                    (int)swBodyOperationType_e.SWBODYADD, null, null);
                if (combineFeature == null)
                    throw new Exception("InsertCombineFeature вернул null для общего массива.");

                WriteDiagnosticLog("Все " + placements.Count + " инструментальных тел объединены одной операцией: " + combineFeature.Name);
                return combineFeature;
            }

            private string ModifyExistingPattern()
            {
                if (!editMode || editFeature == null || editMacroData == null || editModel == null)
                    throw new Exception("Контекст редактирования Macro Feature потерян.");

                ValidateElementProfileParameters();
                List<IFace2> faces = GetSelectedFaces();
                if (faces.Count == 0)
                    throw new Exception("Для массива должна быть выбрана хотя бы одна грань.");

                Body2 sourceBody = faces[0].GetBody() as Body2;
                if (sourceBody == null)
                    throw new Exception("Не удалось определить исходное тело выбранных граней.");
                for (int i = 1; i < faces.Count; i++)
                {
                    Body2 candidateBody = faces[i].GetBody() as Body2;
                    if (!MyPatternMapperAddin.AreSameBodies(addin.swApp, candidateBody, sourceBody, "EDIT PROPERTY MANAGER"))
                        throw new Exception("Все выбранные грани должны принадлежать одному и тому же исходному твёрдому телу. " +
                            "SOLIDWORKS не подтвердил идентичность тела для одной из выбранных граней.");
                }

                double savedCountX = countX;
                double savedCountY = countY;
                double savedSpacingX = autoMode ? autoSpacingX : spacingX;
                double savedSpacingY = autoMode ? autoSpacingY : spacingY;
                double savedOffsetX = autoMode ? autoOffsetX : manualOffsetX;
                double savedOffsetY = autoMode ? autoOffsetY : manualOffsetY;
                double savedMargin = autoMode ? autoEdgeMargin : edgeMargin;
                double savedDepth = autoMode ? autoFeatureDepth : featureDepth;
                int savedOperation = autoMode ? autoOperationType : operationType;

                if (autoMode)
                {
                    if (patternType == 1) savedCountX = autoTwist;
                    SurfacePatternMacroFeature.CalculateAutoCounts(
                        faces[0], patternType, savedSpacingX, savedSpacingY,
                        out savedCountX, out savedCountY);
                    if (patternType == 1) savedCountX = autoTwist;
                }

                if (savedDepth < 0.1 || savedSpacingX <= 0.0 || savedSpacingY <= 0.0)
                    throw new Exception("Глубина должна быть не менее 0,1 мм, а шаги — больше нуля.");
                if (savedOperation != 0 && savedOperation != 1)
                    throw new Exception("Неизвестный тип операции. Допустимы выдавливание и вытянутый вырез.");

                object[] selectionObjects = new object[faces.Count];
                int[] selectionMarks = new int[faces.Count];
                SolidWorks.Interop.sldworks.View[] drawingViews = new SolidWorks.Interop.sldworks.View[faces.Count];
                for (int i = 0; i < faces.Count; i++)
                {
                    selectionObjects[i] = faces[i];
                    selectionMarks[i] = PatternSelectionMark;
                    drawingViews[i] = null;
                }

                string parentFacePersistRefs = MyPatternMapperAddin.EncodeFacePersistentReferences(editModel, faces);
                string[] parameterNames = new string[]
                {
                    "PatternType", "CountX", "CountY", "SpacingXmm", "SpacingYmm",
                    "OffsetXmm", "OffsetYmm", "EdgeMarginMm", "FeatureDepthMm",
                    "OperationType", "TestRadiusMm", "AutoMode",
                    "ElementShapeType", "ElementScale", "ElementRotationDeg", "SketchGeometry", "SketchDocumentData", "AnchorPointXmm", "AnchorPointYmm",
                    "ParentFacePersistRefs", "FadeEnabled", "FadeEdgeScale"
                };
                int[] parameterTypes = new int[]
                {
                    (int)swMacroFeatureParamType_e.swMacroFeatureParamTypeInteger,
                    (int)swMacroFeatureParamType_e.swMacroFeatureParamTypeDouble,
                    (int)swMacroFeatureParamType_e.swMacroFeatureParamTypeDouble,
                    (int)swMacroFeatureParamType_e.swMacroFeatureParamTypeDouble,
                    (int)swMacroFeatureParamType_e.swMacroFeatureParamTypeDouble,
                    (int)swMacroFeatureParamType_e.swMacroFeatureParamTypeDouble,
                    (int)swMacroFeatureParamType_e.swMacroFeatureParamTypeDouble,
                    (int)swMacroFeatureParamType_e.swMacroFeatureParamTypeDouble,
                    (int)swMacroFeatureParamType_e.swMacroFeatureParamTypeDouble,
                    (int)swMacroFeatureParamType_e.swMacroFeatureParamTypeInteger,
                    (int)swMacroFeatureParamType_e.swMacroFeatureParamTypeDouble,
                    (int)swMacroFeatureParamType_e.swMacroFeatureParamTypeInteger,
                    (int)swMacroFeatureParamType_e.swMacroFeatureParamTypeInteger,
                    (int)swMacroFeatureParamType_e.swMacroFeatureParamTypeDouble,
                    (int)swMacroFeatureParamType_e.swMacroFeatureParamTypeDouble,
                    (int)swMacroFeatureParamType_e.swMacroFeatureParamTypeString,
                    (int)swMacroFeatureParamType_e.swMacroFeatureParamTypeString,
                    (int)swMacroFeatureParamType_e.swMacroFeatureParamTypeDouble,
                    (int)swMacroFeatureParamType_e.swMacroFeatureParamTypeDouble,
                    (int)swMacroFeatureParamType_e.swMacroFeatureParamTypeString,
                    (int)swMacroFeatureParamType_e.swMacroFeatureParamTypeInteger,
                    (int)swMacroFeatureParamType_e.swMacroFeatureParamTypeDouble
                };
                string[] parameterValues = new string[]
                {
                    patternType.ToString(CultureInfo.InvariantCulture),
                    savedCountX.ToString("R", CultureInfo.InvariantCulture),
                    savedCountY.ToString("R", CultureInfo.InvariantCulture),
                    savedSpacingX.ToString("R", CultureInfo.InvariantCulture),
                    savedSpacingY.ToString("R", CultureInfo.InvariantCulture),
                    savedOffsetX.ToString("R", CultureInfo.InvariantCulture),
                    savedOffsetY.ToString("R", CultureInfo.InvariantCulture),
                    savedMargin.ToString("R", CultureInfo.InvariantCulture),
                    savedDepth.ToString("R", CultureInfo.InvariantCulture),
                    savedOperation.ToString(CultureInfo.InvariantCulture),
                    "0.4",
                    (autoMode ? 1 : 0).ToString(CultureInfo.InvariantCulture),
                    elementShapeType.ToString(CultureInfo.InvariantCulture),
                    elementScale.ToString("R", CultureInfo.InvariantCulture),
                    elementRotationDeg.ToString("R", CultureInfo.InvariantCulture),
                    sketchGeometry ?? String.Empty,
                    sketchDocumentData ?? String.Empty,
                    elementAnchorXmm.ToString("R", CultureInfo.InvariantCulture),
                    elementAnchorYmm.ToString("R", CultureInfo.InvariantCulture),
                    parentFacePersistRefs,
                    (fadeEnabled ? 1 : 0).ToString(CultureInfo.InvariantCulture),
                    fadeEdgeScale.ToString("R", CultureInfo.InvariantCulture)
                };

                // MacroFeatureData.AccessSelections was called before the UI was shown.
                // SetSelections2 replaces only the parent-face references; ModifyDefinition
                // commits the parameter and selection changes and triggers Regenerate.
                editMacroData.SetSelections2(selectionObjects, selectionMarks, drawingViews);
                editMacroData.SetParameters(parameterNames, parameterTypes, parameterValues);

                bool modified = editFeature.ModifyDefinition(editMacroData, editModel, null);
                if (!modified)
                    throw new Exception("IFeature.ModifyDefinition вернул false. Изменения Macro Feature не применены.");

                editCommitted = true;
                editModel.ClearSelection2(true);
                editModel.GraphicsRedraw2();

                WriteDiagnosticLog("MACRO EDIT: профиль сохранён; shapeType=" + elementShapeType +
                    "; scale=" + elementScale.ToString("F4", CultureInfo.InvariantCulture) +
                    "; rotationDeg=" + elementRotationDeg.ToString("F1", CultureInfo.InvariantCulture) +
                    "; sketchEntities=" + SketchGeometryCodec.CountEntities(sketchGeometry) + ".");
                WriteDiagnosticLog("MACRO EDIT: ModifyDefinition выполнен успешно; type=" + patternType +
                    "; selectedFaces=" + faces.Count + "; autoMode=" + autoMode +
                    "; countX=" + savedCountX.ToString("F2", CultureInfo.InvariantCulture) +
                    "; countY=" + savedCountY.ToString("F2", CultureInfo.InvariantCulture) + ".");
                return "Операция «" + editFeature.Name + "» обновлена. Параметры и профиль «" +
                    SketchProfileBuilder.GetShapeCaption(elementShapeType) + "» сохранены, Macro Feature перестроена.";
            }

            private string CreatePattern(ModelDoc2 model, List<IFace2> faces)
            {
                ValidateElementProfileParameters();
                WriteDiagnosticLog("----- Создание Macro Feature массива -----");
                WriteDiagnosticLog("Документ: " + model.GetTitle());
                WriteDiagnosticLog("Профиль элемента для 3D-построения: shape=" +
                    SketchProfileBuilder.GetShapeCaption(elementShapeType) +
                    "; scale=" + elementScale.ToString("F4", CultureInfo.InvariantCulture) +
                    "; rotationDeg=" + elementRotationDeg.ToString("F1", CultureInfo.InvariantCulture) +
                    "; sketchEntities=" + SketchGeometryCodec.CountEntities(sketchGeometry) + ".");
                if (faces == null || faces.Count == 0)
                    throw new Exception("Сначала выберите хотя бы одну грань.");
                IFace2 primaryFace = faces[0];

                double savedCountX = countX;
                double savedCountY = countY;
                double savedSpacingX = autoMode ? autoSpacingX : spacingX;
                double savedSpacingY = autoMode ? autoSpacingY : spacingY;
                double savedMargin = autoMode ? autoEdgeMargin : edgeMargin;
                double savedOffsetX = autoMode ? autoOffsetX : manualOffsetX;
                double savedOffsetY = autoMode ? autoOffsetY : manualOffsetY;
                double savedDepth = autoMode ? autoFeatureDepth : featureDepth;
                int savedOperation = autoMode ? autoOperationType : operationType;
                if (savedOperation != 0 && savedOperation != 1)
                    throw new Exception("Неизвестный тип операции. Допустимы выдавливание и вытянутый вырез.");
                if (autoMode)
                {
                    if (patternType == 1) savedCountX = autoTwist;
                    SurfacePatternMacroFeature.CalculateAutoCounts(primaryFace, patternType,
                        savedSpacingX, savedSpacingY, out savedCountX, out savedCountY);
                    if (patternType == 1) savedCountX = autoTwist;
                }
                if (savedDepth < 0.1)
                    throw new Exception("Минимальная глубина операции — 0,1 мм.");

                PartDoc part = (PartDoc)model;

                // В многотельной детали нельзя требовать ровно одно тело:
                // выбранная грань однозначно указывает, какое тело должна
                // изменять Macro Feature. Получаем именно тело-владелец грани.
                object faceBodyObject = primaryFace.GetBody();
                Body2 inputBodyCheck = faceBodyObject as Body2;
                if (inputBodyCheck == null)
                    throw new Exception("Не удалось получить Body2, которому принадлежит выбранная грань. Тип GetBody(): " +
                        (faceBodyObject == null ? "null" : faceBodyObject.GetType().FullName) + ".");

                // InsertMacroFeature3 требует типизированный SAFEARRAY Body2[].
                Body2[] initialEditBodies = new Body2[] { inputBodyCheck };

                // Одна Macro Feature пока изменяет одно твёрдое тело.
                // Несколько граней этого тела разрешены; грани других тел отклоняем явно.
                for (int faceIndex = 0; faceIndex < faces.Count; faceIndex++)
                {
                    Body2 faceBody = faces[faceIndex].GetBody() as Body2;
                    if (!AreSameBodies(addin.swApp, faceBody, inputBodyCheck, "CREATE MACRO FEATURE"))
                        throw new Exception("Все выбранные грани должны принадлежать одному и тому же исходному твёрдому телу. " +
                            "SOLIDWORKS не подтвердил идентичность тела для одной из выбранных граней.");
                }

                object allBodiesObject = part.GetBodies2((int)swBodyType_e.swSolidBody, false);
                Array allBodiesArray = allBodiesObject as Array;
                int totalSolidBodies = allBodiesArray == null ? 0 : allBodiesArray.Length;

                WriteDiagnosticLog("Вход Macro Feature: всего твёрдых тел в детали=" +
                    totalSolidBodies + "; исходное тело определено по выбранной грани через IFace2.GetBody(); " +
                    "типизированный массив=" + initialEditBodies.GetType().FullName +
                    ", количество=" + initialEditBodies.Length +
                    ", Body2.Name='" + inputBodyCheck.Name + "'.");

                // InsertMacroFeature3 сохраняет текущие выделения как ссылки-родители.
                // Поэтому здесь нельзя очищать выделение выбранной грани.
                SelectionMgr selectionManager = (SelectionMgr)model.SelectionManager;
                int selectedFaces = 0;
                int selectedCount = selectionManager.GetSelectedObjectCount2(PatternSelectionMark);
                for (int i = 1; i <= selectedCount; i++)
                {
                    if (selectionManager.GetSelectedObjectType3(i, PatternSelectionMark) ==
                        (int)swSelectType_e.swSelFACES)
                        selectedFaces++;
                }
                if (selectedFaces != faces.Count)
                    throw new Exception("Число выбранных граней изменилось перед созданием Macro Feature. " +
                        "В списке указано " + faces.Count + ", фактически выделено " + selectedFaces + ".");

                // Важно: передаём типизированные SAFEARRAY, а не SAFEARRAY(VARIANT).
                // InsertMacroFeature3 ожидает массивы BSTR / I4 / BSTR соответственно.
                string parentFacePersistRefs = MyPatternMapperAddin.EncodeFacePersistentReferences(model, faces);
                string[] parameterNames = new string[]
                {
                    "PatternType", "CountX", "CountY", "SpacingXmm", "SpacingYmm",
                    "OffsetXmm", "OffsetYmm", "EdgeMarginMm", "FeatureDepthMm",
                    "OperationType", "TestRadiusMm", "AutoMode",
                    "ElementShapeType", "ElementScale", "ElementRotationDeg", "SketchGeometry", "SketchDocumentData", "AnchorPointXmm", "AnchorPointYmm",
                    "ParentFacePersistRefs", "FadeEnabled", "FadeEdgeScale"
                };
                int[] parameterTypes = new int[]
                {
                    (int)swMacroFeatureParamType_e.swMacroFeatureParamTypeInteger,
                    (int)swMacroFeatureParamType_e.swMacroFeatureParamTypeDouble,
                    (int)swMacroFeatureParamType_e.swMacroFeatureParamTypeDouble,
                    (int)swMacroFeatureParamType_e.swMacroFeatureParamTypeDouble,
                    (int)swMacroFeatureParamType_e.swMacroFeatureParamTypeDouble,
                    (int)swMacroFeatureParamType_e.swMacroFeatureParamTypeDouble,
                    (int)swMacroFeatureParamType_e.swMacroFeatureParamTypeDouble,
                    (int)swMacroFeatureParamType_e.swMacroFeatureParamTypeDouble,
                    (int)swMacroFeatureParamType_e.swMacroFeatureParamTypeDouble,
                    (int)swMacroFeatureParamType_e.swMacroFeatureParamTypeInteger,
                    (int)swMacroFeatureParamType_e.swMacroFeatureParamTypeDouble,
                    (int)swMacroFeatureParamType_e.swMacroFeatureParamTypeInteger,
                    (int)swMacroFeatureParamType_e.swMacroFeatureParamTypeInteger,
                    (int)swMacroFeatureParamType_e.swMacroFeatureParamTypeDouble,
                    (int)swMacroFeatureParamType_e.swMacroFeatureParamTypeDouble,
                    (int)swMacroFeatureParamType_e.swMacroFeatureParamTypeString,
                    (int)swMacroFeatureParamType_e.swMacroFeatureParamTypeString,
                    (int)swMacroFeatureParamType_e.swMacroFeatureParamTypeDouble,
                    (int)swMacroFeatureParamType_e.swMacroFeatureParamTypeDouble,
                    (int)swMacroFeatureParamType_e.swMacroFeatureParamTypeString,
                    (int)swMacroFeatureParamType_e.swMacroFeatureParamTypeInteger,
                    (int)swMacroFeatureParamType_e.swMacroFeatureParamTypeDouble
                };
                string[] parameterValues = new string[]
                {
                    patternType.ToString(CultureInfo.InvariantCulture),
                    savedCountX.ToString("R", CultureInfo.InvariantCulture),
                    savedCountY.ToString("R", CultureInfo.InvariantCulture),
                    savedSpacingX.ToString("R", CultureInfo.InvariantCulture),
                    savedSpacingY.ToString("R", CultureInfo.InvariantCulture),
                    savedOffsetX.ToString("R", CultureInfo.InvariantCulture),
                    savedOffsetY.ToString("R", CultureInfo.InvariantCulture),
                    savedMargin.ToString("R", CultureInfo.InvariantCulture),
                    savedDepth.ToString("R", CultureInfo.InvariantCulture),
                    savedOperation.ToString(CultureInfo.InvariantCulture),
                    "0.4",
                    (autoMode ? 1 : 0).ToString(CultureInfo.InvariantCulture),
                    elementShapeType.ToString(CultureInfo.InvariantCulture),
                    elementScale.ToString("R", CultureInfo.InvariantCulture),
                    elementRotationDeg.ToString("R", CultureInfo.InvariantCulture),
                    sketchGeometry ?? String.Empty,
                    sketchDocumentData ?? String.Empty,
                    elementAnchorXmm.ToString("R", CultureInfo.InvariantCulture),
                    elementAnchorYmm.ToString("R", CultureInfo.InvariantCulture),
                    parentFacePersistRefs,
                    (fadeEnabled ? 1 : 0).ToString(CultureInfo.InvariantCulture),
                    fadeEdgeScale.ToString("R", CultureInfo.InvariantCulture)
                };

                string comStatus = MyPatternMapperAddin.DiagnoseMacroFeatureComClass();
                WriteDiagnosticLog("Проверка COM Macro Feature: " + comStatus);

                WriteDiagnosticLog("InsertMacroFeature3: selections=" + selectedCount +
                    ", selectedFaces=" + selectedFaces +
                    ", selectedFaceCount=" + faces.Count +
                    ", sourceBodies=" + initialEditBodies.Length +
                    ", editBodiesArrayType=" + initialEditBodies.GetType().FullName +
                    ", parameterNames=" + parameterNames.Length +
                    ", parameterTypes=" + parameterTypes.Length +
                    ", parameterValues=" + parameterValues.Length +
                    ", ProgID=" + MyPatternMapperAddin.MacroFeatureProgId + ".");

                FeatureManager featureManager = (FeatureManager)model.FeatureManager;
                Feature macroFeature = featureManager.InsertMacroFeature3(
                    "Массив по поверхности",
                    MyPatternMapperAddin.MacroFeatureProgId,
                    null,
                    parameterNames,
                    parameterTypes,
                    parameterValues,
                    null,
                    null,
                    initialEditBodies,
                    null,
                    (int)swMacroFeatureOptions_e.swMacroFeatureByDefault);

                WriteDiagnosticLog("InsertMacroFeature3: результат вызова=" +
                    (macroFeature == null ? "null" : "Feature: " + macroFeature.Name) + ".");

                if (macroFeature == null)
                {
                    WriteDiagnosticLog("InsertMacroFeature3 вернул null после вызова Macro Feature Regenerate. " +
                        "Это сообщение само по себе не доказывает ошибку SAFEARRAY или EditBodies. " +
                        "Смотрите первую запись 'Macro Feature Regenerate ERROR' выше в журнале: " +
                        "она содержит исходную причину отказа построения.");
                    throw new Exception("SOLIDWORKS не создал Macro Feature. Проверьте журнал: " +
                        "первая запись 'Macro Feature Regenerate ERROR' содержит исходную причину. " +
                        "Сообщение не означает автоматически, что проблема в EditBodies.");
                }

                model.ClearSelection2(true);
                model.GraphicsRedraw2();
                WriteDiagnosticLog("Создана Macro Feature: " + macroFeature.Name +
                    ". Профиль «" + SketchProfileBuilder.GetShapeCaption(elementShapeType) +
                    "» использован для построения инструментальных тел; параметры раскладки и эскиза сохранены в операции.");

                return "Создана операция «" + macroFeature.Name +
                    "». Элементы массива размещены на выбранной поверхности и объединены в одно результирующее тело. " +
                    "Параметры раскладки, выбранный профиль и эскиз сохранены в Macro Feature. " +
                    "3D-элементы построены по выбранному профилю.";
            }

            void IPropertyManagerPage2Handler9.OnComboboxSelectionChanged(int Id, int Item)
            {
                if (Id == PatternTypeID)
                {
                    int previousPatternType = patternType;
                    patternType = Item;
                    if (patternType == 2 && previousPatternType != 2)
                    {
                        // По умолчанию задаём равностороннюю треугольную решётку.
                        // Шаг между рядами можно затем изменить вручную.
                        autoSpacingY = autoSpacingX * Math.Sqrt(3.0) * 0.5;
                        spacingY = spacingX * Math.Sqrt(3.0) * 0.5;
                        if (autoSpacingYBox != null) autoSpacingYBox.Value = autoSpacingY;
                        if (manualSpacingYBox != null) manualSpacingYBox.Value = spacingY;
                    }
                    UpdateParameterLabels();
                }
                if (Id == ElementShapeID)
                {
                    elementShapeType = Item;
                    UpdateSketchControls();
                }
                if (Id == AutoOperationTypeID) autoOperationType = Item;
                if (Id == ManualOperationTypeID) operationType = Item;
                UpdatePreview();
            }

            private static bool NumberBoxValueChanged(double oldValue, double newValue)
            {
                return double.IsNaN(oldValue) || double.IsNaN(newValue) ||
                    Math.Abs(oldValue - newValue) > 1e-9;
            }

            void IPropertyManagerPage2Handler9.OnNumberboxChanged(int Id, double Value)
            {
                bool changed = false;

                if (Id == CountXID && NumberBoxValueChanged(countX, Value)) { countX = Value; changed = true; }
                if (Id == CountYID && NumberBoxValueChanged(countY, Value)) { countY = Value; changed = true; }
                if (Id == ManualSpacingXID && NumberBoxValueChanged(spacingX, Value)) { spacingX = Value; changed = true; }
                if (Id == ManualSpacingYID && NumberBoxValueChanged(spacingY, Value)) { spacingY = Value; changed = true; }
                if (Id == ManualOffsetXID && NumberBoxValueChanged(manualOffsetX, Value)) { manualOffsetX = Value; changed = true; }
                if (Id == ManualOffsetYID && NumberBoxValueChanged(manualOffsetY, Value)) { manualOffsetY = Value; changed = true; }
                if (Id == ManualMarginID && NumberBoxValueChanged(edgeMargin, Value)) { edgeMargin = Value; changed = true; }
                if (Id == ManualDepthID && NumberBoxValueChanged(featureDepth, Value)) { featureDepth = Value; changed = true; }
                if (Id == AutoSpacingXID && NumberBoxValueChanged(autoSpacingX, Value)) { autoSpacingX = Value; changed = true; }
                if (Id == AutoSpacingYID && NumberBoxValueChanged(autoSpacingY, Value)) { autoSpacingY = Value; changed = true; }
                if (Id == AutoOffsetXID && NumberBoxValueChanged(autoOffsetX, Value)) { autoOffsetX = Value; changed = true; }
                if (Id == AutoOffsetYID && NumberBoxValueChanged(autoOffsetY, Value)) { autoOffsetY = Value; changed = true; }
                if (Id == AutoTwistID && NumberBoxValueChanged(autoTwist, Value)) { autoTwist = Value; changed = true; }
                if (Id == AutoMarginID && NumberBoxValueChanged(autoEdgeMargin, Value)) { autoEdgeMargin = Value; changed = true; }
                if (Id == AutoDepthID && NumberBoxValueChanged(autoFeatureDepth, Value)) { autoFeatureDepth = Value; changed = true; }
                if (Id == ElementScaleBoxID && NumberBoxValueChanged(elementScale, Value))
                {
                    elementScale = Math.Max(0.0001, Value);
                    changed = true;
                }
                if (Id == ElementRotationBoxID && NumberBoxValueChanged(elementRotationDeg, Value))
                {
                    elementRotationDeg = Math.Max(-179.0, Math.Min(179.0, Value));
                    changed = true;
                }
                if (Id == FadeFactorID && NumberBoxValueChanged(fadeEdgeScale, Value))
                {
                    fadeEdgeScale = Math.Max(0.1, Math.Min(1.0, Value));
                    changed = true;
                }

                // SOLIDWORKS может повторно прислать то же значение в событии
                // TrackingCompleted. В этом случае повторная перестройка не нужна.
                if (changed) UpdatePreview();
            }

            void IPropertyManagerPage2Handler9.OnNumberBoxTrackingCompleted(int Id, double Value)
            {
                ((IPropertyManagerPage2Handler9)this).OnNumberboxChanged(Id, Value);
            }

            bool IPropertyManagerPage2Handler9.OnSubmitSelection(int Id, object Selection, int SelType, ref string ItemText)
            {
                return Id == SelectionID;
            }

            void IPropertyManagerPage2Handler9.OnSelectionboxListChanged(int Id, int Count)
            {
                if (Id == SelectionID) UpdatePreview();
            }

            void IPropertyManagerPage2Handler9.OnClose(int Reason)
            {
                try
                {
                    ClearPreview();
                    try
                    {
                        ModelDoc2 redrawModel = (ModelDoc2)addin.swApp.ActiveDoc;
                        if (redrawModel != null) redrawModel.GraphicsRedraw2();
                    }
                    catch { }
                    if (Reason == (int)swPropertyManagerPageCloseReasons_e.swPropertyManagerPageClose_Okay)
                    {
                        string result;
                        if (editMode)
                        {
                            result = ModifyExistingPattern();
                            WriteDiagnosticLog("РЕЗУЛЬТАТ РЕДАКТИРОВАНИЯ: " + result);
                        }
                        else
                        {
                            List<IFace2> faces = GetSelectedFaces();
                            if (faces.Count == 0) throw new Exception("Сначала выберите хотя бы одну грань.");
                            result = CreatePattern((ModelDoc2)addin.swApp.ActiveDoc, faces);
                            WriteDiagnosticLog("РЕЗУЛЬТАТ: " + result);
                        }
                        // Успешное построение фиксируется в диагностическом журнале;
                        // информационное окно не показываем, чтобы не прерывать работу.
                    }
                }
                catch (Exception ex)
                {
                    WriteDiagnosticLog("ОШИБКА: " + ex);
                    MessageBox.Show("Ошибка Pattern Mapper:\n\n" + ex +
                        "\n\nЕсли часть элементов уже создана, проверьте дерево модели и отмените операцию при необходимости.",
                        "MyPatternMapper", MessageBoxButtons.OK, MessageBoxIcon.Error);
                }
            }

            void IPropertyManagerPage2Handler9.AfterActivation()
            {
                if (editMode) UpdatePreview();
            }
            void IPropertyManagerPage2Handler9.AfterClose()
            {
                if (editMode && !editCommitted && editMacroData != null)
                {
                    try
                    {
                        editMacroData.ReleaseSelectionAccess();
                        WriteDiagnosticLog("MACRO EDIT: изменения отменены; AccessSelections освобождён.");
                    }
                    catch (Exception releaseError)
                    {
                        WriteDiagnosticLog("MACRO EDIT: ошибка ReleaseSelectionAccess: " + releaseError.Message);
                    }
                }
                page = null; selectionGroup = null; typeGroup = null; sketchGroup = null; autoGroup = null; manualGroup = null;
                selectionBox = null; patternTypeBox = null; elementShapeBox = null;
                elementScaleBox = null; elementScaleLabel = null; elementRotationBox = null; elementRotationLabel = null; drawSketchButton = null;
                fadeEnabledCheck = null; fadeFactorBox = null;
                autoOperationTypeBox = null; manualOperationTypeBox = null;
                countXBox = null; countYBox = null;
                autoSpacingXBox = null; autoSpacingYBox = null; autoOffsetXBox = null; autoOffsetYBox = null;
                autoTwistBox = null; autoMarginBox = null; autoDepthBox = null;
                manualSpacingXBox = null; manualSpacingYBox = null; manualOffsetXBox = null; manualOffsetYBox = null;
                manualMarginBox = null; manualDepthBox = null;
                countXLabel = null; countYLabel = null; spacingXLabel = null; spacingYLabel = null; marginLabel = null; depthLabel = null;
                autoSpacingXLabel = null; autoSpacingYLabel = null; autoTwistLabel = null; autoMarginLabel = null;
            }
            int IPropertyManagerPage2Handler9.OnActiveXControlCreated(int Id, bool Status) { return 0; }
            void IPropertyManagerPage2Handler9.OnButtonPress(int Id)
            {
                if (Id == DrawSketchID)
                {
                    try { OpenSketchEditor(); }
                    catch (Exception ex)
                    {
                        WriteDiagnosticLog("SKETCH EDITOR ERROR: " + ex);
                        MessageBox.Show("Не удалось открыть редактор эскиза:\n" + ex.Message,
                            "MyPatternMapper", MessageBoxButtons.OK, MessageBoxIcon.Error);
                    }
                }
            }
            void IPropertyManagerPage2Handler9.OnCheckboxCheck(int Id, bool Checked)
            {
                if (Id == FadeEnabledID)
                {
                    fadeEnabled = Checked;
                    if (fadeFactorBox != null)
                        ((IPropertyManagerPageControl)fadeFactorBox).Visible = Checked;
                    if (elementRotationLabel != null)
                        ((IPropertyManagerPageControl)elementRotationLabel).Visible = true;
                    if (elementRotationBox != null)
                        ((IPropertyManagerPageControl)elementRotationBox).Visible = true;
                    UpdatePreview();
                }
            }
            void IPropertyManagerPage2Handler9.OnComboboxEditChanged(int Id, string Text) { }
            void IPropertyManagerPage2Handler9.OnGainedFocus(int Id) { }
            void IPropertyManagerPage2Handler9.OnGroupCheck(int Id, bool Checked)
            {
                if (changingMode) return;
                if (Id == AutoGroupID && Checked) SetMode(true);
                else if (Id == ManualGroupID && Checked) SetMode(false);
                else if (Id == AutoGroupID && !Checked) SetMode(false);
                else if (Id == ManualGroupID && !Checked) SetMode(true);
            }
            void IPropertyManagerPage2Handler9.OnGroupExpand(int Id, bool Expanded) { }
            bool IPropertyManagerPage2Handler9.OnHelp() { return false; }
            bool IPropertyManagerPage2Handler9.OnKeystroke(int Wparam, int Message, int Lparam, int Id) { return false; }
            void IPropertyManagerPage2Handler9.OnListboxRMBUp(int Id, int PosX, int PosY) { }
            void IPropertyManagerPage2Handler9.OnListboxSelectionChanged(int Id, int Item) { }
            void IPropertyManagerPage2Handler9.OnLostFocus(int Id) { }
            bool IPropertyManagerPage2Handler9.OnNextPage() { return false; }
            void IPropertyManagerPage2Handler9.OnOptionCheck(int Id) { }
            void IPropertyManagerPage2Handler9.OnPopupMenuItem(int Id) { }
            void IPropertyManagerPage2Handler9.OnPopupMenuItemUpdate(int Id, ref int retval) { }
            bool IPropertyManagerPage2Handler9.OnPreview() { return true; }
            bool IPropertyManagerPage2Handler9.OnPreviousPage() { return false; }
            void IPropertyManagerPage2Handler9.OnRedo() { }
            void IPropertyManagerPage2Handler9.OnSelectionboxCalloutCreated(int Id) { }
            void IPropertyManagerPage2Handler9.OnSelectionboxCalloutDestroyed(int Id) { }
            void IPropertyManagerPage2Handler9.OnSelectionboxFocusChanged(int Id) { }
            void IPropertyManagerPage2Handler9.OnSliderPositionChanged(int Id, double Value) { }
            void IPropertyManagerPage2Handler9.OnSliderTrackingCompleted(int Id, double Value) { }
            bool IPropertyManagerPage2Handler9.OnTabClicked(int Id) { return false; }
            void IPropertyManagerPage2Handler9.OnTextboxChanged(int Id, string Text) { }
            void IPropertyManagerPage2Handler9.OnUndo() { }
            void IPropertyManagerPage2Handler9.OnWhatsNew() { }
            int IPropertyManagerPage2Handler9.OnWindowFromHandleControlCreated(int Id, bool Status) { return 0; }
        }
    }


    // COM callback class used by SOLIDWORKS Macro Feature.
    // Keep this class public, COM-visible, and registered under the exact ProgId above.
    [ComVisible(true)]
    [Guid("C8E6FC0E-0A9B-4A3A-B8C5-1AA2D8F4A961")]
    [ProgId(MyPatternMapperAddin.MacroFeatureProgId)]
    [ClassInterface(ClassInterfaceType.None)]
    [ComDefaultInterface(typeof(ISwComFeature))]
    public class SurfacePatternMacroFeature : ISwComFeature
    {
        // Публичный конструктор обязателен для COM-активации callback-класса.
        public SurfacePatternMacroFeature() { }

        public object Edit(object app, object modelDoc, object feature)
        {
            MyPatternMapperAddin.WriteDiagnosticLog("MACRO EDIT: callback ISwComFeature.Edit вызван.");
            return MyPatternMapperAddin.RequestMacroFeatureEdit(app, modelDoc, feature);
        }

        public object Regenerate(object app, object modelDoc, object feature)
        {
            MyPatternMapperAddin.WriteDiagnosticLog("Macro Feature Regenerate: CALLBACK ВЫЗВАН.");
            try
            {
                Feature swFeature = feature as Feature;
                if (swFeature == null)
                    return RegenerateFailure("Аргумент feature не удалось привести к IFeature.");

                // Используем раннее связывание через MacroFeatureData. При dynamic вызовах
                // COM-диспетчер в некоторых версиях interop не находил GetEditBodiesCount
                // и GetSelectionCount, хотя GetDefinition возвращал корректный объект.
                MacroFeatureData macroData = swFeature.GetDefinition() as MacroFeatureData;
                if (macroData == null)
                    return RegenerateFailure("IFeature.GetDefinition не вернул MacroFeatureData.");
                MyPatternMapperAddin.WriteDiagnosticLog("Macro Feature Regenerate: GetDefinition выполнен и приведён к MacroFeatureData.");

                int editBodyCount = macroData.GetEditBodiesCount();
                int selectionCount = macroData.GetSelectionCount();
                MyPatternMapperAddin.WriteDiagnosticLog("Macro Feature Regenerate: EditBodiesCount=" +
                    editBodyCount + ", SelectionCount=" + selectionCount + ".");

                object editBodiesValue = macroData.EditBodies;
                Array editBodies = editBodiesValue as Array;
                MyPatternMapperAddin.WriteDiagnosticLog("Macro Feature Regenerate: EditBodies COM value=" +
                    (editBodiesValue == null ? "null" : editBodiesValue.GetType().AssemblyQualifiedName) + ".");
                MyPatternMapperAddin.WriteDiagnosticLog("Macro Feature Regenerate: EditBodies runtime type=" +
                    (editBodiesValue == null ? "null" : editBodiesValue.GetType().FullName) + ".");

                Body2 sourceBody = null;
                if (editBodies != null && editBodies.Length > 0)
                {
                    int lowerBound = editBodies.GetLowerBound(0);
                    sourceBody = editBodies.GetValue(lowerBound) as Body2;
                }
                else
                {
                    // На случай, если конкретный interop вернёт одиночный COM Body2,
                    // а не SAFEARRAY из одного тела.
                    sourceBody = editBodiesValue as Body2;
                }

                if (editBodyCount != 1 || sourceBody == null)
                    return RegenerateFailure("Macro Feature должна модифицировать одно исходное твёрдое тело. " +
                        "GetEditBodiesCount=" + editBodyCount + "; EditBodies=" +
                        (editBodies == null ? (editBodiesValue == null ? "null" : editBodiesValue.GetType().FullName) :
                            "массив из " + editBodies.Length + " тел") + ".");

                MyPatternMapperAddin.WriteDiagnosticLog("Macro Feature Regenerate: исходное тело получено: " + sourceBody.Name + ".");

                SldWorks swApplication = app as SldWorks;
                if (swApplication == null)
                    return RegenerateFailure("Не удалось получить ISldWorks для проверки идентичности исходного тела.");

                // Iteration 57: use the same persistent face references that were
                // successfully restored in the edit PropertyManager. GetSelections3
                // remains only a compatibility fallback for older Macro Features.
                string parentFacePersistRefs = String.Empty;
                try { macroData.GetStringByName("ParentFacePersistRefs", out parentFacePersistRefs); }
                catch (Exception persistReadEx)
                {
                    MyPatternMapperAddin.WriteDiagnosticLog("MACRO REGENERATE: ParentFacePersistRefs read error: " +
                        persistReadEx.GetType().Name + ": " + persistReadEx.Message);
                    parentFacePersistRefs = String.Empty;
                }

                List<IFace2> selectedFaces;
                if (!String.IsNullOrWhiteSpace(parentFacePersistRefs))
                {
                    selectedFaces = MyPatternMapperAddin.ResolveFacePersistentReferences(modelDoc as ModelDoc2, parentFacePersistRefs);
                    if (selectedFaces.Count == 0)
                        return RegenerateFailure("Не удалось восстановить родительские грани Macro Feature по ParentFacePersistRefs. " +
                            "Устаревшие ссылки GetSelections3 намеренно не используются вместо сохранённых Persistent Reference ID.");

                    MyPatternMapperAddin.WriteDiagnosticLog("MACRO REGENERATE: parent faces restored from Persistent Reference ID; count=" +
                        selectedFaces.Count + "; GetSelections3 bypassed.");
                }
                else
                {
                    MyPatternMapperAddin.WriteDiagnosticLog("MACRO REGENERATE: ParentFacePersistRefs отсутствует; " +
                        "используется совместимый путь GetSelections3 для ранее созданной Macro Feature.");
                    selectedFaces = GetStoredFaceSelections(macroData, selectionCount);
                }

                if (selectedFaces.Count == 0)
                    return RegenerateFailure("Не удалось восстановить сохранённые родительские грани ни через Persistent Reference ID, ни через GetSelections3.");

                for (int faceIndex = 0; faceIndex < selectedFaces.Count; faceIndex++)
                {
                    Body2 parentBody = selectedFaces[faceIndex].GetBody() as Body2;
                    if (!MyPatternMapperAddin.AreSameBodies(swApplication, parentBody, sourceBody,
                        "MACRO REGENERATE PERSISTENT FACE"))
                        return RegenerateFailure("Восстановленная родительская грань " + (faceIndex + 1) +
                            " не принадлежит исходному телу Macro Feature. Построение остановлено, чтобы не использовать чужую грань.");
                }
                MyPatternMapperAddin.WriteDiagnosticLog("Macro Feature Regenerate: verified parent faces=" +
                    selectedFaces.Count + "; sourceBody='" + sourceBody.Name + "'.");

                int patternType = 0;
                int operationType = 0;
                int autoMode = 0;
                double countX = 0.0, countY = 0.0, spacingXmm = 0.0, spacingYmm = 0.0;
                double offsetXmm = 0.0, offsetYmm = 0.0;
                double edgeMarginMm = 0.0, depthMm = 0.0, radiusMm = 0.0;
                int elementShapeType = 0;
                double elementScale = 1.0;
                string sketchGeometry = String.Empty;
                double anchorXmm = Double.NaN, anchorYmm = Double.NaN;
                macroData.GetIntegerByName("PatternType", out patternType);
                macroData.GetDoubleByName("CountX", out countX);
                macroData.GetDoubleByName("CountY", out countY);
                macroData.GetDoubleByName("SpacingXmm", out spacingXmm);
                macroData.GetDoubleByName("SpacingYmm", out spacingYmm);
                macroData.GetDoubleByName("OffsetXmm", out offsetXmm);
                macroData.GetDoubleByName("OffsetYmm", out offsetYmm);
                macroData.GetDoubleByName("EdgeMarginMm", out edgeMarginMm);
                macroData.GetDoubleByName("FeatureDepthMm", out depthMm);
                macroData.GetIntegerByName("OperationType", out operationType);
                macroData.GetDoubleByName("TestRadiusMm", out radiusMm);
                macroData.GetIntegerByName("AutoMode", out autoMode);
                try { macroData.GetIntegerByName("ElementShapeType", out elementShapeType); } catch { elementShapeType = 0; }
                try { macroData.GetDoubleByName("ElementScale", out elementScale); } catch { elementScale = 1.0; }
                double elementRotationDeg = 0.0;
                try { macroData.GetDoubleByName("ElementRotationDeg", out elementRotationDeg); } catch { elementRotationDeg = 0.0; }
                int fadeEnabledInt = 0;
                double fadeEdgeScale = 0.5;
                try { macroData.GetIntegerByName("FadeEnabled", out fadeEnabledInt); } catch { fadeEnabledInt = 0; }
                try { macroData.GetDoubleByName("FadeEdgeScale", out fadeEdgeScale); } catch { fadeEdgeScale = 0.5; }
                try { macroData.GetStringByName("SketchGeometry", out sketchGeometry); } catch { sketchGeometry = String.Empty; }
                try { macroData.GetDoubleByName("AnchorPointXmm", out anchorXmm); } catch { anchorXmm = Double.NaN; }
                try { macroData.GetDoubleByName("AnchorPointYmm", out anchorYmm); } catch { anchorYmm = Double.NaN; }

                if (elementShapeType < 0 || elementShapeType > 3)
                    return RegenerateFailure("Сохранён неизвестный тип профиля элемента: " + elementShapeType + ".");
                if (elementScale <= 0.0 || Double.IsNaN(elementScale) || Double.IsInfinity(elementScale))
                    return RegenerateFailure("Масштаб профиля должен быть больше нуля.");
                if (Double.IsNaN(elementRotationDeg) || Double.IsInfinity(elementRotationDeg) ||
                    elementRotationDeg < -179.0 || elementRotationDeg > 179.0)
                    return RegenerateFailure("Поворот профиля должен находиться в диапазоне от -179 до 179 градусов.");
                if (Double.IsNaN(fadeEdgeScale) || Double.IsInfinity(fadeEdgeScale) ||
                    fadeEdgeScale < 0.1 || fadeEdgeScale > 1.0)
                    return RegenerateFailure("Коэффициент затухания должен находиться в диапазоне от 0,1 до 1,0.");
                try
                {
                    PointF derivedAnchor = SketchProfileBuilder.GetAnchorPointMm(elementShapeType, sketchGeometry);
                    if (Double.IsNaN(anchorXmm) || Double.IsInfinity(anchorXmm)) anchorXmm = derivedAnchor.X;
                    if (Double.IsNaN(anchorYmm) || Double.IsInfinity(anchorYmm)) anchorYmm = derivedAnchor.Y;
                    // The serialized sketch is the source of truth. If an old or edited
                    // feature contains stale anchor parameters, refresh them from its geometry.
                    if (Math.Abs(anchorXmm - derivedAnchor.X) > 0.0001 ||
                        Math.Abs(anchorYmm - derivedAnchor.Y) > 0.0001)
                    {
                        MyPatternMapperAddin.WriteDiagnosticLog("MACRO PROFILE: сохранённая опорная точка отличалась от центра площади; использован пересчитанный центр.");
                        anchorXmm = derivedAnchor.X;
                        anchorYmm = derivedAnchor.Y;
                    }
                    radiusMm = SketchProfileBuilder.GetMaximumRadiusMm(
                        elementShapeType, elementScale, sketchGeometry);
                }
                catch (Exception profileEx)
                {
                    return RegenerateFailure("Некорректный профиль элемента: " + profileEx.Message);
                }

                MyPatternMapperAddin.WriteDiagnosticLog("MACRO PROFILE: shape=" +
                    SketchProfileBuilder.GetShapeCaption(elementShapeType) +
                    "; scale=" + elementScale.ToString("F4", CultureInfo.InvariantCulture) +
                    "; sketchEntities=" + SketchGeometryCodec.CountEntities(sketchGeometry) +
                    "; anchor=(" + anchorXmm.ToString("F4", CultureInfo.InvariantCulture) + "," +
                    anchorYmm.ToString("F4", CultureInfo.InvariantCulture) + ") мм; boundaryRadius=" +
                    radiusMm.ToString("F3", CultureInfo.InvariantCulture) + " мм.");

                double macroAutoCountMs = 0.0, macroPlacementMs = 0.0, macroBuildMs = 0.0, macroIdMs = 0.0;
                MyPatternMapperAddin.WriteDiagnosticLog("Macro Feature Regenerate: параметры: type=" + patternType +
                    ", countX=" + countX + ", countY=" + countY + ", stepX=" + spacingXmm +
                    " мм, stepY=" + spacingYmm + " мм, margin=" + edgeMarginMm +
                    " мм, depth=" + depthMm + " мм, radius=" + radiusMm + " мм, operation=" + operationType + ".");

                if (patternType < 0 || patternType > 2)
                    return RegenerateFailure("Неизвестный тип массива.");
                if (operationType != 0 && operationType != 1)
                    return RegenerateFailure("Неизвестный тип операции. Допустимы выдавливание и вытянутый вырез.");
                if (depthMm < 0.1 || radiusMm <= 0.0 || spacingXmm <= 0.0 || spacingYmm <= 0.0)
                    return RegenerateFailure("Глубина должна быть не менее 0,1 мм; шаги и радиус должны быть больше нуля.");
                if (autoMode != 1 && (countY < 1.0 || ((patternType == 0 || patternType == 2) && countX < 1.0)))
                    return RegenerateFailure("Количество элементов должно быть больше нуля.");
                if (patternType == 1 && (countX < -360.0 || countX > 360.0 || countY > 100.0))
                    return RegenerateFailure("Параметры кругового массива выходят за допустимые пределы.");
                if (autoMode != 1 && (patternType == 0 || patternType == 2) && countX * countY > 100.0)
                    return RegenerateFailure("Слишком много расчётных позиций. Уменьшите количество элементов.");

                SurfaceFadeGroupContext fadeGroupContext = null;
                if (fadeEnabledInt == 1)
                {
                    try
                    {
                        fadeGroupContext = SurfaceFadeGroupContext.Create(app, selectedFaces);
                        MyPatternMapperAddin.WriteDiagnosticLog("FADE GROUP CONTEXT: result=SUCCESS; faces=" +
                            fadeGroupContext.FaceCount.ToString(CultureInfo.InvariantCulture) +
                            "; area=" + fadeGroupContext.TotalArea.ToString("F8", CultureInfo.InvariantCulture) +
                            "m2; internalEdges=" + fadeGroupContext.InternalEdgeCount.ToString(CultureInfo.InvariantCulture) +
                            "; outerEdges=" + fadeGroupContext.OuterEdges.Count.ToString(CultureInfo.InvariantCulture) +
                            "; centroid=(" + (fadeGroupContext.AreaCentroid[0] * 1000.0).ToString("F3", CultureInfo.InvariantCulture) +
                            "," + (fadeGroupContext.AreaCentroid[1] * 1000.0).ToString("F3", CultureInfo.InvariantCulture) +
                            "," + (fadeGroupContext.AreaCentroid[2] * 1000.0).ToString("F3", CultureInfo.InvariantCulture) + ")mm.");
                    }
                    catch (Exception fadeContextError)
                    {
                        return RegenerateFailure("Не удалось определить общий центр и внешний контур выбранных граней для затухания: " +
                            fadeContextError.Message);
                    }
                }

                List<SurfacePatternPlacement> placements = new List<SurfacePatternPlacement>();
                for (int faceIndex = 0; faceIndex < selectedFaces.Count; faceIndex++)
                {
                    IFace2 selectedFace = selectedFaces[faceIndex];
                    double faceCountX = countX;
                    double faceCountY = countY;
                    if (autoMode == 1)
                    {
                        double savedTwist = countX;
                        System.Diagnostics.Stopwatch macroAutoTimer = System.Diagnostics.Stopwatch.StartNew();
                        CalculateAutoCounts(selectedFace, patternType, spacingXmm, spacingYmm,
                            out faceCountX, out faceCountY);
                        macroAutoCountMs += macroAutoTimer.Elapsed.TotalMilliseconds;
                        if (patternType == 1) faceCountX = savedTwist;
                    }

                    if (fadeGroupContext != null && autoMode == 1 && (patternType == 0 || patternType == 2))
                    {
                        double densityFactor = GetFadeAdaptiveDensityFactor(
                            spacingXmm, spacingYmm, radiusMm, fadeEdgeScale, faceCountX, faceCountY);
                        faceCountX = Math.Ceiling(faceCountX * densityFactor);
                        faceCountY = Math.Ceiling(faceCountY * densityFactor);
                        if (faceCountX * faceCountY > 5000.0)
                        {
                            double cap = Math.Sqrt(5000.0 / (faceCountX * faceCountY));
                            faceCountX = Math.Max(1.0, Math.Floor(faceCountX * cap));
                            faceCountY = Math.Max(1.0, Math.Floor(faceCountY * cap));
                        }
                        MyPatternMapperAddin.WriteDiagnosticLog("FADE ADAPTIVE DENSITY MACRO: factor=" +
                            densityFactor.ToString("F3", CultureInfo.InvariantCulture) + "; candidateCounts=" +
                            faceCountX.ToString("F0", CultureInfo.InvariantCulture) + "x" +
                            faceCountY.ToString("F0", CultureInfo.InvariantCulture) + ".");
                    }

                    if ((patternType == 0 || patternType == 2) &&
                        faceCountX * faceCountY > (autoMode == 1 ? 5000.0 : 100.0))
                        return RegenerateFailure("На одной из выбранных граней слишком много расчётных позиций. Увеличьте шаг или уменьшите количество элементов.");

                    bool faceInSurfaceSense;
                    System.Diagnostics.Stopwatch facePlacementTimer = System.Diagnostics.Stopwatch.StartNew();
                    List<double[]> facePlacements = CalculateMacroPlacements(selectedFace, patternType,
                        faceCountX, faceCountY, spacingXmm, spacingYmm, edgeMarginMm,
                        offsetXmm, offsetYmm, radiusMm, autoMode == 1, out faceInSurfaceSense);
                    macroPlacementMs += facePlacementTimer.Elapsed.TotalMilliseconds;
                    if (patternType == 2)
                    {
                        MyPatternMapperAddin.WriteDiagnosticLog("TRIANGULAR GRID MACRO: face=" +
                            (faceIndex + 1).ToString(CultureInfo.InvariantCulture) +
                            "; uniqueVertices=" + facePlacements.Count.ToString(CultureInfo.InvariantCulture) +
                            "; rows=" + Math.Round(faceCountY).ToString(CultureInfo.InvariantCulture) +
                            "; stepX=" + spacingXmm.ToString("F3", CultureInfo.InvariantCulture) +
                            " мм; stepY=" + spacingYmm.ToString("F3", CultureInfo.InvariantCulture) +
                            " мм; stagger=half-step; vertices are generated once per row/column.");
                    }
                    double[] faceLocalScales = new double[facePlacements.Count];
                    for (int i = 0; i < faceLocalScales.Length; i++) faceLocalScales[i] = 1.0;
                    if (fadeGroupContext != null)
                    {
                        for (int fadeIndex = 0; fadeIndex < facePlacements.Count; fadeIndex++)
                        {
                            double dCenter, dBoundary, fadeT, localScale;
                            string fadeDiagnostic;
                            bool fadeOk = fadeGroupContext.TryEvaluate(selectedFace, facePlacements[fadeIndex],
                                fadeEdgeScale, out dCenter, out dBoundary, out fadeT, out localScale, out fadeDiagnostic);
                            MyPatternMapperAddin.WriteDiagnosticLog("FADE GROUP SAMPLE: face=" +
                                (faceIndex + 1).ToString(CultureInfo.InvariantCulture) +
                                "; element=" + (fadeIndex + 1).ToString(CultureInfo.InvariantCulture) +
                                "; result=" + (fadeOk ? "SUCCESS" : "FAILED") + "; " + fadeDiagnostic + ".");
                            if (!fadeOk)
                                return RegenerateFailure("Не удалось рассчитать затухание для элемента №" +
                                    (fadeIndex + 1) + ": " + fadeDiagnostic);
                            faceLocalScales[fadeIndex] = localScale;
                        }
                    }
                    if (fadeGroupContext != null && autoMode == 1 && (patternType == 0 || patternType == 2))
                    {
                        List<double[]> adaptivePoints;
                        List<double> adaptiveScales;
                        FilterFadeAdaptivePlacements(facePlacements, new List<double>(faceLocalScales),
                            spacingXmm, spacingYmm, radiusMm, out adaptivePoints, out adaptiveScales);
                        MyPatternMapperAddin.WriteDiagnosticLog("FADE ADAPTIVE SPACING MACRO: candidates=" +
                            facePlacements.Count.ToString(CultureInfo.InvariantCulture) + "; accepted=" +
                            adaptivePoints.Count.ToString(CultureInfo.InvariantCulture) + "; rejected=" +
                            (facePlacements.Count - adaptivePoints.Count).ToString(CultureInfo.InvariantCulture) + ".");
                        facePlacements = adaptivePoints;
                        faceLocalScales = adaptiveScales.ToArray();
                    }
                    for (int i = 0; i < facePlacements.Count; i++)
                    {
                        placements.Add(new SurfacePatternPlacement(facePlacements[i], faceInSurfaceSense, faceLocalScales[i]));
                        if (placements.Count > 5000)
                        {
                            MyPatternMapperAddin.WriteDiagnosticLog("MACRO PLACEMENT LIMIT: отказ — рассчитано более 5000 элементов; count=" +
                                placements.Count.ToString(CultureInfo.InvariantCulture) + ". Предельное значение не позволяет запускать чрезмерно тяжёлую последовательность булевых операций.");
                            return RegenerateFailure("Общий массив по выбранным граням превышает безопасное ограничение 5000 элементов. Увеличьте шаг размещения или уменьшите количество элементов.");
                        }
                    }
                }
                if (placements.Count == 0)
                    return RegenerateFailure("На выбранных гранях не найдено допустимых позиций для элементов.");

                MyPatternMapperAddin.WriteDiagnosticLog("Macro Feature Regenerate: рассчитано допустимых позиций=" + placements.Count +
                    " на " + selectedFaces.Count + " гранях. Начинаю построение и объединение.");
                System.Diagnostics.Stopwatch macroBuildTimer = System.Diagnostics.Stopwatch.StartNew();
                Body2 resultBody = BuildPatternBody(app, sourceBody, placements,
                    depthMm * 0.001, operationType, elementShapeType, elementScale, elementRotationDeg, sketchGeometry,
                    anchorXmm, anchorYmm);
                macroBuildMs = macroBuildTimer.Elapsed.TotalMilliseconds;
                if (resultBody == null)
                    return RegenerateFailure("Булево объединение не вернуло результирующее тело.");

                MyPatternMapperAddin.WriteDiagnosticLog("Macro Feature Regenerate: булева операция " +
                    (operationType == 1 ? "вырезания" : "объединения") + " выполнена для " +
                    placements.Count + " элементов; назначение ID новых граней и рёбер.");
                System.Diagnostics.Stopwatch macroIdTimer = System.Diagnostics.Stopwatch.StartNew();
                AssignMissingEntityIds(macroData, resultBody);
                macroIdMs = macroIdTimer.Elapsed.TotalMilliseconds;
                MyPatternMapperAddin.WriteDiagnosticLog("MACRO TIMING: autoCounts=" +
                    macroAutoCountMs.ToString("F1", CultureInfo.InvariantCulture) +
                    " ms; placements+boundary=" + macroPlacementMs.ToString("F1", CultureInfo.InvariantCulture) +
                    " ms; solidBuild+Boolean=" + macroBuildMs.ToString("F1", CultureInfo.InvariantCulture) +
                    " ms; entityIDs=" + macroIdMs.ToString("F1", CultureInfo.InvariantCulture) +
                    " ms; elements=" + placements.Count + ".");
                MyPatternMapperAddin.WriteDiagnosticLog("Macro Feature Regenerate: успешно возвращено одно результирующее тело.");
                return resultBody;
            }
            catch (Exception ex)
            {
                MyPatternMapperAddin.WriteDiagnosticLog("Macro Feature Regenerate ERROR: " + ex);
                return "Массив по поверхности: " + ex.Message;
            }
        }

        private static string RegenerateFailure(string message)
        {
            MyPatternMapperAddin.WriteDiagnosticLog("Macro Feature Regenerate: ОТКАЗ — " + message);
            return "Массив по поверхности: " + message;
        }

        public object Security(object app, object modelDoc, object feature)
        {
            // Разрешаем стандартные действия SOLIDWORKS: редактирование, удаление,
            // подавление и откат. Edit открывает PropertyManager сохранённой операции.
            return (int)swMacroFeatureSecurityOptions_e.swMacroFeatureSecurityByDefault;
        }

        internal static List<IFace2> GetStoredFaceSelections(MacroFeatureData macroData, int selectionCount)
        {
            List<IFace2> faces = new List<IFace2>();
            if (selectionCount <= 0)
            {
                MyPatternMapperAddin.WriteDiagnosticLog("Macro Feature GetSelections3: SelectionCount=" + selectionCount + ".");
                return faces;
            }

            object selectedObjects = null;
            object selectedTypes = null;
            object selectionMarks = null;
            object drawingViews = null;
            object componentTransforms = null;
            macroData.GetSelections3(
                out selectedObjects,
                out selectedTypes,
                out selectionMarks,
                out drawingViews,
                out componentTransforms);

            Array selectionArray = selectedObjects as Array;
            Array typeArray = selectedTypes as Array;
            Array markArray = selectionMarks as Array;
            MyPatternMapperAddin.WriteDiagnosticLog("Macro Feature GetSelections3: objects=" +
                (selectionArray == null ? "null" : selectionArray.Length.ToString()) +
                ", types=" + (typeArray == null ? "null" : typeArray.Length.ToString()) +
                ", marks=" + (markArray == null ? "null" : markArray.Length.ToString()) + ".");
            if (selectionArray == null) return faces;

            int lower = selectionArray.GetLowerBound(0);
            int upper = selectionArray.GetUpperBound(0);
            for (int i = lower; i <= upper; i++)
            {
                object selected = selectionArray.GetValue(i);
                IFace2 face = selected as IFace2;
                if (face != null)
                {
                    faces.Add(face);
                    MyPatternMapperAddin.WriteDiagnosticLog("Macro Feature GetSelections3: найдена грань " + faces.Count +
                        " в позиции " + i + ".");
                }
                else
                {
                    MyPatternMapperAddin.WriteDiagnosticLog("Macro Feature GetSelections3: позиция " + i + " имеет тип " +
                        (selected == null ? "null" : selected.GetType().FullName) + ".");
                }
            }
            return faces;
        }

        // Геометрические вычисления размещения повторяют проверенный алгоритм
        // PropertyManager, но выполняются внутри Regenerate, чтобы Macro Feature
        // самостоятельно перестраивала всю геометрию по сохранённым параметрам.
        private static double MacroVectorLength(double x, double y, double z)
        {
            return Math.Sqrt(x * x + y * y + z * z);
        }

        private static double[] MacroNormalize(double x, double y, double z)
        {
            double length = MacroVectorLength(x, y, z);
            if (length < 1e-12) throw new Exception("Нулевое направление касательной.");
            return new double[] { x / length, y / length, z / length };
        }

        private static double[] MacroTangent(double[] eval, bool useU)
        {
            int index = useU ? 3 : 6;
            return MacroNormalize(eval[index], eval[index + 1], eval[index + 2]);
        }

        private static double[] MacroProjectDirection(double[] eval, double[] direction)
        {
            double nx = eval[4] * eval[8] - eval[5] * eval[7];
            double ny = eval[5] * eval[6] - eval[3] * eval[8];
            double nz = eval[3] * eval[7] - eval[4] * eval[6];
            double[] normal = MacroNormalize(nx, ny, nz);
            double dot = direction[0] * normal[0] + direction[1] * normal[1] + direction[2] * normal[2];
            return MacroNormalize(direction[0] - dot * normal[0],
                direction[1] - dot * normal[1], direction[2] - dot * normal[2]);
        }

        private static double[] MacroWalkOnFace(IFace2 face, dynamic surface, double[] startEval,
            double[] initialDirection, double signedDistance)
        {
            if (Math.Abs(signedDistance) < 1e-12) return startEval;
            const int subdivisions = 12;
            double segment = signedDistance / subdivisions;
            double sign = segment < 0 ? -1.0 : 1.0;
            double length = Math.Abs(segment);
            double[] direction = new double[] { initialDirection[0] * sign,
                initialDirection[1] * sign, initialDirection[2] * sign };
            double[] current = startEval;
            for (int step = 0; step < subdivisions; step++)
            {
                direction = MacroProjectDirection(current, direction);
                double tx = current[0] + direction[0] * length;
                double ty = current[1] + direction[1] * length;
                double tz = current[2] + direction[2] * length;
                double[] closest = face.GetClosestPointOn(tx, ty, tz) as double[];
                if (closest == null || closest.Length < 5)
                    throw new Exception("Не удалось продолжить путь по поверхности.");
                double[] next = surface.Evaluate(closest[3], closest[4], 1, 1) as double[];
                if (next == null || next.Length < 9)
                    throw new Exception("Не удалось вычислить поверхность на очередном шаге.");
                double error = MacroVectorLength(closest[0] - tx, closest[1] - ty, closest[2] - tz);
                // Тот же допуск применяется при перестроении Macro Feature.
                if (error > Math.Max(length * 0.25, 0.000001))
                    throw new Exception("Точка массива вышла за пределы выбранной грани.");
                current = next;
                direction = MacroProjectDirection(current, direction);
            }
            return current;
        }

        private static double[] MacroTryWalk(IFace2 face, dynamic surface, double[] start,
            double[] direction, double distance)
        {
            try { return MacroWalkOnFace(face, surface, start, direction, distance); }
            catch { return null; }
        }

        private static bool MacroHasBoundaryClearance(BoundaryHitbox hitbox, double[] point,
            double marginMm, double elementRadiusMm)
        {
            double requiredClearance =
                (Math.Max(0.0, marginMm) + Math.Max(0.0, elementRadiusMm)) * 0.001;
            return hitbox != null && hitbox.HasClearance(point, requiredClearance);
        }

        // Определяет тороидальные, конические и blend-поверхности и рассчитывает
        // физическую длину параметрических направлений по производным ISurface.Evaluate.
        // Для торуса и конуса U может быть замкнутым угловым направлением.
        private static bool TryGetParametricSurfaceInfo(
            IFace2 face,
            out double[] uv,
            out bool isTorus,
            out bool isCone,
            out bool isBlending,
            out bool closedU,
            out double uLength,
            out double vLength,
            out double uMid,
            out double vMid,
            out double majorRadius,
            out double minorRadius)
        {
            uv = null;
            isTorus = false;
            isCone = false;
            isBlending = false;
            closedU = false;
            uLength = 0.0;
            vLength = 0.0;
            uMid = 0.0;
            vMid = 0.0;
            majorRadius = 0.0;
            minorRadius = 0.0;

            if (face == null) return false;

            try
            {
                uv = face.GetUVBounds() as double[];
                if (uv == null || uv.Length < 4) return false;

                dynamic surface = face.GetSurface();
                if (surface == null) return false;

                try { isTorus = Convert.ToBoolean(surface.IsTorus(), CultureInfo.InvariantCulture); }
                catch { isTorus = false; }
                try { isCone = Convert.ToBoolean(surface.IsCone(), CultureInfo.InvariantCulture); }
                catch { isCone = false; }
                try { isBlending = Convert.ToBoolean(surface.IsBlending(), CultureInfo.InvariantCulture); }
                catch { isBlending = false; }

                if (!isTorus && !isCone && !isBlending)
                {
                    bool isParametric = false;
                    try { isParametric = Convert.ToBoolean(surface.IsParametric(), CultureInfo.InvariantCulture); }
                    catch { isParametric = false; }
                    MyPatternMapperAddin.WriteDiagnosticLog(
                        "PARAMETRIC SURFACE CHECK: IsTorus=false; IsCone=false; IsBlending=false; IsParametric=" +
                        isParametric.ToString() + ". Используется общий алгоритм поверхности.");
                    return false;
                }

                uMid = (uv[0] + uv[1]) * 0.5;
                vMid = (uv[2] + uv[3]) * 0.5;

                double uSpan = Math.Abs(uv[1] - uv[0]);
                double vSpan = Math.Abs(uv[3] - uv[2]);
                if (uSpan < 1e-10 || vSpan < 1e-10) return false;

                if (isTorus)
                {
                    try
                    {
                        Array torusParams = surface.TorusParams as Array;
                        if (torusParams != null && torusParams.Length >= 8)
                        {
                            int lower = torusParams.GetLowerBound(0);
                            majorRadius = Convert.ToDouble(torusParams.GetValue(lower + 6), CultureInfo.InvariantCulture);
                            minorRadius = Convert.ToDouble(torusParams.GetValue(lower + 7), CultureInfo.InvariantCulture);
                        }
                    }
                    catch { }
                }
                else if (isCone)
                {
                    // SOLIDWORKS ConeParams2: origin[0..2], axis[3..5],
                    // reference radius[6], half-angle[7], reference direction[8..10].
                    try
                    {
                        Array coneParams = surface.ConeParams2 as Array;
                        if (coneParams != null && coneParams.Length >= 8)
                        {
                            int lower = coneParams.GetLowerBound(0);
                            majorRadius = Convert.ToDouble(coneParams.GetValue(lower + 6), CultureInfo.InvariantCulture);
                            minorRadius = Convert.ToDouble(coneParams.GetValue(lower + 7), CultureInfo.InvariantCulture);
                        }
                    }
                    catch { }
                }

                // Full torus/cone/cylinder-like angular parameter direction is periodic.
                closedU = (isTorus || isCone) && Math.Abs(uSpan - 2.0 * Math.PI) <= 1e-2;

                uLength = MeasureParametricDirectionLength(surface, uv[0], uv[1], vMid, true, 64);
                vLength = MeasureParametricDirectionLength(surface, uv[2], uv[3], uMid, false, 64);

                return uLength > 1e-9 && vLength > 1e-9;
            }
            catch (Exception ex)
            {
                MyPatternMapperAddin.WriteDiagnosticLog(
                    "PARAMETRIC SURFACE ANALYSIS FALLBACK: " + ex.Message);
                return false;
            }
        }

        private static double MeasureParametricDirectionLength(
            dynamic surface,
            double parameterStart,
            double parameterEnd,
            double fixedParameter,
            bool varyingU,
            int integrationSegments)
        {
            double length = 0.0;
            double previousSpeed = 0.0;
            double previousParameter = parameterStart;

            for (int i = 0; i <= integrationSegments; i++)
            {
                double t = (double)i / integrationSegments;
                double parameter = parameterStart + (parameterEnd - parameterStart) * t;
                double u = varyingU ? parameter : fixedParameter;
                double v = varyingU ? fixedParameter : parameter;
                double[] eval = surface.Evaluate(u, v, 1, 1) as double[];
                if (eval == null || eval.Length < 9)
                    throw new Exception("Не удалось вычислить длину параметрической координатной линии.");

                int derivativeIndex = varyingU ? 3 : 6;
                double speed = MacroVectorLength(
                    eval[derivativeIndex], eval[derivativeIndex + 1], eval[derivativeIndex + 2]);
                if (i > 0)
                {
                    double delta = Math.Abs(parameter - previousParameter);
                    length += (previousSpeed + speed) * 0.5 * delta;
                }
                previousSpeed = speed;
                previousParameter = parameter;
            }
            return length;
        }

        private static int CalculateOpenAxisCount(double physicalLength, double spacing)
        {
            if (physicalLength <= spacing || spacing <= 1e-12) return 1;
            return Math.Max(2, (int)Math.Ceiling(physicalLength / spacing) + 1);
        }

        // Возвращает параметры, равномерно распределённые по длине кривой
        // координатной линии поверхности, а не по произвольному UV-шагу.
        private static List<double> BuildArcLengthParameterSamples(
            dynamic surface,
            double parameterStart,
            double parameterEnd,
            double fixedParameter,
            bool varyingU,
            int count,
            bool closed,
            double phaseDistance = 0.0)
        {
            List<double> result = new List<double>();
            if (count <= 0) return result;

            const int minimumSegments = 64;
            int integrationSegments = Math.Max(minimumSegments, Math.Min(160, count * 3));
            double[] parameters = new double[integrationSegments + 1];
            double[] cumulative = new double[integrationSegments + 1];
            double previousSpeed = 0.0;

            for (int i = 0; i <= integrationSegments; i++)
            {
                double t = (double)i / integrationSegments;
                parameters[i] = parameterStart + (parameterEnd - parameterStart) * t;
                double u = varyingU ? parameters[i] : fixedParameter;
                double v = varyingU ? fixedParameter : parameters[i];
                double[] eval = surface.Evaluate(u, v, 1, 1) as double[];
                if (eval == null || eval.Length < 9)
                    throw new Exception("Не удалось вычислить метрику параметрической поверхности.");

                int derivativeIndex = varyingU ? 3 : 6;
                double speed = MacroVectorLength(
                    eval[derivativeIndex], eval[derivativeIndex + 1], eval[derivativeIndex + 2]);
                if (i > 0)
                {
                    double delta = Math.Abs(parameters[i] - parameters[i - 1]);
                    cumulative[i] = cumulative[i - 1] + (previousSpeed + speed) * 0.5 * delta;
                }
                previousSpeed = speed;
            }

            double totalLength = cumulative[integrationSegments];
            if (totalLength <= 1e-12) return result;

            for (int sampleIndex = 0; sampleIndex < count; sampleIndex++)
            {
                double target;
                if (closed)
                {
                    target = totalLength * sampleIndex / count + phaseDistance;
                    target %= totalLength;
                    if (target < 0.0) target += totalLength;
                }
                else
                {
                    if (count == 1)
                        target = totalLength * 0.5;
                    else
                        target = totalLength * sampleIndex / (count - 1);
                    target += phaseDistance;
                    if (target < 0.0 || target > totalLength) continue;
                }

                int segmentIndex = 0;
                while (segmentIndex < integrationSegments - 1 && cumulative[segmentIndex + 1] < target)
                    segmentIndex++;

                double segmentLength = cumulative[segmentIndex + 1] - cumulative[segmentIndex];
                double fraction = segmentLength <= 1e-12
                    ? 0.0
                    : (target - cumulative[segmentIndex]) / segmentLength;
                result.Add(parameters[segmentIndex] +
                    (parameters[segmentIndex + 1] - parameters[segmentIndex]) * fraction);
            }

            return result;
        }

        // Специальный расчёт Auto для тороидальных, конических и blend-поверхностей.
        internal static bool TryCalculateParametricAutoCounts(
            IFace2 face,
            double spacingXmm,
            double spacingYmm,
            out double countX,
            out double countY)
        {
            countX = 1.0;
            countY = 1.0;

            double[] uv;
            bool isTorus, isCone, isBlending, closedU;
            double uLength, vLength, uMid, vMid, majorRadius, minorRadius;
            if (!TryGetParametricSurfaceInfo(face, out uv, out isTorus, out isCone, out isBlending,
                out closedU, out uLength, out vLength, out uMid, out vMid,
                out majorRadius, out minorRadius))
                return false;

            double stepX = spacingXmm * 0.001;
            double stepY = spacingYmm * 0.001;
            if (stepX <= 1e-12 || stepY <= 1e-12)
                throw new Exception("Для параметрической поверхности шаги X и Y должны быть положительными.");

            double maximumULength = uLength;
            if (isCone)
            {
                // У конуса длина окружности меняется вдоль V.
                // Для общего countX берём самую широкую строку, а сами позиции
                // ниже рассчитываются с индивидуальным числом элементов каждой строки.
                maximumULength = 0.0;
                const int coneSamples = 24;
                for (int i = 0; i <= coneSamples; i++)
                {
                    double v = uv[2] + (uv[3] - uv[2]) * i / coneSamples;
                    double rowLength = MeasureParametricDirectionLength(
                        face.GetSurface(), uv[0], uv[1], v, true, 48);
                    maximumULength = Math.Max(maximumULength, rowLength);
                }
                if (maximumULength <= 1e-9)
                    throw new Exception("Не удалось измерить окружность конической поверхности.");
                countX = closedU
                    ? Math.Max(3.0, Math.Ceiling(maximumULength / stepX))
                    : CalculateOpenAxisCount(maximumULength, stepX);
            }
            else if (closedU)
            {
                countX = Math.Max(3.0, Math.Ceiling(uLength / stepX));
            }
            else
            {
                countX = CalculateOpenAxisCount(uLength, stepX);
            }

            countY = CalculateOpenAxisCount(vLength, stepY);

            if (countX * countY > 5000.0)
                throw new Exception("Автоматическая сетка на параметрической поверхности слишком плотная. Увеличьте шаг X/Y.");

            string surfaceType = isCone ? "Cone" : (isTorus ? "Torus" : "Blending");
            string extraDetails = isCone
                ? "; referenceR=" + (majorRadius * 1000.0).ToString("F3", CultureInfo.InvariantCulture) +
                    " мм; halfAngle=" + minorRadius.ToString("F4", CultureInfo.InvariantCulture) + " рад"
                : "; majorR=" + (majorRadius * 1000.0).ToString("F3", CultureInfo.InvariantCulture) +
                    " мм; minorR=" + (minorRadius * 1000.0).ToString("F3", CultureInfo.InvariantCulture) + " мм";
            MyPatternMapperAddin.WriteDiagnosticLog(
                "AUTO PARAMETRIC SURFACE: type=" + surfaceType +
                "; U-length(mid/max)=" + (uLength * 1000.0).ToString("F3", CultureInfo.InvariantCulture) + "/" +
                    (maximumULength * 1000.0).ToString("F3", CultureInfo.InvariantCulture) + " мм" +
                "; V-length=" + (vLength * 1000.0).ToString("F3", CultureInfo.InvariantCulture) +
                " мм; U-span=" + Math.Abs(uv[1] - uv[0]).ToString("F4", CultureInfo.InvariantCulture) +
                "; V-span=" + Math.Abs(uv[3] - uv[2]).ToString("F4", CultureInfo.InvariantCulture) +
                "; closedU=" + closedU.ToString() + extraDetails +
                "; countX(max)=" + countX.ToString("F0", CultureInfo.InvariantCulture) +
                "; countY=" + countY.ToString("F0", CultureInfo.InvariantCulture) + ".");

            if (isCone)
            {
                MyPatternMapperAddin.WriteDiagnosticLog("AUTO CONE: периодический U=" + closedU +
                    "; max-circumference=" + (maximumULength * 1000.0).ToString("F3", CultureInfo.InvariantCulture) +
                    " мм; stepX=" + spacingXmm.ToString("F3", CultureInfo.InvariantCulture) +
                    " мм; rows=" + countY.ToString("F0", CultureInfo.InvariantCulture) + ".");
            }
            return true;
        }

        // Прямое размещение сетки в UV с физически равномерным распределением
        // по длине координатных линий. Основной WalkOnFace здесь не применяется.
        internal static bool TryCalculateParametricPlacements(
            IFace2 face,
            int countX,
            int countY,
            double spacingXmm,
            double edgeMarginMm,
            double elementRadiusMm,
            bool triangularGrid,
            out List<double[]> positions,
            string phaseName)
        {
            positions = new List<double[]>();
            double[] uv;
            bool isTorus, isCone, isBlending, closedU;
            double uLength, vLength, uMid, vMid, majorRadius, minorRadius;
            if (!TryGetParametricSurfaceInfo(face, out uv, out isTorus, out isCone, out isBlending,
                out closedU, out uLength, out vLength, out uMid, out vMid,
                out majorRadius, out minorRadius))
                return false;

            if (countX <= 0 || countY <= 0) return true;

            dynamic surface = face.GetSurface();
            BoundaryHitbox hitbox = BoundaryHitbox.Create(
                face, (Math.Max(0.0, edgeMarginMm) + Math.Max(0.0, elementRadiusMm)) * 0.001);

            List<double> vSamples = BuildArcLengthParameterSamples(
                surface, uv[2], uv[3], uMid, false, countY, false);

            int accepted = 0;
            int candidates = 0;
            int minimumRowCount = int.MaxValue;
            int maximumRowCount = 0;
            double spacingX = spacingXmm * 0.001;
            double requiredClearance = (Math.Max(0.0, edgeMarginMm) +
                Math.Max(0.0, elementRadiusMm)) * 0.001;

            for (int row = 0; row < vSamples.Count; row++)
            {
                double v = vSamples[row];
                int rowCountX = countX;
                double rowLengthForSpacing = 0.0;
                if (isCone || triangularGrid)
                {
                    rowLengthForSpacing = MeasureParametricDirectionLength(
                        surface, uv[0], uv[1], v, true, 64);
                }
                if (isCone)
                {
                    // На вершине конуса окружность схлопывается в точку;
                    // такую строку не создаём, чтобы не получить дубликаты.
                    if (rowLengthForSpacing <= Math.Max(1e-9, requiredClearance * 0.5))
                        continue;
                    rowCountX = closedU
                        ? Math.Max(3, (int)Math.Ceiling(rowLengthForSpacing / spacingX))
                        : CalculateOpenAxisCount(rowLengthForSpacing, spacingX);
                }
                if (rowCountX <= 0) continue;
                minimumRowCount = Math.Min(minimumRowCount, rowCountX);
                maximumRowCount = Math.Max(maximumRowCount, rowCountX);

                double actualRowPitch = spacingX;
                if (triangularGrid && rowLengthForSpacing > 1e-12)
                {
                    actualRowPitch = closedU
                        ? rowLengthForSpacing / rowCountX
                        : (rowCountX > 1 ? rowLengthForSpacing / (rowCountX - 1) : spacingX);
                }
                double rowPhase = triangularGrid && vSamples.Count > 1
                    ? ((row % 2 == 0) ? -0.25 : 0.25) * actualRowPitch
                    : 0.0;
                List<double> uSamples = BuildArcLengthParameterSamples(
                    surface, uv[0], uv[1], v, true, rowCountX, closedU, rowPhase);

                for (int column = 0; column < uSamples.Count; column++)
                {
                    candidates++;
                    double[] eval = surface.Evaluate(uSamples[column], v, 1, 1) as double[];
                    if (eval == null || eval.Length < 9) continue;

                    double[] onFace = face.GetClosestPointOn(eval[0], eval[1], eval[2]) as double[];
                    if (onFace == null || onFace.Length < 5) continue;

                    double faceError = MacroVectorLength(
                        onFace[0] - eval[0], onFace[1] - eval[1], onFace[2] - eval[2]);
                    if (faceError > 0.00002) continue;
                    if (!hitbox.HasClearance(eval, requiredClearance)) continue;

                    positions.Add(eval);
                    accepted++;
                    if (positions.Count > 5000)
                        throw new Exception("Сетка-кандидат на параметрической поверхности превышает безопасный предел 5000 позиций до адаптивной фильтрации.");
                }
            }

            string surfaceType = isCone ? "Cone" : (isTorus ? "Torus" : "Blending");
            string rowCountDetails = isCone
                ? "; rowCountX=" + (minimumRowCount == int.MaxValue ? 0 : minimumRowCount).ToString(CultureInfo.InvariantCulture) +
                    ".." + maximumRowCount.ToString(CultureInfo.InvariantCulture)
                : "; countX=" + countX.ToString(CultureInfo.InvariantCulture);
            MyPatternMapperAddin.WriteDiagnosticLog(
                phaseName + " PARAMETRIC GRID: type=" + surfaceType +
                "; candidates=" + candidates.ToString(CultureInfo.InvariantCulture) +
                "; accepted=" + accepted.ToString(CultureInfo.InvariantCulture) +
                "; U-length(mid)=" + (uLength * 1000.0).ToString("F3", CultureInfo.InvariantCulture) +
                " мм; V-length=" + (vLength * 1000.0).ToString("F3", CultureInfo.InvariantCulture) + " мм" +
                rowCountDetails + "; countY=" + countY.ToString(CultureInfo.InvariantCulture) + ".");

            if (isCone)
                MyPatternMapperAddin.WriteDiagnosticLog(phaseName + " CONE UV GRID: rows=" +
                    vSamples.Count.ToString(CultureInfo.InvariantCulture) +
                    "; rowCountX=" + (minimumRowCount == int.MaxValue ? 0 : minimumRowCount).ToString(CultureInfo.InvariantCulture) +
                    ".." + maximumRowCount.ToString(CultureInfo.InvariantCulture) +
                    "; candidates=" + candidates.ToString(CultureInfo.InvariantCulture) +
                    "; accepted=" + accepted.ToString(CultureInfo.InvariantCulture) + ".");

            if (triangularGrid)
                MyPatternMapperAddin.WriteDiagnosticLog(phaseName + " TRIANGULAR PARAMETRIC GRID: vertices=" +
                    accepted.ToString(CultureInfo.InvariantCulture) +
                    "; rows=" + vSamples.Count.ToString(CultureInfo.InvariantCulture) +
                    "; offset=half horizontal pitch; duplicate vertices are not generated.");

            return true;
        }

        internal static void CalculateAutoCounts(IFace2 face, int patternType,
            double spacingXmm, double spacingYmm, out double countX, out double countY)
        {
            countX = 1;
            countY = 1;
            if (face == null || spacingXmm <= 0 || spacingYmm <= 0)
                throw new Exception("Для автоматического заполнения нужны грань и положительные шаги.");

            double[] uv = face.GetUVBounds() as double[];
            if (uv == null || uv.Length < 4)
                throw new Exception("Не удалось получить UV-границы грани для режима Авто.");
            dynamic surface = face.GetSurface();

            // Для скруглений сначала проверяем тороидальную или blend-геометрию.
            // Это выполняется до старого измерения по проекциям от центра.
            if ((patternType == 0 || patternType == 2) &&
                TryCalculateParametricAutoCounts(face, spacingXmm, spacingYmm, out countX, out countY))
                return;
            double uCenter = (uv[0] + uv[1]) * 0.5;
            double vCenter = (uv[2] + uv[3]) * 0.5;
            double[] center = surface.Evaluate(uCenter, vCenter, 1, 1) as double[];
            if (center == null || center.Length < 9)
                throw new Exception("Не удалось вычислить центр грани для режима Авто.");
            double[] closest = face.GetClosestPointOn(center[0], center[1], center[2]) as double[];
            if (closest == null || closest.Length < 5 ||
                MacroVectorLength(closest[0] - center[0], closest[1] - center[1], closest[2] - center[2]) > 0.00001)
                throw new Exception("Центр UV-области находится вне грани; режим Авто не может определить центр раскладки.");

            double[] axisU = MacroTangent(center, true);
            double[] axisV = MacroTangent(center, false);
            double dot = axisU[0] * axisV[0] + axisU[1] * axisV[1] + axisU[2] * axisV[2];
            axisV = MacroNormalize(axisV[0] - dot * axisU[0], axisV[1] - dot * axisU[1], axisV[2] - dot * axisU[2]);

            double maxU = 0.0, maxV = 0.0, maxRadius = 0.0;
            const int samples = 32;
            for (int iu = 0; iu <= samples; iu++)
            {
                double u = uv[0] + (uv[1] - uv[0]) * iu / samples;
                for (int iv = 0; iv <= samples; iv++)
                {
                    double v = uv[2] + (uv[3] - uv[2]) * iv / samples;
                    double[] eval = surface.Evaluate(u, v, 0, 0) as double[];
                    if (eval == null || eval.Length < 3) continue;
                    double[] onFace = face.GetClosestPointOn(eval[0], eval[1], eval[2]) as double[];
                    if (onFace == null || onFace.Length < 5) continue;
                    double error = MacroVectorLength(onFace[0] - eval[0], onFace[1] - eval[1], onFace[2] - eval[2]);
                    if (error > 0.00002) continue;
                    double dx = eval[0] - center[0], dy = eval[1] - center[1], dz = eval[2] - center[2];
                    double projectedU = Math.Abs(dx * axisU[0] + dy * axisU[1] + dz * axisU[2]);
                    double projectedV = Math.Abs(dx * axisV[0] + dy * axisV[1] + dz * axisV[2]);
                    maxU = Math.Max(maxU, projectedU);
                    maxV = Math.Max(maxV, projectedV);
                    maxRadius = Math.Max(maxRadius, Math.Sqrt(projectedU * projectedU + projectedV * projectedV));
                }
            }

            double stepX = spacingXmm * 0.001;
            double stepY = spacingYmm * 0.001;
            if (patternType == 0 || patternType == 2)
            {
                // На цилиндре направление U является угловым. Проекция точек
                // на касательную даёт хорду (примерно 2R), а не длину дуги.
                // Для полной окружности используем C=2*pi*R; для неполной
                // цилиндрической грани — длину дуги R*deltaU.
                bool cylinderHandled = false;
                try
                {
                    if (Convert.ToBoolean(surface.IsCylinder(), CultureInfo.InvariantCulture))
                    {
                        Array cylinderParams = surface.CylinderParams as Array;
                        if (cylinderParams != null && cylinderParams.Length >= 7)
                        {
                            int cp = cylinderParams.GetLowerBound(0);
                            double radius = Convert.ToDouble(cylinderParams.GetValue(cp + 6), CultureInfo.InvariantCulture);
                            double uSpan = Math.Abs(uv[1] - uv[0]);
                            double arcLength = radius * uSpan;
                            double fullCircle = 2.0 * Math.PI * radius;
                            if (radius > 1e-12 && uSpan > 1e-9)
                            {
                                if (uSpan >= 2.0 * Math.PI - 1e-3)
                                    countX = Math.Max(1.0, Math.Floor(fullCircle / stepX));
                                else
                                    countX = Math.Max(1.0, Math.Floor(arcLength / stepX) + 1.0);
                                countY = 2.0 * Math.Ceiling(maxV / stepY) + 1.0;
                                cylinderHandled = true;
                                MyPatternMapperAddin.WriteDiagnosticLog("AUTO CYLINDER: radius=" +
                                    (radius * 1000.0).ToString("F3", CultureInfo.InvariantCulture) +
                                    " мм; U-span=" + uSpan.ToString("F4", CultureInfo.InvariantCulture) +
                                    " рад; countX=" + countX.ToString("F0", CultureInfo.InvariantCulture) +
                                    "; countY=" + countY.ToString("F0", CultureInfo.InvariantCulture) + ".");
                            }
                        }
                    }
                }
                catch { cylinderHandled = false; }

                if (!cylinderHandled)
                {
                    countX = 2.0 * Math.Ceiling(maxU / stepX) + 1.0;
                    countY = 2.0 * Math.Ceiling(maxV / stepY) + 1.0;
                }
                if (countX * countY > 5000)
                    throw new Exception("Автоматическая сетка слишком плотная. Увеличьте шаг X/Y.");
            }
            else
            {
                // countX в круговом режиме хранит угол закручивания; countY — число колец.
                countX = 0;
                countY = Math.Ceiling(maxRadius / stepX);
                if (countY > 100)
                    throw new Exception("Автоматическое круговое заполнение превышает 100 колец. Увеличьте радиальный шаг.");
            }
        }

        // При затухании локальный шаг и размер профиля уменьшаются согласованно.
        // Плотная исходная сетка даёт кандидатов, а FilterFadeAdaptivePlacements
        // оставляет позиции с расстоянием, пропорциональным среднему масштабу
        // соседних элементов. Поэтому исходный зазор тоже затухает, а не остаётся
        // постоянным и не создаёт широких пустых пространств.
        public static double GetFadeAdaptiveDensityFactor(double spacingXmm, double spacingYmm,
            double elementRadiusMm, double minimumFadeScale, double countX, double countY)
        {
            if (minimumFadeScale >= 0.999999 || elementRadiusMm <= 1e-9)
                return 1.0;
            double basePitch = Math.Min(spacingXmm, spacingYmm * 1.1547005383792517);
            // При затухании уменьшается не только радиус профиля, но и локальный
            // шаг сетки. Иначе исходный edgeGap остаётся постоянным и образует
            // большие пустые промежутки вокруг уменьшенных элементов.
            double minimumScale = Math.Max(0.1, Math.Min(1.0, minimumFadeScale));
            double minimumPitch = basePitch * minimumScale;
            if (minimumPitch <= 1e-6 || basePitch <= minimumPitch)
                return 1.0;
            double factor = basePitch / minimumPitch;
            double baseCandidates = Math.Max(1.0, countX) * Math.Max(1.0, countY);
            if (baseCandidates * factor * factor > 5000.0)
                factor = Math.Sqrt(5000.0 / baseCandidates);
            return Math.Max(1.0, Math.Min(6.0, factor));
        }

        public static void FilterFadeAdaptivePlacements(List<double[]> candidates, List<double> scales,
            double spacingXmm, double spacingYmm, double elementRadiusMm,
            out List<double[]> filteredPoints, out List<double> filteredScales)
        {
            filteredPoints = new List<double[]>();
            filteredScales = new List<double>();
            if (candidates == null || scales == null || candidates.Count == 0 || candidates.Count != scales.Count)
                return;

            double basePitch = Math.Min(spacingXmm, spacingYmm * 1.1547005383792517);
            MyPatternMapperAddin.WriteDiagnosticLog(
                "FADE ADAPTIVE SPACING LAW: mode=proportional-pitch; basePitch=" +
                basePitch.ToString("F3", CultureInfo.InvariantCulture) +
                "mm; pairPitch=basePitch*average(localScale); edgeGapAlsoFades=true.");
            // Шаг центров при масштабе 1 равен basePitch. При затухании
            // уменьшаем весь шаг пропорционально среднему масштабу пары,
            // а не сохраняем неизменный edgeGap.
            List<int> order = new List<int>();
            for (int i = 0; i < candidates.Count; i++) order.Add(i);
            order.Sort(delegate (int a, int b) { return scales[b].CompareTo(scales[a]); });

            for (int oi = 0; oi < order.Count; oi++)
            {
                int index = order[oi];
                double[] candidate = candidates[index];
                if (candidate == null || candidate.Length < 3) continue;
                double scale = Math.Max(0.1, Math.Min(1.0, scales[index]));
                bool separated = true;
                for (int j = 0; j < filteredPoints.Count; j++)
                {
                    double[] accepted = filteredPoints[j];
                    double otherScale = filteredScales[j];
                    double dx = candidate[0] - accepted[0];
                    double dy = candidate[1] - accepted[1];
                    double dz = candidate[2] - accepted[2];
                    double distanceMm = Math.Sqrt(dx * dx + dy * dy + dz * dz) * 1000.0;
                    double pairScale = 0.5 * (scale + otherScale);
                    double requiredMm = basePitch * pairScale;
                    if (distanceMm < requiredMm * 0.985)
                    {
                        separated = false;
                        break;
                    }
                }
                if (separated)
                {
                    filteredPoints.Add(candidate);
                    filteredScales.Add(scale);
                    if (filteredPoints.Count >= 500) break;
                }
            }
        }

        private static List<double[]> CalculateMacroPlacements(IFace2 face, int patternType,
            double countX, double countY, double spacingXmm, double spacingYmm,
            double edgeMarginMm, double offsetXmm, double offsetYmm,
            double elementRadiusMm, bool autoMode, out bool faceInSurfaceSense)
        {
            double[] uv = face.GetUVBounds() as double[];
            if (uv == null || uv.Length < 4) throw new Exception("Не удалось получить UV-границы грани.");
            dynamic surface = face.GetSurface();

            faceInSurfaceSense = face.FaceInSurfaceSense();

            if ((patternType == 0 || patternType == 2) && autoMode &&
                Math.Abs(offsetXmm) < 1e-9 && Math.Abs(offsetYmm) < 1e-9)
            {
                List<double[]> parametricPlacements;
                if (TryCalculateParametricPlacements(
                    face, (int)Math.Round(countX), (int)Math.Round(countY),
                    spacingXmm, edgeMarginMm, elementRadiusMm, patternType == 2,
                    out parametricPlacements, "MACRO"))
                    return parametricPlacements;
            }
            double uCenter = (uv[0] + uv[1]) * 0.5;
            double vCenter = (uv[2] + uv[3]) * 0.5;
            double[] centerEval = surface.Evaluate(uCenter, vCenter, 1, 1) as double[];
            if (centerEval == null || centerEval.Length < 9)
                throw new Exception("Не удалось вычислить центральную точку поверхности.");
            double[] centerClosest = face.GetClosestPointOn(centerEval[0], centerEval[1], centerEval[2]) as double[];
            if (centerClosest == null || centerClosest.Length < 5)
                throw new Exception("Не удалось проверить центральную точку на обрезанной грани.");
            if (MacroVectorLength(centerClosest[0] - centerEval[0], centerClosest[1] - centerEval[1],
                centerClosest[2] - centerEval[2]) > 0.00001)
                throw new Exception("Центр UV-области находится вне обрезанной грани.");

            List<double[]> positions = new List<double[]>();
            BoundaryHitbox boundaryHitbox = BoundaryHitbox.Create(
                face, (Math.Max(0.0, edgeMarginMm) + Math.Max(0.0, elementRadiusMm)) * 0.001);
            MyPatternMapperAddin.WriteDiagnosticLog("PLACEMENT INPUT MACRO: faceUV=[" +
                uv[0].ToString("F6", CultureInfo.InvariantCulture) + "," +
                uv[1].ToString("F6", CultureInfo.InvariantCulture) + "," +
                uv[2].ToString("F6", CultureInfo.InvariantCulture) + "," +
                uv[3].ToString("F6", CultureInfo.InvariantCulture) +
                "]; auto=" + autoMode.ToString() + "; patternType=" + patternType.ToString(CultureInfo.InvariantCulture) +
                "; count=" + countX.ToString("F0", CultureInfo.InvariantCulture) + "x" + countY.ToString("F0", CultureInfo.InvariantCulture) +
                "; spacing=" + spacingXmm.ToString("F3", CultureInfo.InvariantCulture) + "x" + spacingYmm.ToString("F3", CultureInfo.InvariantCulture) +
                " мм; margin=" + edgeMarginMm.ToString("F3", CultureInfo.InvariantCulture) +
                " мм; elementRadius=" + elementRadiusMm.ToString("F3", CultureInfo.InvariantCulture) +
                " мм; boundarySamples=" + boundaryHitbox.SampleCount.ToString(CultureInfo.InvariantCulture) + ".");
            double stepX = spacingXmm * 0.001;
            double stepY = spacingYmm * 0.001;

            if (patternType == 0 || patternType == 2)
            {
                bool triangularGrid = patternType == 2;
                double[] axisU = MacroTangent(centerEval, true);
                double[] axisV = MacroTangent(centerEval, false);
                double dot = axisU[0] * axisV[0] + axisU[1] * axisV[1] + axisU[2] * axisV[2];
                axisV = MacroNormalize(axisV[0] - dot * axisU[0], axisV[1] - dot * axisU[1], axisV[2] - dot * axisU[2]);

                if (Math.Abs(offsetYmm) > 1e-9)
                {
                    double[] shiftedY = MacroTryWalk(face, surface, centerEval, axisV, offsetYmm * 0.001);
                    if (shiftedY == null) return positions;
                    centerEval = shiftedY;
                }
                if (Math.Abs(offsetXmm) > 1e-9)
                {
                    double[] shiftedU = MacroTangent(centerEval, true);
                    double[] shiftedX = MacroTryWalk(face, surface, centerEval, shiftedU, offsetXmm * 0.001);
                    if (shiftedX == null) return positions;
                    centerEval = shiftedX;
                }
                axisU = MacroTangent(centerEval, true);
                axisV = MacroTangent(centerEval, false);
                dot = axisU[0] * axisV[0] + axisU[1] * axisV[1] + axisU[2] * axisV[2];
                axisV = MacroNormalize(axisV[0] - dot * axisU[0], axisV[1] - dot * axisU[1], axisV[2] - dot * axisU[2]);

                int nx = (int)Math.Round(countX), ny = (int)Math.Round(countY);
                try
                {
                    if (autoMode && Convert.ToBoolean(surface.IsCylinder(), CultureInfo.InvariantCulture))
                    {
                        Array cylinderParams = surface.CylinderParams as Array;
                        if (cylinderParams != null && cylinderParams.Length >= 7)
                        {
                            int cp = cylinderParams.GetLowerBound(0);
                            double cylinderRadius = Convert.ToDouble(cylinderParams.GetValue(cp + 6), CultureInfo.InvariantCulture);
                            double uSpan = Math.Abs(uv[1] - uv[0]);
                            if (uSpan >= 2.0 * Math.PI - 1e-3 && cylinderRadius > 1e-12 && nx > 0)
                                stepX = (2.0 * Math.PI * cylinderRadius) / nx;
                        }
                    }
                }
                catch { }

                // Для полной цилиндрической грани раскладываем позиции напрямую
                // в UV: это позволяет пройти весь период U, включая область шва.
                if (autoMode && nx > 0 && ny > 0 &&
                    Math.Abs(offsetXmm) < 1e-9 && Math.Abs(offsetYmm) < 1e-9)
                {
                    try
                    {
                        if (Convert.ToBoolean(surface.IsCylinder(), CultureInfo.InvariantCulture))
                        {
                            double cylinderUSpan = Math.Abs(uv[1] - uv[0]);
                            if (cylinderUSpan >= 2.0 * Math.PI - 1e-3)
                            {
                                double[] centerUv = face.GetClosestPointOn(
                                    centerEval[0], centerEval[1], centerEval[2]) as double[];
                                double vMetric = MacroVectorLength(
                                    centerEval[6], centerEval[7], centerEval[8]);
                                if (centerUv != null && centerUv.Length >= 5 && vMetric > 1e-12)
                                {
                                    double uCenterOnFace = centerUv[3];
                                    double vCenterOnFace = centerUv[4];
                                    double uStep = cylinderUSpan / nx;

                                    // Та же гексагональная схема, что и в предпросмотре:
                                    // один общий расчёт фактического шага по окружности,
                                    // половинное смещение соседнего ряда и осевой шаг 0.866.
                                    double uMetric = MacroVectorLength(centerEval[3], centerEval[4], centerEval[5]);
                                    double circumferenceMm = cylinderUSpan * uMetric * 1000.0;
                                    double circumferentialPitchMm = circumferenceMm / nx;
                                    double hexRowPitchMm = circumferentialPitchMm * 0.8660254037844386;
                                    double cylinderAxialLengthMm = Math.Abs(uv[3] - uv[2]) * vMetric * 1000.0;
                                    int hexRowCount = Math.Max(1, (int)Math.Floor(cylinderAxialLengthMm / Math.Max(0.001, hexRowPitchMm)) + 1);
                                    int accepted = 0;
                                    for (int row = 0; row < hexRowCount; row++)
                                    {
                                        double rowDistance = (row - (hexRowCount - 1) * 0.5) * hexRowPitchMm * 0.001;
                                        double v = vCenterOnFace + rowDistance / vMetric;
                                        double rowPhase = (row % 2 == 1) ? 0.5 * uStep : 0.0;
                                        for (int column = 0; column < nx; column++)
                                        {
                                            double u = uCenterOnFace + (column - (nx - 1) * 0.5) * uStep + rowPhase;
                                            double[] pointEval = surface.Evaluate(u, v, 1, 1) as double[];
                                            if (pointEval == null || pointEval.Length < 9) continue;

                                            double[] onFace = face.GetClosestPointOn(
                                                pointEval[0], pointEval[1], pointEval[2]) as double[];
                                            if (onFace == null || onFace.Length < 5) continue;
                                            double faceError = MacroVectorLength(
                                                onFace[0] - pointEval[0],
                                                onFace[1] - pointEval[1],
                                                onFace[2] - pointEval[2]);
                                            if (faceError > 0.00002) continue;
                                            if (!MacroHasBoundaryClearance(
                                                boundaryHitbox, pointEval, edgeMarginMm, elementRadiusMm)) continue;
                                            positions.Add(pointEval);
                                            accepted++;
                                            if (positions.Count > 5000)
                                                throw new Exception("Цилиндрическая сетка-кандидат превышает безопасный предел 5000 позиций до адаптивной фильтрации.");
                                        }
                                    }

                                    MyPatternMapperAddin.WriteDiagnosticLog(
                                        "CYLINDER HEX UV MACRO: candidates=" +
                                        (nx * hexRowCount).ToString(CultureInfo.InvariantCulture) +
                                        "; accepted=" + accepted.ToString(CultureInfo.InvariantCulture) +
                                        "; rows=" + hexRowCount.ToString(CultureInfo.InvariantCulture) +
                                        "; circumferencePitch=" + circumferentialPitchMm.ToString("F3", CultureInfo.InvariantCulture) +
                                        " мм; axialPitch=" + hexRowPitchMm.ToString("F3", CultureInfo.InvariantCulture) +
                                        " мм; stagger=half-step; U-span=" + cylinderUSpan.ToString("F4", CultureInfo.InvariantCulture) +
                                        " rad; V-metric=" + vMetric.ToString("F6", CultureInfo.InvariantCulture) + ".");
                                    return positions;
                                }
                            }
                        }
                    }
                    catch (Exception ex)
                    {
                        MyPatternMapperAddin.WriteDiagnosticLog(
                            "CYLINDER UV MACRO FALLBACK: " + ex.Message);
                        if (positions.Count > 0) throw;
                    }
                }

                int macroCandidates = 0, macroRowsRejected = 0;
                int macroWalkRejected = 0, macroBoundaryRejected = 0;
                double macroMinBoundaryMm = double.MaxValue, macroMaxBoundaryMm = 0.0;
                double macroRequiredClearanceMm = Math.Max(0.0, edgeMarginMm) + Math.Max(0.0, elementRadiusMm);
                for (int row = 0; row < ny; row++)
                {
                    double offsetY = (row - (ny - 1) * 0.5) * stepY;
                    double[] rowStart = MacroTryWalk(face, surface, centerEval, axisV, offsetY);
                    if (rowStart == null) { macroRowsRejected++; continue; }
                    double[] rowDirection = MacroTangent(rowStart, true);
                    double rowStagger = triangularGrid && ny > 1
                        ? ((row % 2 == 0) ? -0.25 : 0.25) * stepX
                        : 0.0;
                    for (int column = 0; column < nx; column++)
                    {
                        macroCandidates++;
                        double offsetX = (column - (nx - 1) * 0.5) * stepX + rowStagger;
                        double[] point = MacroTryWalk(face, surface, rowStart, rowDirection, offsetX);
                        if (point == null) { macroWalkRejected++; continue; }
                        double boundaryDistanceMm = boundaryHitbox.GetMinimumDistanceMm(point);
                        if (!double.IsNaN(boundaryDistanceMm))
                        {
                            macroMinBoundaryMm = Math.Min(macroMinBoundaryMm, boundaryDistanceMm);
                            macroMaxBoundaryMm = Math.Max(macroMaxBoundaryMm, boundaryDistanceMm);
                        }
                        if (!MacroHasBoundaryClearance(boundaryHitbox, point, edgeMarginMm, elementRadiusMm))
                        { macroBoundaryRejected++; continue; }
                        positions.Add(point);
                        if (positions.Count > 5000) throw new Exception("Сетка-кандидат превышает безопасный предел 5000 позиций до адаптивной фильтрации.");
                    }
                }
                MyPatternMapperAddin.WriteDiagnosticLog("PLACEMENT DIAGNOSTIC MACRO: candidates=" +
                    macroCandidates.ToString(CultureInfo.InvariantCulture) +
                    "; accepted=" + positions.Count.ToString(CultureInfo.InvariantCulture) +
                    "; rowWalkRejected=" + macroRowsRejected.ToString(CultureInfo.InvariantCulture) +
                    "; pointWalkRejected=" + macroWalkRejected.ToString(CultureInfo.InvariantCulture) +
                    "; boundaryRejected=" + macroBoundaryRejected.ToString(CultureInfo.InvariantCulture) +
                    "; requiredClearance=" + macroRequiredClearanceMm.ToString("F3", CultureInfo.InvariantCulture) +
                    " мм; minBoundaryDistance=" + (macroMinBoundaryMm == double.MaxValue ? "n/a" : macroMinBoundaryMm.ToString("F3", CultureInfo.InvariantCulture)) +
                    " мм; maxBoundaryDistance=" + macroMaxBoundaryMm.ToString("F3", CultureInfo.InvariantCulture) +
                    " мм; boundarySamples=" + boundaryHitbox.SampleCount.ToString(CultureInfo.InvariantCulture) +
                    "; maxSampleArc=" + boundaryHitbox.MaxSampleArcLengthMm.ToString("F4", CultureInfo.InvariantCulture) + " мм.");
            }
            else
            {
                double[] axisU = MacroTangent(centerEval, true);
                double[] axisV = MacroTangent(centerEval, false);
                double dot = axisU[0] * axisV[0] + axisU[1] * axisV[1] + axisU[2] * axisV[2];
                axisV = MacroNormalize(axisV[0] - dot * axisU[0], axisV[1] - dot * axisU[1], axisV[2] - dot * axisU[2]);

                if (Math.Abs(offsetYmm) > 1e-9)
                {
                    double[] shiftedY = MacroTryWalk(face, surface, centerEval, axisV, offsetYmm * 0.001);
                    if (shiftedY == null) return positions;
                    centerEval = shiftedY;
                }
                if (Math.Abs(offsetXmm) > 1e-9)
                {
                    double[] shiftedU = MacroTangent(centerEval, true);
                    double[] shiftedX = MacroTryWalk(face, surface, centerEval, shiftedU, offsetXmm * 0.001);
                    if (shiftedX == null) return positions;
                    centerEval = shiftedX;
                }
                axisU = MacroTangent(centerEval, true);
                axisV = MacroTangent(centerEval, false);
                dot = axisU[0] * axisV[0] + axisU[1] * axisV[1] + axisU[2] * axisV[2];
                axisV = MacroNormalize(axisV[0] - dot * axisU[0], axisV[1] - dot * axisU[1], axisV[2] - dot * axisU[2]);
                if (MacroHasBoundaryClearance(boundaryHitbox, centerEval, edgeMarginMm, elementRadiusMm)) positions.Add(centerEval);
                int rings = (int)Math.Round(countY);
                for (int ring = 1; ring <= rings; ring++)
                {
                    double radius = ring * stepX;
                    int inRing = Math.Max(6, (int)Math.Round((2.0 * Math.PI * radius) / stepY));
                    double angularStep = 2.0 * Math.PI / inRing;
                    double stagger = (ring % 2 == 0) ? angularStep * 0.5 : 0.0;
                    double twist = ring * countX * Math.PI / 180.0;
                    for (int i = 0; i < inRing; i++)
                    {
                        double angle = i * angularStep + stagger + twist;
                        double[] direction = MacroNormalize(axisU[0] * Math.Cos(angle) + axisV[0] * Math.Sin(angle),
                            axisU[1] * Math.Cos(angle) + axisV[1] * Math.Sin(angle),
                            axisU[2] * Math.Cos(angle) + axisV[2] * Math.Sin(angle));
                        double[] point = MacroTryWalk(face, surface, centerEval, direction, radius);
                        if (point != null && MacroHasBoundaryClearance(boundaryHitbox, point, edgeMarginMm, elementRadiusMm))
                        {
                            positions.Add(point);
                            if (positions.Count > 100) throw new Exception("Круговой массив превышает ограничение 100 элементов.");
                        }
                    }
                }
            }
            return positions;
        }

        private static Body2 BuildPatternBody(object app, Body2 sourceBody, List<SurfacePatternPlacement> placements,
            double depthMeters, int operationType, int elementShapeType, double elementScale, double elementRotationDeg, string sketchGeometry,
            double anchorXmm, double anchorYmm)
        {
            ISldWorks swApp = app as ISldWorks;
            if (swApp == null) throw new Exception("Аргумент app в Regenerate не поддерживает ISldWorks.");
            Modeler modeler = swApp.IGetModeler();
            if (modeler == null) throw new Exception("ISldWorks.IGetModeler вернул null.");
            if (operationType != 0 && operationType != 1)
                throw new Exception("BuildPatternBody получил неизвестный тип операции: " + operationType + ".");

            Body2 resultBody = sourceBody.Copy() as Body2;
            if (resultBody == null) throw new Exception("Не удалось скопировать исходное тело.");
            bool isCut = operationType == 1;
            int bodyOperation = isCut
                ? (int)swBodyOperationType_e.SWBODYCUT
                : (int)swBodyOperationType_e.SWBODYADD;
            string operationLabel = isCut ? "вырезание" : "объединение";

            MyPatternMapperAddin.WriteDiagnosticLog("MACRO BOOLEAN: операция=" + operationLabel +
                "; инструмент=профиль «" + SketchProfileBuilder.GetShapeCaption(elementShapeType) + "»; scale=" +
                elementScale.ToString("F4", CultureInfo.InvariantCulture) +
                "; depth=" + (depthMeters * 1000.0).ToString("F3", CultureInfo.InvariantCulture) + " мм.");

            for (int i = 0; i < placements.Count; i++)
            {
                double[] eval = placements[i].SurfaceEval;
                // Для выдавливания профиль начинается с небольшим перекрытием
                // внутри детали и вытягивается наружу. Для выреза направление
                // обратное: профиль начинается снаружи и вытягивается внутрь.
                double effectiveElementScale = elementScale * placements[i].LocalScale;
                Body2 toolBody = SketchProfileBuilder.CreateExtrudedToolBody(
                    swApp, modeler, eval, placements[i].FaceInSurfaceSense,
                    depthMeters, isCut, elementShapeType, effectiveElementScale, elementRotationDeg, sketchGeometry, i + 1, anchorXmm, anchorYmm);
                MyPatternMapperAddin.WriteDiagnosticLog("FADE GEOMETRY APPLY: element=" +
                    (i + 1).ToString(CultureInfo.InvariantCulture) +
                    "; baseScale=" + elementScale.ToString("F4", CultureInfo.InvariantCulture) +
                    "; localScale=" + placements[i].LocalScale.ToString("F4", CultureInfo.InvariantCulture) +
                    "; effectiveScale=" + effectiveElementScale.ToString("F4", CultureInfo.InvariantCulture) + ".");
                if (toolBody == null)
                    throw new Exception("Не удалось создать инструментальное тело из профиля №" + (i + 1) + ".");

                int errorCode = 0;
                object operationResult = resultBody.Operations2(bodyOperation, toolBody, out errorCode);
                if (errorCode != 0)
                {
                    string errorName = Enum.IsDefined(typeof(swBodyOperationError_e), errorCode)
                        ? ((swBodyOperationError_e)errorCode).ToString()
                        : "неизвестная ошибка";
                    throw new Exception("Operations2 (" + operationLabel + ") для элемента №" + (i + 1) +
                        " завершился с кодом " + errorCode + " (" + errorName + "). " +
                        (isCut
                            ? "Возможно, инструмент не пересекает материал на этой позиции или глубина/направление выреза неверны."
                            : "Проверьте пересечение инструментального тела с исходной деталью."));
                }

                Array resultArray = operationResult as Array;
                if (resultArray == null || resultArray.Length != 1)
                {
                    string resultCount = resultArray == null
                        ? "null"
                        : resultArray.Length.ToString(CultureInfo.InvariantCulture);
                    throw new Exception("Операция " + operationLabel + " элемента №" + (i + 1) + " вернула " + resultCount +
                        " тел вместо одного. Для текущей версии Macro Feature результат должен оставаться одним твёрдым телом.");
                }
                resultBody = resultArray.GetValue(resultArray.GetLowerBound(0)) as Body2;
                if (resultBody == null)
                    throw new Exception("Результат операции " + operationLabel + " №" + (i + 1) + " не является Body2.");

                if ((i + 1) % 10 == 0 || i == placements.Count - 1)
                    MyPatternMapperAddin.WriteDiagnosticLog("Macro Feature Regenerate: " + operationLabel + " элементов " +
                        (i + 1) + "/" + placements.Count + ".");
            }

            MyPatternMapperAddin.WriteDiagnosticLog("MACRO BOOLEAN: успешно завершено " + operationLabel +
                " для " + placements.Count + " элементов.");
            return resultBody;
        }

        private static Body2 BuildSingleTestCylinder(
            object app, Body2 sourceBody, IFace2 face, double depthMeters, double radiusMeters)
        {
            double[] uv = face.GetUVBounds() as double[];
            if (uv == null || uv.Length < 4)
                throw new Exception("Не удалось получить UV-границы выбранной грани.");

            dynamic surface = face.GetSurface();
            double u = (uv[0] + uv[1]) * 0.5;
            double v = (uv[2] + uv[3]) * 0.5;
            double[] eval = surface.Evaluate(u, v, 1, 1) as double[];
            if (eval == null || eval.Length < 9)
                throw new Exception("Не удалось вычислить центральную точку выбранной поверхности.");

            double[] closest = face.GetClosestPointOn(eval[0], eval[1], eval[2]) as double[];
            if (closest == null || closest.Length < 5)
                throw new Exception("Не удалось проверить центральную точку на выбранной грани.");
            double centerError = Math.Sqrt(
                Math.Pow(closest[0] - eval[0], 2) +
                Math.Pow(closest[1] - eval[1], 2) +
                Math.Pow(closest[2] - eval[2], 2));
            if (centerError > 0.00001)
                throw new Exception("Центр UV-области находится вне обрезанной грани. Выберите другую грань.");

            double nx = eval[4] * eval[8] - eval[5] * eval[7];
            double ny = eval[5] * eval[6] - eval[3] * eval[8];
            double nz = eval[3] * eval[7] - eval[4] * eval[6];
            double normalLength = Math.Sqrt(nx * nx + ny * ny + nz * nz);
            if (normalLength < 1e-12) throw new Exception("Не удалось вычислить нормаль грани.");
            nx /= normalLength; ny /= normalLength; nz /= normalLength;
            if (face.FaceInSurfaceSense()) { nx = -nx; ny = -ny; nz = -nz; }

            const double overlap = 0.00025;
            double[] cylinderData = new double[]
            {
                eval[0] - nx * overlap,
                eval[1] - ny * overlap,
                eval[2] - nz * overlap,
                nx, ny, nz,
                radiusMeters,
                depthMeters + overlap
            };

            // В callback Macro Feature аргумент app приходит как COM object.
            // Не используем dynamic: позднее связывание GetModeler на этом IDispatch
            // завершалось TYPE_E_ELEMENTNOTFOUND. Получаем типизированный ISldWorks
            // и IModeler через раннее связывание.
            ISldWorks swApp = app as ISldWorks;
            if (swApp == null)
                throw new Exception("Аргумент app в Regenerate не поддерживает ISldWorks.");

            Modeler modeler = swApp.IGetModeler();
            if (modeler == null)
                throw new Exception("ISldWorks.IGetModeler вернул null.");

            // ICreateBodyFromCyl2 возвращает Body2 напрямую и не использует IDispatch.
            Body2 toolBody = modeler.ICreateBodyFromCyl2(ref cylinderData[0]);
            if (toolBody == null)
                throw new Exception("IModeler.ICreateBodyFromCyl2 вернул null для тестового цилиндра.");

            // Operations2 работает только с временными телами и инвалидирует оба входа.
            // Поэтому исходное edit-body предварительно копируется.
            Body2 targetCopy = sourceBody.Copy() as Body2;
            if (targetCopy == null) throw new Exception("Не удалось скопировать исходное тело для булевой операции.");

            int errorCode = 0;
            object operationResult = targetCopy.Operations2(
                (int)swBodyOperationType_e.SWBODYADD,
                toolBody,
                out errorCode);

            if (errorCode != 0)
                throw new Exception("IBody2.Operations2 завершился с кодом " + errorCode + ".");

            Array resultBodies = operationResult as Array;
            if (resultBodies == null || resultBodies.Length != 1)
                throw new Exception("Булево объединение должно вернуть одно тело; получено: " +
                    (resultBodies == null ? "null" : resultBodies.Length.ToString()) + ". Проверьте, пересекается ли тестовый цилиндр с исходным телом.");

            Body2 resultBody = resultBodies.GetValue(0) as Body2;
            if (resultBody == null) throw new Exception("Operations2 вернул объект, который не является Body2.");
            return resultBody;
        }

        private static void AssignMissingEntityIds(MacroFeatureData macroData, Body2 body)
        {
            object facesObject = null;
            object edgesObject = null;
            macroData.GetEntitiesNeedUserId(body, out facesObject, out edgesObject);

            Array faceArray = facesObject as Array;
            if (faceArray != null)
            {
                List<KeyValuePair<string, Face2>> faces = new List<KeyValuePair<string, Face2>>();
                foreach (object item in faceArray)
                {
                    // Для геометрического ключа используем IFace2, а для вызова
                    // SetFaceUserId — Face2, как требует сигнатура interop 2022.
                    IFace2 faceGeometry = item as IFace2;
                    Face2 faceForId = item as Face2;
                    if (faceGeometry != null && faceForId != null)
                        faces.Add(new KeyValuePair<string, Face2>(FaceStableKey(faceGeometry), faceForId));
                    else if (item != null)
                        MyPatternMapperAddin.WriteDiagnosticLog("GetEntitiesNeedUserId: объект грани не удалось привести одновременно к IFace2 и Face2. Runtime type=" + item.GetType().FullName + ".");
                }
                faces.Sort(delegate (KeyValuePair<string, Face2> a, KeyValuePair<string, Face2> b)
                {
                    return String.CompareOrdinal(a.Key, b.Key);
                });
                for (int i = 0; i < faces.Count; i++)
                {
                    bool ok = macroData.SetFaceUserId(faces[i].Value, i + 1, 0);
                    if (!ok) throw new Exception("Не удалось назначить устойчивый ID одной из новых граней.");
                }
            }

            Array edgeArray = edgesObject as Array;
            if (edgeArray != null)
            {
                List<KeyValuePair<string, Edge>> edges = new List<KeyValuePair<string, Edge>>();
                foreach (object item in edgeArray)
                {
                    // SetEdgeUserId в interop SOLIDWORKS 2022 принимает Edge.
                    Edge edgeForId = item as Edge;
                    if (edgeForId != null)
                        edges.Add(new KeyValuePair<string, Edge>(EdgeStableKey(item), edgeForId));
                    else if (item != null)
                        MyPatternMapperAddin.WriteDiagnosticLog("GetEntitiesNeedUserId: объект ребра не удалось привести к Edge. Runtime type=" + item.GetType().FullName + ".");
                }
                edges.Sort(delegate (KeyValuePair<string, Edge> a, KeyValuePair<string, Edge> b)
                {
                    return String.CompareOrdinal(a.Key, b.Key);
                });
                for (int i = 0; i < edges.Count; i++)
                {
                    bool ok = macroData.SetEdgeUserId(edges[i].Value, i + 1, 0);
                    if (!ok) throw new Exception("Не удалось назначить устойчивый ID одного из новых рёбер.");
                }
            }
        }

        private static string FaceStableKey(IFace2 face)
        {
            double[] box = face.GetBox() as double[];
            double area = face.GetArea();
            if (box == null || box.Length < 6)
                return area.ToString("R", CultureInfo.InvariantCulture);
            return String.Format(CultureInfo.InvariantCulture,
                "{0:R}|{1:R}|{2:R}|{3:R}|{4:R}|{5:R}|{6:R}",
                area, box[0], box[1], box[2], box[3], box[4], box[5]);
        }

        private static string EdgeStableKey(object edgeObject)
        {
            try
            {
                dynamic edge = edgeObject;
                dynamic curve = edge.GetCurve();
                double start = 0.0, end = 0.0;
                bool closed = false, periodic = false;
                if (curve == null || !Convert.ToBoolean(curve.GetEndParams(
                    out start, out end, out closed, out periodic), CultureInfo.InvariantCulture))
                    throw new Exception("GetEndParams не вернул диапазон параметров ребра.");

                double length = Convert.ToDouble(curve.GetLength3(start, end), CultureInfo.InvariantCulture);
                double[] p0 = curve.Evaluate2(start, 0) as double[];
                double[] p1 = curve.Evaluate2(end, 0) as double[];
                double[] pm = curve.Evaluate2((start + end) * 0.5, 0) as double[];
                string points = FormatPoint(p0) + "|" + FormatPoint(pm) + "|" + FormatPoint(p1);
                string reverse = FormatPoint(p1) + "|" + FormatPoint(pm) + "|" + FormatPoint(p0);
                if (String.CompareOrdinal(reverse, points) < 0) points = reverse;
                return length.ToString("R", CultureInfo.InvariantCulture) + "|" + points;
            }
            catch (Exception ex)
            {
                // Не назначаем случайные ID: SOLIDWORKS требует, чтобы один и тот же
                // геометрический объект получал один и тот же ID при каждом перестроении.
                throw new Exception("Не удалось построить устойчивый ключ нового ребра: " + ex.Message);
            }
        }

        private static string FormatPoint(double[] point)
        {
            if (point == null || point.Length < 3) return "0|0|0";
            return String.Format(CultureInfo.InvariantCulture, "{0:R},{1:R},{2:R}", point[0], point[1], point[2]);
        }
    }

}

// -----------------------------------------------------------------------------
// 2D editor for the element profile. The profile is saved in MacroFeatureData.
// The 3D body builder remains cylindrical until custom-profile generation is implemented.
// -----------------------------------------------------------------------------
namespace MyPatternMapper
{
    internal sealed class Sketch2DEntity
    {
        public string Kind;
        public List<PointF> Points = new List<PointF>();
        public string Text = String.Empty;
        public bool Construction;
        public bool HasDrivingLength;
        public float DrivingLength;
        // Persistent Contour Engine endpoint references. Zero means unassigned.
        public int StartNodeId;
        public int EndNodeId;

        public Sketch2DEntity Clone()
        {
            Sketch2DEntity clone = new Sketch2DEntity();
            clone.Kind = Kind;
            clone.Text = Text;
            clone.Construction = Construction;
            clone.HasDrivingLength = HasDrivingLength;
            clone.DrivingLength = DrivingLength;
            clone.StartNodeId = StartNodeId;
            clone.EndNodeId = EndNodeId;
            for (int i = 0; i < Points.Count; i++)
                clone.Points.Add(new PointF(Points[i].X, Points[i].Y));
            return clone;
        }
    }

    // -------------------------------------------------------------------------
    // AnalyticTrimKernel
    // Splits model entities by normalized curve parameters. Conics remain conics;
    // spline fragments retain the original control polygon and only change their
    // visible parameter interval. Tessellation is never promoted to model geometry.
    // -------------------------------------------------------------------------
    internal static class AnalyticTrimKernel
    {
        private const string SplineTrimTag = "@TRIM_SPLINE@";

        public static List<Sketch2DEntity> SplitAtParameters(Sketch2DEntity source,
            IList<double> cutParameters)
        {
            List<Sketch2DEntity> result = new List<Sketch2DEntity>();
            if (source == null || source.Points == null || cutParameters == null || cutParameters.Count == 0)
                return result;

            List<double> cuts = new List<double>();
            for (int i = 0; i < cutParameters.Count; i++)
            {
                double t = Math.Max(0.0, Math.Min(1.0, cutParameters[i]));
                if (cuts.Count == 0 || Math.Abs(t - cuts[cuts.Count - 1]) > 1e-7) cuts.Add(t);
            }
            if (cuts.Count == 0) return result;

            if (source.Kind == "spline")
            {
                double baseStart, baseEnd;
                GetSplineRange(source, out baseStart, out baseEnd);
                List<double> bounds = new List<double>(); bounds.Add(0.0);
                bounds.AddRange(cuts); bounds.Add(1.0);
                for (int i = 0; i + 1 < bounds.Count; i++)
                {
                    if (bounds[i + 1] - bounds[i] <= 1e-8) continue;
                    Sketch2DEntity part = source.Clone();
                    part.Text = EncodeSplineRange(baseStart + (baseEnd - baseStart) * bounds[i],
                        baseStart + (baseEnd - baseStart) * bounds[i + 1]);
                    part.StartNodeId = 0; part.EndNodeId = 0;
                    result.Add(part);
                }
                return result;
            }

            bool closed = source.Kind == "circle" || source.Kind == "ellipse";
            bool circular = source.Kind == "circle" || source.Kind == "arc";
            bool elliptical = source.Kind == "ellipse" || source.Kind == "ellipseArc";
            if (!circular && !elliptical) return result;
            if ((circular && source.Points.Count < (source.Kind == "circle" ? 2 : 3)) ||
                (elliptical && source.Points.Count < (source.Kind == "ellipse" ? 3 : 5))) return result;

            List<double> bounds2 = new List<double>();
            if (!closed) bounds2.Add(0.0);
            bounds2.AddRange(cuts);
            if (!closed) bounds2.Add(1.0);
            else bounds2.Add(cuts[0] + 1.0);

            for (int i = 0; i + 1 < bounds2.Count; i++)
            {
                double a = bounds2[i], b = bounds2[i + 1];
                if (b - a <= 1e-7) continue;
                PointF start = Evaluate(source, Wrap01(a));
                PointF end = Evaluate(source, Wrap01(b));
                Sketch2DEntity part;
                if (circular)
                    part = new Sketch2DEntity
                    {
                        Kind = "arc",
                        Construction = source.Construction,
                        Points = new List<PointF> { source.Points[0], start, end }
                    };
                else
                    part = new Sketch2DEntity
                    {
                        Kind = "ellipseArc",
                        Construction = source.Construction,
                        Points = new List<PointF> { source.Points[0], source.Points[1], source.Points[2], start, end }
                    };
                result.Add(part);
            }
            return result;
        }

        private static double Wrap01(double t)
        { t = t % 1.0; return t < 0.0 ? t + 1.0 : t; }

        private static void GetSplineRange(Sketch2DEntity e, out double a, out double b)
        {
            a = 0.0; b = e == null || e.Points == null ? 0.0 : Math.Max(0, e.Points.Count - 1);
            if (e == null || String.IsNullOrEmpty(e.Text) || !e.Text.StartsWith(SplineTrimTag + "|", StringComparison.Ordinal)) return;
            string[] f = e.Text.Split('|'); double x, y;
            if (f.Length == 3 && Double.TryParse(f[1], NumberStyles.Float, CultureInfo.InvariantCulture, out x) &&
                Double.TryParse(f[2], NumberStyles.Float, CultureInfo.InvariantCulture, out y) && y - x > 1e-9)
            { a = Math.Max(0, Math.Min(b, x)); b = Math.Max(a, Math.Min(Math.Max(0, e.Points.Count - 1), y)); }
        }

        private static string EncodeSplineRange(double a, double b)
        { return SplineTrimTag + "|" + a.ToString("R", CultureInfo.InvariantCulture) + "|" + b.ToString("R", CultureInfo.InvariantCulture); }

        private static PointF Evaluate(Sketch2DEntity e, double t)
        {
            if (e.Kind == "circle" || e.Kind == "arc")
            {
                PointF c = e.Points[0], p = e.Kind == "circle" ? e.Points[1] : e.Points[1], q = e.Kind == "circle" ? e.Points[1] : e.Points[2];
                double r = Math.Sqrt((p.X - c.X) * (p.X - c.X) + (p.Y - c.Y) * (p.Y - c.Y));
                double a0 = Math.Atan2(p.Y - c.Y, p.X - c.X), sweep = 2 * Math.PI;
                if (e.Kind == "arc") { double a1 = Math.Atan2(q.Y - c.Y, q.X - c.X); sweep = a1 - a0; while (sweep < 0) sweep += 2 * Math.PI; }
                double a = a0 + sweep * t;
                return new PointF((float)(c.X + r * Math.Cos(a)), (float)(c.Y + r * Math.Sin(a)));
            }
            PointF center = e.Points[0], up = e.Kind == "ellipse" ? e.Points[1] : e.Points[1], vp = e.Kind == "ellipse" ? e.Points[2] : e.Points[2];
            double ux = up.X - center.X, uy = up.Y - center.Y, vx = vp.X - center.X, vy = vp.Y - center.Y;
            double start = 0.0, sweep2 = 2 * Math.PI;
            if (e.Kind == "ellipseArc")
            {
                double det = ux * vy - uy * vx;
                Func<PointF, double> param = delegate (PointF z) { double x = z.X - center.X, y = z.Y - center.Y; return Math.Atan2((ux * y - uy * x) / det, (x * vy - y * vx) / det); };
                start = param(e.Points[3]); sweep2 = param(e.Points[4]) - start;
                if (det >= 0) { while (sweep2 < 0) sweep2 += 2 * Math.PI; } else { while (sweep2 > 0) sweep2 -= 2 * Math.PI; }
            }
            double angle = start + sweep2 * t;
            return new PointF((float)(center.X + ux * Math.Cos(angle) + vx * Math.Sin(angle)),
                (float)(center.Y + uy * Math.Cos(angle) + vy * Math.Sin(angle)));
        }
    }

    // -------------------------------------------------------------------------
    // Contour Engine endpoint graph diagnostic. Iteration 31 adds persistent IDs
    // to entity endpoint data; the legacy coordinate diagnostic remains available.
    // -------------------------------------------------------------------------
    // Persistent endpoint-node model. IDs are stored on entities and serialized.
    // Geometry coordinates are deliberately NOT moved in this iteration: the
    // node graph establishes identity without silently deforming analytic curves.
    internal static class ContourNodeModel
    {
        private sealed class EndpointRef
        {
            public Sketch2DEntity Entity;
            public bool IsStart;
            public PointF Position;
            public int ExistingId;
            public int AssignedId;
        }

        private static int nextNodeId = 1;

        public static void Synchronize(List<Sketch2DEntity> entities, float toleranceMm)
        {
            if (entities == null) return;
            List<EndpointRef> refs = new List<EndpointRef>();
            for (int i = 0; i < entities.Count; i++)
            {
                Sketch2DEntity e = entities[i];
                if (e == null || e.Construction) continue;
                PointF a, b;
                if (!ContourTopologyDiagnostic.TryGetEndpointsForNodeModel(e, out a, out b)) continue;
                refs.Add(new EndpointRef { Entity = e, IsStart = true, Position = a, ExistingId = e.StartNodeId });
                refs.Add(new EndpointRef { Entity = e, IsStart = false, Position = b, ExistingId = e.EndNodeId });
            }

            // Preserve an existing ID when one of the endpoints in a cluster has it.
            // Otherwise allocate a new ID. Endpoint coordinates are only used to
            // discover initial joins and newly created fragments.
            float tol = Math.Max(0.000001f, toleranceMm);
            bool[] assigned = new bool[refs.Count];
            for (int i = 0; i < refs.Count; i++)
            {
                if (assigned[i]) continue;
                List<int> cluster = new List<int>();
                cluster.Add(i); assigned[i] = true;
                for (int j = i + 1; j < refs.Count; j++)
                {
                    if (assigned[j]) continue;
                    float dx = refs[i].Position.X - refs[j].Position.X;
                    float dy = refs[i].Position.Y - refs[j].Position.Y;
                    if (dx * dx + dy * dy <= tol * tol)
                    { cluster.Add(j); assigned[j] = true; }
                }
                int id = 0;
                for (int c = 0; c < cluster.Count; c++)
                    if (refs[cluster[c]].ExistingId > 0) { id = refs[cluster[c]].ExistingId; break; }
                if (id == 0) id = nextNodeId++;
                else if (id >= nextNodeId) nextNodeId = id + 1;
                for (int c = 0; c < cluster.Count; c++) refs[cluster[c]].AssignedId = id;
            }
            for (int i = 0; i < refs.Count; i++)
            {
                if (refs[i].IsStart) refs[i].Entity.StartNodeId = refs[i].AssignedId;
                else refs[i].Entity.EndNodeId = refs[i].AssignedId;
            }
        }

        public static string BuildReport(List<Sketch2DEntity> entities, float toleranceMm)
        {
            Synchronize(entities, toleranceMm);
            Dictionary<int, int> degree = new Dictionary<int, int>();
            int edgeCount = 0, unsupported = 0, closedPrimitives = 0;
            StringBuilder sb = new StringBuilder();
            sb.AppendLine("CONTOUR ENGINE — пересечение аналитических кривых (Iteration 34)");
            sb.AppendLine("--------------------------------------------------");
            sb.AppendLine("Элементов эскиза: " + (entities == null ? 0 : entities.Count));
            if (entities != null)
            {
                for (int i = 0; i < entities.Count; i++)
                {
                    Sketch2DEntity e = entities[i];
                    if (e == null || e.Construction) continue;
                    if ((e.Kind == "circle" && e.Points.Count >= 2) || (e.Kind == "ellipse" && e.Points.Count >= 3))
                    { closedPrimitives++; continue; }
                    PointF a, b;
                    if (!ContourTopologyDiagnostic.TryGetEndpointsForNodeModel(e, out a, out b)) { unsupported++; continue; }
                    edgeCount++;
                    if (!degree.ContainsKey(e.StartNodeId)) degree[e.StartNodeId] = 0;
                    if (!degree.ContainsKey(e.EndNodeId)) degree[e.EndNodeId] = 0;
                    degree[e.StartNodeId]++; degree[e.EndNodeId]++;
                    sb.AppendLine("Элемент " + (i + 1) + " [" + e.Kind + "]: узел " + e.StartNodeId + " -> " + e.EndNodeId);
                }
            }
            int d1 = 0, d2 = 0, db = 0;
            foreach (KeyValuePair<int, int> pair in degree)
            { if (pair.Value == 1) d1++; else if (pair.Value == 2) d2++; else if (pair.Value > 2) db++; }
            sb.AppendLine("Рёбер: " + edgeCount);
            sb.AppendLine("Уникальных постоянных узлов: " + degree.Count);
            sb.AppendLine("Узлов степени 1: " + d1);
            sb.AppendLine("Узлов степени 2: " + d2);
            sb.AppendLine("Узлов с ветвлением: " + db);
            sb.AppendLine("Замкнутых аналитических примитивов: " + closedPrimitives);
            sb.AppendLine("Неподдерживаемых элементов: " + unsupported);
            sb.AppendLine("Допуск первичного связывания: " + toleranceMm.ToString("0.###", CultureInfo.InvariantCulture) + " мм");
            sb.AppendLine();
            sb.AppendLine("Iteration 34: пересечения двух независимых коник уточняются численно по исходным аналитическим параметрам; обе кривые разбиваются на аналитические дуги с общими координатами концов.\r\nID узлов сохраняются в данных элементов.");
            sb.AppendLine("Координаты кривых в этой версии не перемещаются; остаточные геометрические зазоры проверяются отдельно.");
            return sb.ToString();
        }
    }

    internal static class ContourTopologyDiagnostic
    {
        private sealed class Node
        {
            public PointF Position;
            public int Degree;
            public Node(PointF position) { Position = position; }
        }

        private sealed class Edge
        {
            public int A;
            public int B;
            public int EntityIndex;
        }

        public static string BuildReport(List<Sketch2DEntity> entities, float toleranceMm)
        {
            if (entities == null) entities = new List<Sketch2DEntity>();
            List<Node> nodes = new List<Node>();
            List<Edge> edges = new List<Edge>();
            int closedAnalytic = 0;
            int unsupported = 0;
            int construction = 0;

            for (int i = 0; i < entities.Count; i++)
            {
                Sketch2DEntity entity = entities[i];
                if (entity == null) continue;
                if (entity.Construction) { construction++; continue; }

                if ((entity.Kind == "circle" && entity.Points.Count >= 2) ||
                    (entity.Kind == "ellipse" && entity.Points.Count >= 3))
                {
                    closedAnalytic++;
                    continue;
                }

                PointF start, end;
                if (!TryGetEndpointsForNodeModel(entity, out start, out end))
                {
                    unsupported++;
                    continue;
                }

                int a = FindOrCreateNode(nodes, start, toleranceMm);
                int b = FindOrCreateNode(nodes, end, toleranceMm);
                edges.Add(new Edge { A = a, B = b, EntityIndex = i });
                nodes[a].Degree++;
                nodes[b].Degree++;
            }

            int degreeOne = 0, degreeTwo = 0, degreeBranch = 0, zeroLength = 0;
            for (int i = 0; i < nodes.Count; i++)
            {
                if (nodes[i].Degree == 1) degreeOne++;
                else if (nodes[i].Degree == 2) degreeTwo++;
                else if (nodes[i].Degree > 2) degreeBranch++;
            }
            for (int i = 0; i < edges.Count; i++)
                if (edges[i].A == edges[i].B) zeroLength++;

            int components = CountComponents(nodes.Count, edges);
            int closedComponents = 0, openComponents = 0, branchedComponents = 0;
            ClassifyComponents(nodes, edges, out closedComponents, out openComponents, out branchedComponents);

            StringBuilder report = new StringBuilder();
            report.AppendLine("CONTOUR ENGINE — проверка топологии (прототип)");
            report.AppendLine("------------------------------------------------");
            report.AppendLine("Элементов эскиза: " + entities.Count);
            report.AppendLine("Аналитические замкнутые примитивы: " + closedAnalytic);
            report.AppendLine("Рёбер открытых/составных кривых: " + edges.Count);
            report.AppendLine("Узлов после группировки концов: " + nodes.Count);
            report.AppendLine("Компонент связности: " + components);
            report.AppendLine("Замкнутых компонент: " + closedComponents);
            report.AppendLine("Открытых компонент: " + openComponents);
            report.AppendLine("Компонент с ветвлениями: " + branchedComponents);
            report.AppendLine("Узлов степени 1 (свободные концы): " + degreeOne);
            report.AppendLine("Узлов степени 2: " + degreeTwo);
            report.AppendLine("Узлов степени 3 и выше: " + degreeBranch);
            report.AppendLine("Нулевых рёбер: " + zeroLength);
            report.AppendLine("Вспомогательных элементов исключено: " + construction);
            report.AppendLine("Неподдерживаемых типов: " + unsupported);
            report.AppendLine("Допуск группировки: " + toleranceMm.ToString("0.###", CultureInfo.InvariantCulture) + " мм");
            report.AppendLine();
            report.AppendLine("Важно: это диагностическая группировка по координатам, а не ещё общие узлы модели.");
            report.AppendLine("Следующий этап заменит её постоянными ID узлов в данных каждого элемента.");
            return report.ToString();
        }

        private static bool TryGetSplineRangeForTopology(Sketch2DEntity entity, out double start, out double end)
        {
            start = 0.0;
            end = entity == null || entity.Points == null ? 0.0 : Math.Max(0, entity.Points.Count - 1);
            if (entity == null || String.IsNullOrEmpty(entity.Text) ||
                !entity.Text.StartsWith("@TRIM_SPLINE@|", StringComparison.Ordinal)) return false;
            string[] fields = entity.Text.Split('|');
            double a, b;
            if (fields.Length != 3 ||
                !Double.TryParse(fields[1], NumberStyles.Float, CultureInfo.InvariantCulture, out a) ||
                !Double.TryParse(fields[2], NumberStyles.Float, CultureInfo.InvariantCulture, out b) ||
                b - a <= 1e-9) return false;
            start = Math.Max(0.0, Math.Min(end, a));
            end = Math.Max(start, Math.Min(Math.Max(0, entity.Points.Count - 1), b));
            return end - start > 1e-9;
        }

        private static PointF EvaluateSplineForTopology(IList<PointF> control, double parameter)
        {
            if (control == null || control.Count == 0) return PointF.Empty;
            if (control.Count == 1) return control[0];
            parameter = Math.Max(0.0, Math.Min(control.Count - 1.0, parameter));
            int span = Math.Min(control.Count - 2, (int)Math.Floor(parameter));
            double t = parameter - span, t2 = t * t, t3 = t2 * t;
            PointF p0 = control[Math.Max(0, span - 1)], p1 = control[span];
            PointF p2 = control[span + 1], p3 = control[Math.Min(control.Count - 1, span + 2)];
            return new PointF(
                (float)(0.5 * ((2 * p1.X) + (-p0.X + p2.X) * t + (2 * p0.X - 5 * p1.X + 4 * p2.X - p3.X) * t2 + (-p0.X + 3 * p1.X - 3 * p2.X + p3.X) * t3)),
                (float)(0.5 * ((2 * p1.Y) + (-p0.Y + p2.Y) * t + (2 * p0.Y - 5 * p1.Y + 4 * p2.Y - p3.Y) * t2 + (-p0.Y + 3 * p1.Y - 3 * p2.Y + p3.Y) * t3)));
        }

        internal static bool TryGetEndpointsForNodeModel(Sketch2DEntity entity, out PointF start, out PointF end)
        {
            start = end = PointF.Empty;
            if (entity.Points == null || entity.Points.Count < 2) return false;
            if (entity.Kind == "line" || entity.Kind == "chain" || entity.Kind == "polyline" || entity.Kind == "polygon")
            {
                start = entity.Points[0];
                end = entity.Points[entity.Points.Count - 1];
                if (entity.Kind == "polygon" && entity.Points.Count >= 3)
                    end = start;
                return true;
            }
            if (entity.Kind == "ellipseArc" && entity.Points.Count >= 5)
            {
                start = entity.Points[3];
                end = entity.Points[4];
                return true;
            }
            if (entity.Kind == "arc" && entity.Points.Count >= 3)
            {
                start = entity.Points[1];
                end = entity.Points[2];
                return true;
            }
            if (entity.Kind == "spline" && entity.Points.Count >= 2)
            {
                double trimStart, trimEnd;
                if (TryGetSplineRangeForTopology(entity, out trimStart, out trimEnd))
                {
                    start = EvaluateSplineForTopology(entity.Points, trimStart);
                    end = EvaluateSplineForTopology(entity.Points, trimEnd);
                }
                else
                {
                    start = entity.Points[0];
                    end = entity.Points[entity.Points.Count - 1];
                }
                return true;
            }
            return false;
        }

        private static int FindOrCreateNode(List<Node> nodes, PointF point, float tolerance)
        {
            float limit = Math.Max(0.000001f, tolerance);
            for (int i = 0; i < nodes.Count; i++)
            {
                float dx = nodes[i].Position.X - point.X;
                float dy = nodes[i].Position.Y - point.Y;
                if (dx * dx + dy * dy <= limit * limit) return i;
            }
            nodes.Add(new Node(point));
            return nodes.Count - 1;
        }

        private static int CountComponents(int nodeCount, List<Edge> edges)
        {
            bool[] visited = new bool[nodeCount];
            int count = 0;
            for (int i = 0; i < nodeCount; i++)
            {
                if (visited[i]) continue;
                count++;
                Queue<int> queue = new Queue<int>();
                queue.Enqueue(i); visited[i] = true;
                while (queue.Count > 0)
                {
                    int current = queue.Dequeue();
                    for (int e = 0; e < edges.Count; e++)
                    {
                        int next = edges[e].A == current ? edges[e].B : (edges[e].B == current ? edges[e].A : -1);
                        if (next >= 0 && !visited[next]) { visited[next] = true; queue.Enqueue(next); }
                    }
                }
            }
            return count;
        }

        private static void ClassifyComponents(List<Node> nodes, List<Edge> edges,
            out int closed, out int open, out int branched)
        {
            closed = open = branched = 0;
            bool[] visited = new bool[nodes.Count];
            for (int i = 0; i < nodes.Count; i++)
            {
                if (visited[i]) continue;
                Queue<int> queue = new Queue<int>();
                List<int> component = new List<int>();
                queue.Enqueue(i); visited[i] = true;
                while (queue.Count > 0)
                {
                    int current = queue.Dequeue(); component.Add(current);
                    for (int e = 0; e < edges.Count; e++)
                    {
                        int next = edges[e].A == current ? edges[e].B : (edges[e].B == current ? edges[e].A : -1);
                        if (next >= 0 && !visited[next]) { visited[next] = true; queue.Enqueue(next); }
                    }
                }
                bool hasBranch = false, hasOpenEnd = false;
                for (int n = 0; n < component.Count; n++)
                {
                    int degree = nodes[component[n]].Degree;
                    if (degree > 2) hasBranch = true;
                    if (degree == 1) hasOpenEnd = true;
                }
                if (hasBranch) branched++;
                else if (hasOpenEnd) open++;
                else closed++;
            }
        }
    }

    internal static class SketchGeometryCodec
    {
        private const string HeaderV1 = "MYPATTERNMAPPER_SKETCH_V1";
        private const string HeaderV2 = "MYPATTERNMAPPER_SKETCH_V2";
        private const string HeaderV3 = "MYPATTERNMAPPER_SKETCH_V3";
        private const string HeaderV4 = "MYPATTERNMAPPER_SKETCH_V4";

        public static string Serialize(List<Sketch2DEntity> entities)
        {
            if (entities == null) entities = new List<Sketch2DEntity>();
            ContourNodeModel.Synchronize(entities, 0.015f);
            // Codec is a static utility and is intentionally independent of the editor form.
            // Detailed topology events are logged by SketchEditorForm around user operations.
            MyPatternMapperAddin.WriteDiagnosticLog("EDITOR TRACE: action=SERIALIZE_TOPOLOGY_SYNCHRONIZED; entities=" + entities.Count.ToString(CultureInfo.InvariantCulture));

            // Canonical persistence is now the double-precision analytic document.
            // PointF remains only as a temporary editor compatibility view in this iteration.
            AnalyticSketchDocument document = new AnalyticSketchDocument();
            for (int i = 0; i < entities.Count; i++)
                if (entities[i] != null)
                    document.Add(AnalyticSketchDocumentCodec.FromLegacy(entities[i]));
            return AnalyticSketchDocumentCodec.Serialize(document);
        }

        internal static void NormalizeLegacyEllipse(Sketch2DEntity entity)
        {
            if (entity == null || entity.Kind != "ellipse" || entity.Points == null || entity.Points.Count != 2)
                return;

            // Legacy ellipse records stored the opposite corners of an axis-aligned
            // bounding box. Convert once to the current analytic representation:
            // center, endpoint of U semi-axis, endpoint of V semi-axis.
            PointF a = entity.Points[0];
            PointF b = entity.Points[1];
            PointF center = new PointF((a.X + b.X) * 0.5f, (a.Y + b.Y) * 0.5f);
            float rx = Math.Abs(b.X - a.X) * 0.5f;
            float ry = Math.Abs(b.Y - a.Y) * 0.5f;
            entity.Points.Clear();
            entity.Points.Add(center);
            entity.Points.Add(new PointF(center.X + rx, center.Y));
            entity.Points.Add(new PointF(center.X, center.Y + ry));
        }

        public static List<Sketch2DEntity> Deserialize(string encoded)
        {
            List<Sketch2DEntity> result = new List<Sketch2DEntity>();
            if (String.IsNullOrEmpty(encoded)) return result;

            string raw;
            try { raw = Encoding.UTF8.GetString(Convert.FromBase64String(encoded)); }
            catch { return result; }

            string[] lines = raw.Replace("\r", String.Empty).Split('\n');
            if (lines.Length > 0 && lines[0] == "MYPATTERNMAPPER_ANALYTIC_SKETCH_V1")
            {
                // Compatibility view for existing editor/rendering/profile callers.
                // The persisted source remains double precision; conversion to PointF
                // is temporary until the editor itself is migrated off the legacy model.
                AnalyticSketchDocument analytic = AnalyticSketchDocumentCodec.Deserialize(encoded);
                for (int i = 0; i < analytic.Entities.Count; i++)
                {
                    AnalyticSketchEntity source = analytic.Entities[i];
                    Sketch2DEntity target = new Sketch2DEntity();
                    target.Kind = source.Kind;
                    target.Text = source.Text;
                    target.Construction = source.Construction;
                    target.HasDrivingLength = source.HasDrivingLength;
                    target.DrivingLength = (float)source.DrivingLength;
                    target.StartNodeId = source.StartNodeId;
                    target.EndNodeId = source.EndNodeId;
                    for (int p = 0; p < source.DefinitionPoints.Count; p++)
                        target.Points.Add(new PointF((float)source.DefinitionPoints[p].X, (float)source.DefinitionPoints[p].Y));
                    NormalizeLegacyEllipse(target);
                    if (target.Points.Count > 0) result.Add(target);
                }
                return result;
            }
            if (lines.Length == 0 || (lines[0] != HeaderV1 && lines[0] != HeaderV2 && lines[0] != HeaderV3 && lines[0] != HeaderV4))
                throw new FormatException("Неизвестный формат сохранённого эскиза.");
            bool v2 = lines[0] == HeaderV2 || lines[0] == HeaderV3 || lines[0] == HeaderV4;
            bool v3 = lines[0] == HeaderV3 || lines[0] == HeaderV4;
            bool v4 = lines[0] == HeaderV4;

            for (int i = 1; i < lines.Length; i++)
            {
                if (String.IsNullOrWhiteSpace(lines[i])) continue;
                string[] parts = lines[i].Split('|');
                if (parts.Length < 2) continue;
                Sketch2DEntity entity = new Sketch2DEntity();
                entity.Kind = parts[0];
                int textIndex = 1;
                if (v2)
                {
                    entity.Construction = parts.Length > 1 && parts[1] == "1";
                    textIndex = 2;
                }
                if (v3)
                {
                    entity.HasDrivingLength = parts.Length > 2 && parts[2] == "1";
                    if (parts.Length > 3)
                        Single.TryParse(parts[3], NumberStyles.Float, CultureInfo.InvariantCulture, out entity.DrivingLength);
                    textIndex = 4;
                }
                if (parts.Length > textIndex)
                {
                    try { entity.Text = Encoding.UTF8.GetString(Convert.FromBase64String(parts[textIndex])); }
                    catch { entity.Text = String.Empty; }
                }
                for (int p = textIndex + 1; p < parts.Length; p++)
                {
                    string[] xy = parts[p].Split(',');
                    double x, y;
                    if (xy.Length != 2 ||
                        !Double.TryParse(xy[0], NumberStyles.Float, CultureInfo.InvariantCulture, out x) ||
                        !Double.TryParse(xy[1], NumberStyles.Float, CultureInfo.InvariantCulture, out y))
                        continue;
                    entity.Points.Add(new PointF((float)x, (float)y));
                }
                if (v4)
                {
                    for (int m = textIndex + 1; m < parts.Length; m++)
                    {
                        if (!parts[m].StartsWith("@N=", StringComparison.Ordinal)) continue;
                        string[] ids = parts[m].Substring(3).Split(',');
                        if (ids.Length == 2)
                        {
                            Int32.TryParse(ids[0], NumberStyles.Integer, CultureInfo.InvariantCulture, out entity.StartNodeId);
                            Int32.TryParse(ids[1], NumberStyles.Integer, CultureInfo.InvariantCulture, out entity.EndNodeId);
                        }
                    }
                }
                NormalizeLegacyEllipse(entity);
                if (entity.Points.Count > 0) result.Add(entity);
            }
            return result;
        }

        public static int CountEntities(string encoded)
        {
            try { return Deserialize(encoded).Count; }
            catch { return 0; }
        }

        public static int CountProfileEntities(string encoded)
        {
            try
            {
                List<Sketch2DEntity> list = Deserialize(encoded);
                int count = 0;
                for (int i = 0; i < list.Count; i++)
                    if (!list[i].Construction) count++;
                return count;
            }
            catch { return 0; }
        }
    }

    /// <summary>
    /// Converts the selected 2D element profile into a closed planar sheet and
    /// extrudes it into a temporary solid body. The same routine is used by the
    /// live preview and by Macro Feature regeneration to guarantee identical shape.
    /// Profile coordinates from the sketch editor are interpreted as millimetres.
    /// </summary>
    internal static class SketchProfileBuilder
    {
        private const double OverlapMeters = 0.00025;
        private const float JoinToleranceMm = 0.015f;
        private const int CurveSamples = 96;

        private sealed class ProfileSegment
        {
            public PointF A;
            public PointF B;
            public bool Used;
        }

        // Native sketch edge used when a closed profile is assembled from lines
        // and analytically trimmed circles/ellipses. The conic itself is never
        // replaced by a tessellated chain of straight segments.
        private sealed class AnalyticProfileSegment
        {
            public Sketch2DEntity Entity;
            public PointF A;
            public PointF B;
            public bool Reverse;
            public bool Used;
            public bool IsLine;
        }

        internal sealed class ProfileDiagnostics
        {
            public int EntityCount;
            public int ProfileEntityCount;
            public int InputPointCount;
            public int InputSegmentCount;
            public int ContourCount;
            public int TotalContourVertices;
            public int MaximumContourVertices;
            public string EntitySummary = String.Empty;
            public string ContourSummary = String.Empty;
            public string Error = String.Empty;

            public string ToLogString()
            {
                return "entities=" + EntityCount.ToString(CultureInfo.InvariantCulture) +
                    "; profileEntities=" + ProfileEntityCount.ToString(CultureInfo.InvariantCulture) +
                    "; inputPoints=" + InputPointCount.ToString(CultureInfo.InvariantCulture) +
                    "; inputSegments=" + InputSegmentCount.ToString(CultureInfo.InvariantCulture) +
                    "; contours=" + ContourCount.ToString(CultureInfo.InvariantCulture) +
                    "; contourVertices=" + TotalContourVertices.ToString(CultureInfo.InvariantCulture) +
                    "; maxContourVertices=" + MaximumContourVertices.ToString(CultureInfo.InvariantCulture) +
                    "; entityKinds=[" + EntitySummary + "]; contourSizes=[" + ContourSummary + "]" +
                    (String.IsNullOrEmpty(Error) ? String.Empty : "; contourError=" + Error);
            }
        }

        public static bool CanBuildAnalyticConicProfile(string encodedGeometry)
        {
            try
            {
                List<Sketch2DEntity> list = SketchGeometryCodec.Deserialize(encodedGeometry);
                bool hasConic = false;
                int segmentCount = 0;
                for (int i = 0; i < list.Count; i++)
                {
                    Sketch2DEntity e = list[i];
                    if (e == null || e.Construction) continue;
                    if (e.Kind == "ellipseArc" && e.Points != null && e.Points.Count >= 5) { hasConic = true; segmentCount++; }
                    else if (e.Kind == "line" && e.Points != null && e.Points.Count >= 2) segmentCount++;
                    else if (e.Kind == "chain" && e.Points != null && e.Points.Count >= 2) segmentCount += e.Points.Count - 1;
                    else if (e.Kind == "poly" && e.Points != null && e.Points.Count >= 3) segmentCount += e.Points.Count;
                    else return false;
                }
                return hasConic && segmentCount >= 2;
            }
            catch { return false; }
        }

        public static ProfileDiagnostics GetProfileDiagnostics(string encodedGeometry)
        {
            ProfileDiagnostics info = new ProfileDiagnostics();
            List<Sketch2DEntity> entities = SketchGeometryCodec.Deserialize(encodedGeometry);
            info.EntityCount = entities.Count;
            List<string> entityParts = new List<string>();
            for (int i = 0; i < entities.Count; i++)
            {
                Sketch2DEntity entity = entities[i];
                if (entity == null) continue;
                int points = entity.Points == null ? 0 : entity.Points.Count;
                info.InputPointCount += points;
                if (!entity.Construction) info.ProfileEntityCount++;
                if (!entity.Construction && entity.Points != null)
                {
                    if (entity.Kind == "line") info.InputSegmentCount += Math.Max(0, points - 1);
                    else if (entity.Kind == "chain") info.InputSegmentCount += Math.Max(0, points - 1);
                    else if (entity.Kind == "poly") info.InputSegmentCount += points >= 3 ? points : 0;
                    else if (entity.Kind == "arc" || entity.Kind == "ellipseArc") info.InputSegmentCount += points >= 3 ? 48 : 0;
                    else if (entity.Kind == "circle" || entity.Kind == "ellipse") info.InputSegmentCount += 96;
                }
                entityParts.Add((i + 1).ToString(CultureInfo.InvariantCulture) + ":" +
                    (entity.Kind ?? "null") + (entity.Construction ? "(construction)" : "") +
                    "/pts=" + points.ToString(CultureInfo.InvariantCulture));
            }
            info.EntitySummary = String.Join(",", entityParts.ToArray());
            try
            {
                List<List<PointF>> contours = BuildCustomContours(encodedGeometry);
                info.ContourCount = contours.Count;
                List<string> sizes = new List<string>();
                for (int i = 0; i < contours.Count; i++)
                {
                    int count = contours[i] == null ? 0 : contours[i].Count;
                    info.TotalContourVertices += count;
                    info.MaximumContourVertices = Math.Max(info.MaximumContourVertices, count);
                    sizes.Add(count.ToString(CultureInfo.InvariantCulture));
                }
                info.ContourSummary = String.Join(",", sizes.ToArray());
            }
            catch (Exception ex)
            {
                info.Error = ex.Message;
            }
            return info;
        }

        public static string GetShapeCaption(int shapeType)
        {
            switch (shapeType)
            {
                case 0: return "Круг";
                case 1: return "Треугольник";
                case 2: return "Эллипс";
                case 3: return "Эскиз";
                default: return "Неизвестный профиль";
            }
        }

        public static PointF GetAnchorPointMm(int shapeType, string encodedGeometry)
        {
            if (shapeType != 3)
                return PointF.Empty;

            List<List<PointF>> contours = BuildCustomContours(encodedGeometry);
            return CalculateAreaCentroid(contours);
        }

        public static double GetMaximumRadiusMm(int shapeType, double scale, string encodedGeometry)
        {
            if (scale <= 0.0 || Double.IsNaN(scale) || Double.IsInfinity(scale))
                throw new Exception("Масштаб профиля должен быть конечным положительным числом.");
            if (shapeType == 0 || shapeType == 1 || shapeType == 2)
                return 0.4 * scale;
            if (shapeType != 3)
                throw new Exception("Неизвестный тип профиля: " + shapeType + ".");

            List<List<PointF>> contours = BuildCustomContours(encodedGeometry);
            PointF anchor = CalculateAreaCentroid(contours);
            double maximum = 0.0;
            for (int c = 0; c < contours.Count; c++)
                for (int i = 0; i < contours[c].Count; i++)
                {
                    PointF p = contours[c][i];
                    double dx = p.X - anchor.X;
                    double dy = p.Y - anchor.Y;
                    maximum = Math.Max(maximum, Math.Sqrt(dx * dx + dy * dy));
                }
            if (maximum < 1e-5)
                throw new Exception("Эскиз не содержит замкнутых контуров, пригодных для создания тела.");
            // Пользовательский эскиз задаётся непосредственно в миллиметрах;
            // граничный радиус измеряется от автоматически назначенного центра площади.
            return maximum;
        }

        private static PointF CalculateAreaCentroid(List<List<PointF>> contours)
        {
            if (contours == null || contours.Count == 0)
                throw new Exception("Невозможно вычислить центр площади: замкнутые контуры отсутствуют.");

            int count = contours.Count;
            double[] areas = new double[count];
            double[] centroidsX = new double[count];
            double[] centroidsY = new double[count];
            PointF[] probes = new PointF[count];

            for (int i = 0; i < count; i++)
            {
                GetContourAreaCentroid(contours[i], out areas[i], out centroidsX[i], out centroidsY[i]);
                if (Math.Abs(areas[i]) < 1e-10)
                    throw new Exception("Один из контуров имеет нулевую площадь. Проверьте геометрию эскиза.");
                probes[i] = GetContourInteriorProbe(contours[i], areas[i]);
            }

            // Nesting parity distinguishes outer loops, holes and islands inside holes.
            // This makes the centroid independent of the direction in which a loop was drawn.
            double weightedArea = 0.0;
            double weightedX = 0.0;
            double weightedY = 0.0;
            for (int i = 0; i < count; i++)
            {
                int nestingDepth = 0;
                for (int j = 0; j < count; j++)
                {
                    if (i == j) continue;
                    if (IsPointInsideContour(probes[i], contours[j])) nestingDepth++;
                }

                double weight = (nestingDepth % 2 == 0 ? 1.0 : -1.0) * Math.Abs(areas[i]);
                weightedArea += weight;
                weightedX += centroidsX[i] * weight;
                weightedY += centroidsY[i] * weight;
            }

            if (Math.Abs(weightedArea) < 1e-9)
                throw new Exception("Не удалось вычислить центр площади: суммарная площадь профиля близка к нулю.");

            double cx = weightedX / weightedArea;
            double cy = weightedY / weightedArea;
            if (Double.IsNaN(cx) || Double.IsInfinity(cx) ||
                Double.IsNaN(cy) || Double.IsInfinity(cy))
                throw new Exception("Вычисленный центр площади профиля некорректен.");

            return new PointF((float)cx, (float)cy);
        }

        private static void GetContourAreaCentroid(
            IList<PointF> contour, out double signedArea, out double centroidX, out double centroidY)
        {
            signedArea = 0.0;
            centroidX = 0.0;
            centroidY = 0.0;
            if (contour == null || contour.Count < 3)
                throw new Exception("Для вычисления центра площади требуется контур минимум из трёх точек.");

            double crossSum = 0.0;
            double xSum = 0.0;
            double ySum = 0.0;
            for (int i = 0; i < contour.Count; i++)
            {
                PointF a = contour[i];
                PointF b = contour[(i + 1) % contour.Count];
                double cross = (double)a.X * b.Y - (double)b.X * a.Y;
                crossSum += cross;
                xSum += (a.X + b.X) * cross;
                ySum += (a.Y + b.Y) * cross;
            }

            signedArea = crossSum * 0.5;
            if (Math.Abs(crossSum) < 1e-12)
                throw new Exception("Контур вырожден: его площадь равна нулю.");

            centroidX = xSum / (3.0 * crossSum);
            centroidY = ySum / (3.0 * crossSum);
        }

        private static PointF GetContourInteriorProbe(IList<PointF> contour, double signedArea)
        {
            double perimeter = 0.0;
            for (int i = 0; i < contour.Count; i++)
                perimeter += Distance(contour[i], contour[(i + 1) % contour.Count]);

            double epsilon = Math.Max(1e-5, perimeter * 1e-6);
            double orientation = signedArea >= 0.0 ? 1.0 : -1.0;

            for (int i = 0; i < contour.Count; i++)
            {
                PointF a = contour[i];
                PointF b = contour[(i + 1) % contour.Count];
                double dx = b.X - a.X;
                double dy = b.Y - a.Y;
                double length = Math.Sqrt(dx * dx + dy * dy);
                if (length < 1e-8) continue;

                // For a counter-clockwise loop, the interior is to the left of an edge.
                double nx = -dy / length * orientation;
                double ny = dx / length * orientation;
                return new PointF(
                    (float)((a.X + b.X) * 0.5 + nx * epsilon),
                    (float)((a.Y + b.Y) * 0.5 + ny * epsilon));
            }

            throw new Exception("Не удалось определить внутреннюю точку контура.");
        }

        private static bool IsPointInsideContour(PointF point, IList<PointF> contour)
        {
            bool inside = false;
            for (int i = 0, j = contour.Count - 1; i < contour.Count; j = i++)
            {
                PointF a = contour[i];
                PointF b = contour[j];
                bool crosses = ((a.Y > point.Y) != (b.Y > point.Y)) &&
                    (point.X < (b.X - a.X) * (point.Y - a.Y) /
                     ((double)b.Y - a.Y) + a.X);
                if (crosses) inside = !inside;
            }
            return inside;
        }

        public static void RotateProfileFrame(double[] axisU, double[] axisV, double angleDegrees)
        {
            if (axisU == null || axisV == null || axisU.Length < 3 || axisV.Length < 3)
                throw new ArgumentException("Для поворота профиля требуются две трёхмерные оси.");
            double radians = angleDegrees * Math.PI / 180.0;
            double c = Math.Cos(radians), sn = Math.Sin(radians);
            double[] oldU = (double[])axisU.Clone();
            double[] oldV = (double[])axisV.Clone();
            for (int i = 0; i < 3; i++)
            {
                axisU[i] = oldU[i] * c + oldV[i] * sn;
                axisV[i] = -oldU[i] * sn + oldV[i] * c;
            }
        }

        public static Body2 CreateExtrudedToolBody(ISldWorks swApp, Modeler modeler,
            double[] surfaceEval, bool faceInSurfaceSense, double depthMeters, bool isCut,
            int shapeType, double scale, double rotationDeg, string encodedGeometry, int elementNumber,
            double anchorXmm, double anchorYmm)
        {
            if (swApp == null) throw new ArgumentNullException("swApp");
            if (modeler == null) throw new ArgumentNullException("modeler");
            if (surfaceEval == null || surfaceEval.Length < 9)
                throw new Exception("Недостаточно данных вычисления поверхности для элемента №" + elementNumber + ".");
            if (depthMeters < 0.0001 - 1e-12) throw new Exception("Минимальная глубина элемента — 0,1 мм.");
            if (scale <= 0.0 || Double.IsNaN(scale) || Double.IsInfinity(scale))
                throw new Exception("Масштаб профиля должен быть больше нуля.");
            if (Double.IsNaN(rotationDeg) || Double.IsInfinity(rotationDeg) || rotationDeg < -179.0 || rotationDeg > 179.0)
                throw new Exception("Поворот профиля должен находиться в диапазоне от -179 до 179 градусов.");

            double nx = surfaceEval[4] * surfaceEval[8] - surfaceEval[5] * surfaceEval[7];
            double ny = surfaceEval[5] * surfaceEval[6] - surfaceEval[3] * surfaceEval[8];
            double nz = surfaceEval[3] * surfaceEval[7] - surfaceEval[4] * surfaceEval[6];
            double normalLength = Math.Sqrt(nx * nx + ny * ny + nz * nz);
            if (normalLength < 1e-12)
                throw new Exception("Не удалось вычислить нормаль профиля элемента №" + elementNumber + ".");
            nx /= normalLength; ny /= normalLength; nz /= normalLength;
            if (faceInSurfaceSense) { nx = -nx; ny = -ny; nz = -nz; }

            double[] profilePlaneNormal = { nx, ny, nz };
            double directionSign = isCut ? -1.0 : 1.0;
            double[] extrusionAxis = { nx * directionSign, ny * directionSign, nz * directionSign };

            // Surface U derivative is the preferred local X axis. Project it
            // onto the fixed face tangent plane. The profile coordinate frame
            // stays identical for boss and cut; only the extrusion vector flips.
            double ux = surfaceEval[3], uy = surfaceEval[4], uz = surfaceEval[5];
            double uDotN = ux * profilePlaneNormal[0] + uy * profilePlaneNormal[1] + uz * profilePlaneNormal[2];
            ux -= uDotN * profilePlaneNormal[0];
            uy -= uDotN * profilePlaneNormal[1];
            uz -= uDotN * profilePlaneNormal[2];
            double uLength = Math.Sqrt(ux * ux + uy * uy + uz * uz);
            if (uLength < 1e-10)
            {
                ux = surfaceEval[6]; uy = surfaceEval[7]; uz = surfaceEval[8];
                uDotN = ux * profilePlaneNormal[0] + uy * profilePlaneNormal[1] + uz * profilePlaneNormal[2];
                ux -= uDotN * profilePlaneNormal[0];
                uy -= uDotN * profilePlaneNormal[1];
                uz -= uDotN * profilePlaneNormal[2];
                uLength = Math.Sqrt(ux * ux + uy * uy + uz * uz);
            }
            if (uLength < 1e-10)
                throw new Exception("Не удалось построить локальную ось X профиля элемента №" + elementNumber + ".");
            double[] axisU = { ux / uLength, uy / uLength, uz / uLength };
            double[] axisV = {
                profilePlaneNormal[1] * axisU[2] - profilePlaneNormal[2] * axisU[1],
                profilePlaneNormal[2] * axisU[0] - profilePlaneNormal[0] * axisU[2],
                profilePlaneNormal[0] * axisU[1] - profilePlaneNormal[1] * axisU[0]
            };
            double vLength = Math.Sqrt(axisV[0] * axisV[0] + axisV[1] * axisV[1] + axisV[2] * axisV[2]);
            if (vLength < 1e-10)
                throw new Exception("Не удалось построить локальную ось Y профиля элемента №" + elementNumber + ".");
            axisV[0] /= vLength; axisV[1] /= vLength; axisV[2] /= vLength;
            RotateProfileFrame(axisU, axisV, rotationDeg);

            // The profile root overlaps the selected face slightly. This keeps
            // Boolean Add stable and starts Boolean Cut just outside the face.
            double[] root = {
                surfaceEval[0] - extrusionAxis[0] * OverlapMeters,
                surfaceEval[1] - extrusionAxis[1] * OverlapMeters,
                surfaceEval[2] - extrusionAxis[2] * OverlapMeters
            };
            // Standard circle: create the cylindrical tool body directly.
            // This bypasses the Curve -> trimmed sheet -> extrusion path.
            // This exact cylindrical route is intentionally retained for circles;
            // it is not used for ellipses because CreateBodyFromCyl cannot represent them.
            // Ellipse, triangle and custom sketch keep their existing paths.
            if (shapeType == 0)
            {
                double radiusMeters = 0.0004 * scale;
                double cylinderLength = depthMeters + OverlapMeters;
                double[] cylinderData =
                {
                    root[0], root[1], root[2],
                    extrusionAxis[0], extrusionAxis[1], extrusionAxis[2],
                    radiusMeters,
                    cylinderLength
                };

                Body2 cylinderBody = null;
                try
                {
                    cylinderBody = modeler.CreateBodyFromCyl(cylinderData) as Body2;
                }
                catch (Exception cylinderEx)
                {
                    throw new Exception(
                        "CreateBodyFromCyl не смог создать стандартный круг элемента №" +
                        elementNumber + ". " + cylinderEx.GetType().Name + ": " + cylinderEx.Message);
                }

                if (cylinderBody == null)
                    throw new Exception(
                        "CreateBodyFromCyl вернул null для стандартного круга элемента №" +
                        elementNumber + ".");

                MyPatternMapperAddin.WriteDiagnosticLog(
                    "STANDARD CIRCLE CYLINDER: SUCCESS; element=" +
                    elementNumber.ToString(CultureInfo.InvariantCulture) +
                    "; radiusMm=" + (radiusMeters * 1000.0).ToString("G17", CultureInfo.InvariantCulture) +
                    "; lengthMm=" + (cylinderLength * 1000.0).ToString("G17", CultureInfo.InvariantCulture) +
                    "; root=(" +
                    root[0].ToString("G17", CultureInfo.InvariantCulture) + "," +
                    root[1].ToString("G17", CultureInfo.InvariantCulture) + "," +
                    root[2].ToString("G17", CultureInfo.InvariantCulture) +
                    "); axis=(" +
                    extrusionAxis[0].ToString("G17", CultureInfo.InvariantCulture) + "," +
                    extrusionAxis[1].ToString("G17", CultureInfo.InvariantCulture) + "," +
                    extrusionAxis[2].ToString("G17", CultureInfo.InvariantCulture) + ").");

                MyPatternMapperAddin.WriteDiagnosticLog(
                    "STANDARD CIRCLE ROUTE: exactCylinder=true; tessellation=false; element=" +
                    elementNumber.ToString(CultureInfo.InvariantCulture) + ".");
                return cylinderBody;
            }

            // A user-drawn sketch containing exactly one full circle is geometrically
            // the same kind of tool as the built-in circular profile. Build its solid
            // directly as a cylinder instead of routing the circle through
            // CreateEllipse -> CreateTrimmedSheet -> CreateExtrudedBody. The latter
            // path is the failing step observed for this native-editor profile.
            // The sketch radius and the operation anchor are preserved; no polygonal
            // approximation or change to the editor geometry is introduced.
            if (shapeType == 3 && !String.IsNullOrWhiteSpace(encodedGeometry))
            {
                List<Sketch2DEntity> customEntities = SketchGeometryCodec.Deserialize(encodedGeometry);
                if (customEntities != null && customEntities.Count == 1 &&
                    customEntities[0] != null && !customEntities[0].Construction &&
                    customEntities[0].Kind == "circle" && customEntities[0].Points != null &&
                    customEntities[0].Points.Count >= 2)
                {
                    double customRadiusMm = Distance(
                        customEntities[0].Points[0], customEntities[0].Points[1]);
                    if (customRadiusMm <= 1e-6 || Double.IsNaN(customRadiusMm) ||
                        Double.IsInfinity(customRadiusMm))
                        throw new Exception("Радиус пользовательской окружности элемента №" +
                            elementNumber + " слишком мал или некорректен.");

                    double customRadiusMeters = customRadiusMm * scale * 0.001;
                    double customCylinderLength = depthMeters + OverlapMeters;
                    double[] customCylinderData =
                    {
                        root[0], root[1], root[2],
                        extrusionAxis[0], extrusionAxis[1], extrusionAxis[2],
                        customRadiusMeters,
                        customCylinderLength
                    };

                    Body2 customCircleBody = null;
                    try
                    {
                        customCircleBody = modeler.CreateBodyFromCyl(customCylinderData) as Body2;
                    }
                    catch (Exception customCylinderEx)
                    {
                        throw new Exception("Не удалось создать цилиндр из окружности графического редактора, " +
                            "элемент №" + elementNumber + ": " + customCylinderEx.GetType().Name +
                            ": " + customCylinderEx.Message);
                    }

                    if (customCircleBody == null)
                        throw new Exception("CreateBodyFromCyl вернул null для пользовательской окружности " +
                            "элемента №" + elementNumber + ".");

                    MyPatternMapperAddin.WriteDiagnosticLog(
                        "CUSTOM SKETCH CIRCLE CYLINDER: SUCCESS; element=" +
                        elementNumber.ToString(CultureInfo.InvariantCulture) +
                        "; radiusMm=" + (customRadiusMeters * 1000.0).ToString("G17", CultureInfo.InvariantCulture) +
                        "; lengthMm=" + (customCylinderLength * 1000.0).ToString("G17", CultureInfo.InvariantCulture) +
                        "; profileCenter=operationRoot; analyticCylinder=true; sourceSketchCircle=true; " +
                        "polygonFallback=false.");
                    MyPatternMapperAddin.WriteDiagnosticLog(
                        "CUSTOM CIRCLE ROUTE: exactCylinder=true; sourceSketchCircle=true; " +
                        "tessellation=false; element=" +
                        elementNumber.ToString(CultureInfo.InvariantCulture) + ".");
                    return customCircleBody;
                }
            }

            // Route mixed ellipse-arc + spline contours before the legacy analytic
            // curve builder. That builder intentionally does not accept splines, so
            // dispatching after it would throw before the UV route could run.
            if (shapeType == 3 && IsMixedUvContourCandidate(encodedGeometry))
            {
                MathUtility mixedMath = swApp.GetMathUtility() as MathUtility;
                if (mixedMath == null)
                    throw new Exception("Не удалось получить MathUtility для смешанного UV-контура.");
                MathVector mixedDirection = mixedMath.CreateVector(extrusionAxis) as MathVector;
                if (mixedDirection == null)
                    throw new Exception("Не удалось создать направление выдавливания смешанного UV-контура.");
                double mixedExtrusionLength = depthMeters + OverlapMeters;
                MyPatternMapperAddin.WriteDiagnosticLog(
                    "MIXED UV ROUTE SELECTED: element=" + elementNumber +
                    "; dispatch=before-legacy-analytic-builder; tessellation=false.");
                return CreateMixedUvContourExtrusion(swApp, modeler, root, profilePlaneNormal,
                    mixedDirection, mixedExtrusionLength, encodedGeometry, scale, anchorXmm, anchorYmm,
                    axisU, axisV, elementNumber);
            }

            Surface plane = modeler.CreatePlanarSurface2(root, profilePlaneNormal, axisU) as Surface;
            if (plane == null)
                throw new Exception("Не удалось создать локальную плоскость профиля элемента №" + elementNumber + ".");

            List<Curve> profileCurves = new List<Curve>();
            double profileScale = scale;
            if (shapeType == 0 || shapeType == 2)
            {
                double majorRadius = 0.0004 * scale;
                double minorRadius = shapeType == 0 ? majorRadius : 0.0002 * scale;
                Curve ellipse = modeler.CreateEllipse(root, majorRadius, minorRadius, axisU, axisV) as Curve;
                if (ellipse == null)
                    throw new Exception("Не удалось создать аналитический профиль «" + GetShapeCaption(shapeType) +
                        "» элемента №" + elementNumber + ".");
                profileCurves.Add(ellipse);
            }
            else
            {
                List<List<PointF>> contours = null;
                if (shapeType == 1)
                    contours = new List<List<PointF>> { CreateRegularPolygon(3, 0.4f) };
                else if (shapeType == 3)
                {
                    // Prefer native analytic curves for loops made from trimmed
                    // circles/ellipses and straight segments. This preserves the
                    // true conic geometry in the SOLIDWORKS sheet profile.
                    bool analyticBuilt = AppendAnalyticCustomCurveLoops(modeler, profileCurves,
                        encodedGeometry, root, axisU, axisV, profileScale,
                        new PointF((float)anchorXmm, (float)anchorYmm), elementNumber);
                    if (analyticBuilt)
                    {
                        // The sketch editor joins endpoints within JoinToleranceMm,
                        // but independently trimmed analytic ellipses can still have
                        // sub-micron endpoint offsets in the Parasolid curves. Close
                        // only those measured gaps with microscopic analytic line
                        // connectors; never tessellate or replace the conic arcs.
                        CloseAnalyticProfileWireGaps(modeler, profileCurves, elementNumber);
                    }
                    if (!analyticBuilt)
                    {
                        throw new Exception(
                            "Профиль содержит геометрию, для которой пока не реализовано аналитическое построение. " +
                            "Полигональная аппроксимация отключена. Поддерживаемые аналитические сущности: " +
                            "линии, цепочки линий, окружности, эллипсы и дуги эллипсов.");
                    }
                }
                else
                    throw new Exception("Неизвестный тип профиля элемента: " + shapeType + ".");

                if (shapeType != 3)
                {
                    for (int c = 0; c < contours.Count; c++)
                    {
                        if (c > 0) profileCurves.Add(null); // null separates trimming loops per SOLIDWORKS API
                        AppendLoopCurves(modeler, profileCurves, contours[c], root, axisU, axisV,
                            profileScale, elementNumber, PointF.Empty);
                    }
                }
            }

            if (profileCurves.Count == 0)
                throw new Exception("Профиль элемента №" + elementNumber + " не содержит кривых.");

            // Diagnostic only: inspect the actual endpoints returned by SOLIDWORKS
            // for every trimmed analytic curve before passing the wire to
            // CreateTrimmedSheet4. This identifies gaps and reversed curve order
            // without changing the native geometry or the curve array.
            LogProfileCurveContinuity(profileCurves, elementNumber);

            // Shared extrusion direction and length are initialized before the
            // diagnostic surface experiment, which also uses them for its probe.
            MathUtility mathUtility = swApp.GetMathUtility() as MathUtility;
            if (mathUtility == null)
                throw new Exception("Не удалось получить MathUtility для контрольной экструзии.");
            MathVector direction = mathUtility.CreateVector(extrusionAxis) as MathVector;
            if (direction == null)
                throw new Exception("Не удалось создать вектор направления контрольной экструзии.");
            double extrusionLength = depthMeters + OverlapMeters;

            // Built-in triangle: create an exact planar trim directly from its three
            // analytic vertices. This avoids the failing Curve[] -> CreateTrimmedSheet
            // route while preserving three straight edges (no tessellation).
            if (shapeType == 1)
            {
                PartDoc activePart = swApp.ActiveDoc as PartDoc;
                if (activePart == null)
                    throw new Exception("Для построения треугольника требуется активный документ детали (Part).");

                List<PointF> triangleContour = CreateRegularPolygon(3, 0.4f);
                if (triangleContour == null || triangleContour.Count != 3)
                    throw new Exception("Не удалось получить три вершины стандартного треугольника.");

                double[] trianglePoints = new double[9];
                for (int vertexIndex = 0; vertexIndex < 3; vertexIndex++)
                {
                    double[] vertex = LocalToModel(root, axisU, axisV,
                        triangleContour[vertexIndex], scale, PointF.Empty);
                    trianglePoints[vertexIndex * 3] = vertex[0];
                    trianglePoints[vertexIndex * 3 + 1] = vertex[1];
                    trianglePoints[vertexIndex * 3 + 2] = vertex[2];

                    MyPatternMapperAddin.WriteDiagnosticLog(
                        "TRIANGLE DIRECT VERTEX: element=" + elementNumber.ToString(CultureInfo.InvariantCulture) +
                        "; index=" + (vertexIndex + 1).ToString(CultureInfo.InvariantCulture) +
                        "; pointMm=(" +
                        (vertex[0] * 1000.0).ToString("G17", CultureInfo.InvariantCulture) + "," +
                        (vertex[1] * 1000.0).ToString("G17", CultureInfo.InvariantCulture) + "," +
                        (vertex[2] * 1000.0).ToString("G17", CultureInfo.InvariantCulture) + ").");
                }

                Body2 triangleSheetBody = activePart.ICreateNewBody2();
                if (triangleSheetBody == null)
                    throw new Exception("SOLIDWORKS не создал временное тело для треугольного профиля элемента №" +
                        elementNumber + ".");

                bool trimCreated = false;
                try
                {
                    trimCreated = triangleSheetBody.CreatePlanarTrimSurfaceDLL(
                        (object)trianglePoints, (object)profilePlaneNormal);
                }
                catch (Exception trimEx)
                {
                    throw new Exception("CreatePlanarTrimSurfaceDLL завершился ошибкой для треугольника элемента №" +
                        elementNumber + ": " + trimEx.GetType().Name + ": " + trimEx.Message);
                }

                MyPatternMapperAddin.WriteDiagnosticLog(
                    "TRIANGLE DIRECT TRIM: result=" + (trimCreated ? "SUCCESS" : "FALSE") +
                    "; vertices=3; analyticStraightEdges=true; element=" +
                    elementNumber.ToString(CultureInfo.InvariantCulture) + ".");
                if (!trimCreated)
                    throw new Exception("CreatePlanarTrimSurfaceDLL не смог создать плоский профиль треугольника элемента №" +
                        elementNumber + ".");

                // IMPORTANT: CreateBodyFromSurfaces creates a document body. That is
                // why the previous build left one visible triangular sheet in the part.
                // For a pattern tool we need a temporary body, not a persistent feature.
                Body2 triangleTemporarySheetBody = null;
                try
                {
                    triangleTemporarySheetBody = triangleSheetBody.ICreateTempBodyFromSurfaces();
                }
                catch (Exception bodyEx)
                {
                    throw new Exception("ICreateTempBodyFromSurfaces завершился ошибкой для треугольника элемента №" +
                        elementNumber + ": " + bodyEx.GetType().Name + ": " + bodyEx.Message);
                }

                MyPatternMapperAddin.WriteDiagnosticLog(
                    "TRIANGLE DIRECT TEMP SHEET BODY: result=" +
                    (triangleTemporarySheetBody != null ? "SUCCESS" : "NULL") +
                    "; persistentBodyCreation=false; element=" +
                    elementNumber.ToString(CultureInfo.InvariantCulture) + ".");
                if (triangleTemporarySheetBody == null)
                    throw new Exception("SOLIDWORKS не смог сформировать временное листовое тело треугольного профиля элемента №" +
                        elementNumber + ".");

                Body2 triangleExtrudedBody = null;
                try
                {
                    triangleExtrudedBody = modeler.CreateExtrudedBody(
                        triangleTemporarySheetBody, direction, extrusionLength) as Body2;
                }
                catch (Exception extrudeEx)
                {
                    throw new Exception("Не удалось выдавить треугольный профиль элемента №" + elementNumber +
                        ": " + extrudeEx.GetType().Name + ": " + extrudeEx.Message);
                }

                MyPatternMapperAddin.WriteDiagnosticLog(
                    "TRIANGLE DIRECT EXTRUSION: result=" + (triangleExtrudedBody != null ? "SUCCESS" : "NULL") +
                    "; depthMm=" + (extrusionLength * 1000.0).ToString("G17", CultureInfo.InvariantCulture) +
                    "; element=" + elementNumber.ToString(CultureInfo.InvariantCulture) + ".");
                if (triangleExtrudedBody == null)
                    throw new Exception("SOLIDWORKS не создал выдавленное тело треугольника элемента №" +
                        elementNumber + ".");

                return triangleExtrudedBody;
            }

            // Experimental exact UV-trimming route for a single full ellipse.
            // This bypasses CreateTrimmedSheet4/5 and follows the SOLIDWORKS
            // CreateNewBody -> CreatePlanarSurface -> AddTrimmingLoop2 ->
            // CreateTrimmedSurface -> CreateTempBodyFromSurfaces workflow.
            // The ellipse is represented by four exact rational quadratic NURBS
            // quarter-arcs in the plane's UV space (Dim=3: X,Y,Weight).
            bool useUvEllipseRoute = shapeType == 2 ||
                (shapeType == 3 && IsSingleFullCustomEllipse(encodedGeometry));
            if (useUvEllipseRoute)
            {
                return CreateExactUvEllipseExtrusion(
                    swApp, modeler, root, profilePlaneNormal, extrusionAxis,
                    direction, extrusionLength, shapeType, scale, encodedGeometry,
                    anchorXmm, anchorYmm, axisU, axisV, elementNumber);
            }

            // Custom sketch consisting exclusively of one closed loop of straight lines:
            // use SOLIDWORKS' direct planar-trim API. This is exact geometry, not
            // tessellation: CreatePlanarTrimSurfaceDLL creates one straight trim edge
            // between each supplied vertex. Curved profiles continue through the
            // existing native-curve CreateTrimmedSheet path below.
            Body2 straightSketchExtrusion = null;
            if (shapeType == 3 && TryCreateStraightLineSketchExtrusion(
                swApp, modeler, profileCurves, profilePlaneNormal, direction,
                extrusionLength, elementNumber, out straightSketchExtrusion))
            {
                return straightSketchExtrusion;
            }

            // The custom-sketch path continues to use its native analytic curves.
            // Built-in triangle construction returns above through the direct vertex API.
            // It converted analytic curves into a polygon and therefore violated the
            // analytic-only geometry policy. Profile construction now proceeds only
            // through native SOLIDWORKS curves.

            // Run the native-circle control BEFORE attempting the custom sheet.
            // In the previous diagnostic build the probe was placed after the
            // custom CreateTrimmedSheet4 call, so it was unreachable whenever
            // the custom profile sheet itself returned null.
            try
            {
                Curve earlyProbeCircle = modeler.CreateEllipse(root, 0.0004, 0.0004, axisU, axisV) as Curve;
                MyPatternMapperAddin.WriteDiagnosticLog("PROFILE CONTROL: circle curve=" +
                    (earlyProbeCircle != null ? "created" : "NULL") + "; radius=0.400 мм; element=" +
                    elementNumber.ToString(CultureInfo.InvariantCulture));
                if (earlyProbeCircle != null)
                {
                    Body2 earlyProbeSheet = plane.CreateTrimmedSheet4(new Curve[] { earlyProbeCircle }, true) as Body2;
                    MyPatternMapperAddin.WriteDiagnosticLog("PROFILE CONTROL: circular sheet=" +
                        (earlyProbeSheet != null ? "created" : "NULL") + "; before custom sheet creation.");
                    if (earlyProbeSheet != null)
                    {
                        Body2 earlyProbeExtrusion = null;
                        string earlyProbeError = null;
                        try
                        {
                            earlyProbeExtrusion = modeler.CreateExtrudedBody(
                                earlyProbeSheet, direction, extrusionLength) as Body2;
                        }
                        catch (Exception probeEx)
                        {
                            earlyProbeError = probeEx.GetType().FullName + ": " + probeEx.Message;
                        }
                        MyPatternMapperAddin.WriteDiagnosticLog("PROFILE CONTROL: circular extrusion=" +
                            (earlyProbeExtrusion != null ? "SUCCESS" : "NULL") +
                            (String.IsNullOrEmpty(earlyProbeError) ? String.Empty : "; exception=" + earlyProbeError) +
                            "; probe body is not used.");
                    }
                }
            }
            catch (Exception earlyProbeEx)
            {
                MyPatternMapperAddin.WriteDiagnosticLog("PROFILE CONTROL: exception=" +
                    earlyProbeEx.GetType().FullName + ": " + earlyProbeEx.Message);
            }

            Body2 profileSheet = null;
            if (shapeType == 1 || shapeType == 2 || shapeType == 3)
            {
                // Built-in ellipse (shapeType=2), custom analytic sketches (shapeType=3),
                // and the triangle all require a planar trimmed sheet before extrusion.
                // The standard circle (shapeType=0) intentionally bypasses this route
                // and is created directly as an exact cylindrical body with CreateBodyFromCyl.
                // Ellipses remain native analytic conics: no tessellation or polygon fallback.
                MyPatternMapperAddin.WriteDiagnosticLog(
                    "ANALYTIC SHEET ROUTE: element=" +
                    elementNumber.ToString(CultureInfo.InvariantCulture) +
                    "; shapeType=" + shapeType.ToString(CultureInfo.InvariantCulture) +
                    "; profileCurveCount=" + profileCurves.Count.ToString(CultureInfo.InvariantCulture) +
                    "; nativeConic=" + (shapeType == 2 || (shapeType == 3 &&
                        profileCurves.Count == 1)).ToString() +
                    "; tessellation=false.");

                // Triangle diagnostic: use the same tolerance-aware native sheet creation
                // path already used by custom analytic sketches, then retain Sheet4 as fallback.
                // This does not tessellate or alter the three analytic triangle edges.
                // Iteration 36: inspect COM object shape and per-curve wire topology before sheet creation.
                // Iteration 35.2: diagnose the whole analytic boundary as one Parasolid
                // wire before asking the planar surface to trim itself.  The wire is
                // diagnostic only; the original analytic curves remain the source
                // passed to CreateTrimmedSheet5.
                try
                {
                    List<Curve> wireCurves = profileCurves.Where(c => c != null).ToList();
                    // SOLIDWORKS 2022 exposes CreateWireBody(Object EntVar, int Option)
                    // as the direct .NET signature. Use this non-ref overload first:
                    // it avoids the COM ByRef marshaling path that raised InvalidCastException
                    // in the previous ICreateWireBody diagnostic call.
                    object wireEntities = wireCurves.Cast<object>().ToArray();
                    Body2 analyticWire = null;
                    string wireCallPath = "CreateWireBody(Object,int)";
                    string wireCallError = null;
                    try
                    {
                        analyticWire = modeler.CreateWireBody(
                            wireEntities,
                            (int)swCreateWireBodyOptions_e.swCreateWireBodyByDefault) as Body2;
                    }
                    catch (Exception createWireEx)
                    {
                        wireCallError = createWireEx.GetType().FullName + ": " + createWireEx.Message;
                    }

                    // Keep the 2022 ICreateWireBody overload as a controlled fallback,
                    // but only if the direct CreateWireBody call throws or returns NULL.
                    if (analyticWire == null)
                    {
                        try
                        {
                            object byRefEntities = wireEntities;
                            wireCallPath = "ICreateWireBody(count,ref Object,int)-fallback";
                            analyticWire = modeler.ICreateWireBody(
                                wireCurves.Count, ref byRefEntities,
                                (int)swCreateWireBodyOptions_e.swCreateWireBodyByDefault) as Body2;
                        }
                        catch (Exception createIWireEx)
                        {
                            string fallbackError = createIWireEx.GetType().FullName + ": " + createIWireEx.Message;
                            wireCallError = (String.IsNullOrEmpty(wireCallError) ? String.Empty : wireCallError + " | ") + fallbackError;
                        }
                    }

                    MyPatternMapperAddin.WriteDiagnosticLog(
                        "ANALYTIC WIRE TEST: result=" + (analyticWire != null ? "created" : "NULL") +
                        "; inputCurves=" + wireCurves.Count.ToString(CultureInfo.InvariantCulture) +
                        "; call=" + wireCallPath +
                        "; option=ByDefault; mergeCurves=false; diagnosticOnly=true." +
                        (String.IsNullOrEmpty(wireCallError) ? String.Empty : "; callErrors=" + wireCallError));
                    if (analyticWire != null)
                    {
                        // Iteration 36.2: compare SAFEARRAY(VARIANT) object[] against
                        // a typed SAFEARRAY(ICurve) Curve[]. Some SOLIDWORKS COM methods
                        // accept object at the signature level but inspect the element
                        // interface type inside the SAFEARRAY.
                        try
                        {
                            Curve[] typedCurveEntities = wireCurves.ToArray();
                            Body2 typedArrayWire = modeler.CreateWireBody(
                                (object)typedCurveEntities,
                                (int)swCreateWireBodyOptions_e.swCreateWireBodyByDefault) as Body2;
                            if (typedArrayWire != null)
                            {
                                object typedEdgesObject = typedArrayWire.GetEdges();
                                object typedVerticesObject = typedArrayWire.GetVertices();
                                Array typedEdgesArray = typedEdgesObject as Array;
                                Array typedVerticesArray = typedVerticesObject as Array;
                                MyPatternMapperAddin.WriteDiagnosticLog(
                                    "ANALYTIC WIRE TYPED ARRAY TEST: result=created; inputArrayType=" +
                                    typedCurveEntities.GetType().FullName +
                                    "; edgesType=" + (typedEdgesObject == null ? "null" : typedEdgesObject.GetType().FullName) +
                                    "; edgesCount=" + (typedEdgesArray != null ? typedEdgesArray.Length.ToString(CultureInfo.InvariantCulture) : "not-array") +
                                    "; verticesType=" + (typedVerticesObject == null ? "null" : typedVerticesObject.GetType().FullName) +
                                    "; verticesCount=" + (typedVerticesArray != null ? typedVerticesArray.Length.ToString(CultureInfo.InvariantCulture) : "not-array") + ".");
                            }
                            else
                            {
                                MyPatternMapperAddin.WriteDiagnosticLog(
                                    "ANALYTIC WIRE TYPED ARRAY TEST: result=NULL; inputArrayType=" +
                                    typedCurveEntities.GetType().FullName + ".");
                            }
                        }
                        catch (Exception typedArrayEx)
                        {
                            MyPatternMapperAddin.WriteDiagnosticLog(
                                "ANALYTIC WIRE TYPED ARRAY TEST: exception=" +
                                typedArrayEx.GetType().FullName + ": " + typedArrayEx.Message);
                        }

                        // Iteration 36: do not infer topology from a single cast.
                        // Record the actual COM return shapes and inspect each input curve
                        // independently, so we can distinguish a bad composite wire from
                        // a marshaling/inspection issue.
                        MyPatternMapperAddin.WriteDiagnosticLog(
                            "ANALYTIC WIRE OBJECT: clrType=" + ((object)analyticWire).GetType().FullName +
                            "; isComObject=" + Marshal.IsComObject(analyticWire).ToString() + ".");
                        try
                        {
                            object edgeObjects = analyticWire.GetEdges();
                            object vertexObjects = analyticWire.GetVertices();
                            Array edgeArray = edgeObjects as Array;
                            Array vertexArray = vertexObjects as Array;
                            MyPatternMapperAddin.WriteDiagnosticLog(
                                "ANALYTIC WIRE TOPOLOGY V2: edgesType=" +
                                (edgeObjects == null ? "null" : edgeObjects.GetType().FullName) +
                                "; edgesCount=" + (edgeArray != null ? edgeArray.Length.ToString(CultureInfo.InvariantCulture) : "not-array") +
                                "; verticesType=" + (vertexObjects == null ? "null" : vertexObjects.GetType().FullName) +
                                "; verticesCount=" + (vertexArray != null ? vertexArray.Length.ToString(CultureInfo.InvariantCulture) : "not-array") + ".");
                            if (edgeArray != null)
                            {
                                for (int ei = 0; ei < edgeArray.Length; ei++)
                                    MyPatternMapperAddin.WriteDiagnosticLog("ANALYTIC WIRE EDGE ITEM: index=" + ei.ToString(CultureInfo.InvariantCulture) +
                                        "; type=" + (edgeArray.GetValue(ei) == null ? "null" : edgeArray.GetValue(ei).GetType().FullName) + ".");
                            }
                            if (vertexArray != null)
                            {
                                for (int vi = 0; vi < vertexArray.Length; vi++)
                                    MyPatternMapperAddin.WriteDiagnosticLog("ANALYTIC WIRE VERTEX ITEM: index=" + vi.ToString(CultureInfo.InvariantCulture) +
                                        "; type=" + (vertexArray.GetValue(vi) == null ? "null" : vertexArray.GetValue(vi).GetType().FullName) + ".");
                            }
                        }
                        catch (Exception topologyEx)
                        {
                            MyPatternMapperAddin.WriteDiagnosticLog(
                                "ANALYTIC WIRE TOPOLOGY V2: inspection failed=" + topologyEx.GetType().FullName +
                                ": " + topologyEx.Message);
                        }

                        for (int ci = 0; ci < wireCurves.Count; ci++)
                        {
                            Curve diagnosticCurve = wireCurves[ci];
                            try
                            {
                                double startParam = 0.0, endParam = 0.0;
                                bool curveIsClosed = false, curveIsPeriodic = false;
                                diagnosticCurve.GetEndParams(out startParam, out endParam, out curveIsClosed, out curveIsPeriodic);
                                object startEval = diagnosticCurve.Evaluate2(startParam, 0);
                                object endEval = diagnosticCurve.Evaluate2(endParam, 0);
                                double[] sp = startEval as double[];
                                double[] ep = endEval as double[];
                                Body2 singleCurveWire = diagnosticCurve.CreateWireBody() as Body2;
                                int singleEdges = -1, singleVertices = -1;
                                if (singleCurveWire != null)
                                {
                                    Array sea = singleCurveWire.GetEdges() as Array;
                                    Array sva = singleCurveWire.GetVertices() as Array;
                                    singleEdges = sea != null ? sea.Length : -1;
                                    singleVertices = sva != null ? sva.Length : -1;
                                }
                                MyPatternMapperAddin.WriteDiagnosticLog(
                                    "ANALYTIC WIRE CURVE DIAGNOSTIC: index=" + (ci + 1).ToString(CultureInfo.InvariantCulture) +
                                    "; curveType=" + ((object)diagnosticCurve).GetType().FullName +
                                    "; start=" + (sp != null && sp.Length >= 3 ?
                                        "(" + (sp[0] * 1000.0).ToString("G10", CultureInfo.InvariantCulture) + "," + (sp[1] * 1000.0).ToString("G10", CultureInfo.InvariantCulture) + "," + (sp[2] * 1000.0).ToString("G10", CultureInfo.InvariantCulture) + ")" : "unknown") +
                                    "; end=" + (ep != null && ep.Length >= 3 ?
                                        "(" + (ep[0] * 1000.0).ToString("G10", CultureInfo.InvariantCulture) + "," + (ep[1] * 1000.0).ToString("G10", CultureInfo.InvariantCulture) + "," + (ep[2] * 1000.0).ToString("G10", CultureInfo.InvariantCulture) + ")" : "unknown") +
                                    "; singleWire=" + (singleCurveWire != null ? "created" : "NULL") +
                                    "; edges=" + singleEdges.ToString(CultureInfo.InvariantCulture) +
                                    "; vertices=" + singleVertices.ToString(CultureInfo.InvariantCulture) + ".");
                            }
                            catch (Exception curveDiagEx)
                            {
                                MyPatternMapperAddin.WriteDiagnosticLog("ANALYTIC WIRE CURVE DIAGNOSTIC: index=" +
                                    (ci + 1).ToString(CultureInfo.InvariantCulture) + "; exception=" +
                                    curveDiagEx.GetType().FullName + ": " + curveDiagEx.Message);
                            }
                        }
                    }
                }
                catch (Exception wireEx)
                {
                    MyPatternMapperAddin.WriteDiagnosticLog(
                        "ANALYTIC WIRE TEST: exception=" + wireEx.GetType().FullName + ": " + wireEx.Message);
                }

                // Iteration 57: diagnostic-only coplanarity and loop-order validation.
                // A closed wire can still be rejected as a planar trimming loop if one
                // or more analytic curves drift away from the support plane. Sample the
                // native curves directly; do not modify, project, reconnect, or tessellate them.
                try
                {
                    double planeMaxAbsDeviation = 0.0;
                    double planeSumSquaredDeviation = 0.0;
                    int planeSampleCount = 0;
                    int planeInvalidSamples = 0;
                    int planeNullCurves = 0;
                    double[] previousEnd = null;
                    double loopMaxGap = 0.0;

                    for (int diagnosticIndex = 0; diagnosticIndex < profileCurves.Count; diagnosticIndex++)
                    {
                        Curve diagnosticCurve = profileCurves[diagnosticIndex];
                        if (diagnosticCurve == null)
                        {
                            planeNullCurves++;
                            previousEnd = null; // null separates trimming loops in the API.
                            continue;
                        }

                        double startParameter = 0.0;
                        double endParameter = 0.0;
                        bool diagnosticClosed = false;
                        bool diagnosticPeriodic = false;
                        diagnosticCurve.GetEndParams(out startParameter, out endParameter,
                            out diagnosticClosed, out diagnosticPeriodic);

                        double[] startEval = diagnosticCurve.Evaluate2(startParameter, 0) as double[];
                        double[] endEval = diagnosticCurve.Evaluate2(endParameter, 0) as double[];
                        if (startEval == null || startEval.Length < 3 || endEval == null || endEval.Length < 3)
                        {
                            planeInvalidSamples++;
                            previousEnd = null;
                            MyPatternMapperAddin.WriteDiagnosticLog(
                                "ANALYTIC PLANE CHECK CURVE: index=" + (diagnosticIndex + 1).ToString(CultureInfo.InvariantCulture) +
                                "; endpointEvaluation=INVALID.");
                            continue;
                        }

                        if (previousEnd != null)
                        {
                            double gx = startEval[0] - previousEnd[0];
                            double gy = startEval[1] - previousEnd[1];
                            double gz = startEval[2] - previousEnd[2];
                            double gap = Math.Sqrt(gx * gx + gy * gy + gz * gz);
                            if (gap > loopMaxGap) loopMaxGap = gap;
                        }

                        double curveMaxDeviation = 0.0;
                        for (int sampleIndex = 0; sampleIndex <= 8; sampleIndex++)
                        {
                            double parameter = startParameter +
                                (endParameter - startParameter) * sampleIndex / 8.0;
                            double[] evaluated = diagnosticCurve.Evaluate2(parameter, 0) as double[];
                            if (evaluated == null || evaluated.Length < 3 ||
                                Double.IsNaN(evaluated[0]) || Double.IsNaN(evaluated[1]) || Double.IsNaN(evaluated[2]) ||
                                Double.IsInfinity(evaluated[0]) || Double.IsInfinity(evaluated[1]) || Double.IsInfinity(evaluated[2]))
                            {
                                planeInvalidSamples++;
                                continue;
                            }

                            double dx = evaluated[0] - root[0];
                            double dy = evaluated[1] - root[1];
                            double dz = evaluated[2] - root[2];
                            double signedDistance = dx * profilePlaneNormal[0] +
                                dy * profilePlaneNormal[1] + dz * profilePlaneNormal[2];
                            double absoluteDistance = Math.Abs(signedDistance);
                            if (absoluteDistance > curveMaxDeviation) curveMaxDeviation = absoluteDistance;
                            if (absoluteDistance > planeMaxAbsDeviation) planeMaxAbsDeviation = absoluteDistance;
                            planeSumSquaredDeviation += signedDistance * signedDistance;
                            planeSampleCount++;
                        }

                        MyPatternMapperAddin.WriteDiagnosticLog(
                            "ANALYTIC PLANE CHECK CURVE: index=" + (diagnosticIndex + 1).ToString(CultureInfo.InvariantCulture) +
                            "; maxPlaneDeviationMm=" + (curveMaxDeviation * 1000.0).ToString("G17", CultureInfo.InvariantCulture) +
                            "; closed=" + diagnosticClosed.ToString() + "; periodic=" + diagnosticPeriodic.ToString() + ".");
                        previousEnd = endEval;
                    }

                    double planeRmsDeviation = planeSampleCount > 0
                        ? Math.Sqrt(planeSumSquaredDeviation / planeSampleCount) : Double.NaN;
                    MyPatternMapperAddin.WriteDiagnosticLog(
                        "ANALYTIC PLANE CHECK SUMMARY: element=" + elementNumber.ToString(CultureInfo.InvariantCulture) +
                        "; curves=" + profileCurves.Count.ToString(CultureInfo.InvariantCulture) +
                        "; nullSeparators=" + planeNullCurves.ToString(CultureInfo.InvariantCulture) +
                        "; samples=" + planeSampleCount.ToString(CultureInfo.InvariantCulture) +
                        "; invalidSamples=" + planeInvalidSamples.ToString(CultureInfo.InvariantCulture) +
                        "; maxAbsDeviationMm=" + (planeMaxAbsDeviation * 1000.0).ToString("G17", CultureInfo.InvariantCulture) +
                        "; rmsDeviationMm=" + (planeRmsDeviation * 1000.0).ToString("G17", CultureInfo.InvariantCulture) +
                        "; sequentialEndpointMaxGapMm=" + (loopMaxGap * 1000.0).ToString("G17", CultureInfo.InvariantCulture) +
                        "; planeNormal=" + String.Join(",", profilePlaneNormal.Select(v => v.ToString("G17", CultureInfo.InvariantCulture))) +
                        "; diagnosticOnly=true; curvesUnchanged=true.");
                }
                catch (Exception planeDiagnosticEx)
                {
                    MyPatternMapperAddin.WriteDiagnosticLog(
                        "ANALYTIC PLANE CHECK: exception=" + planeDiagnosticEx.GetType().FullName +
                        ": " + planeDiagnosticEx.Message + "; diagnosticOnly=true.");
                }

                // CreateTrimmedSheet5 exposes Parasolid edge precision explicitly.
                // Use it for the built-in ellipse as well as custom analytic profiles:
                // previously shapeType=2 was accidentally omitted from this entire
                // sheet-creation block, so the standard ellipse could never reach extrusion.
                // Try a strict tolerance first, then the documented default (1e-5 m).
                // This is a controlled tolerance test, not a geometric connector or
                // a tessellation fallback; all supplied curves remain analytic.
                double[] sheetTolerancesMeters = { 1e-8, 1e-7, 1e-6, 1e-5 };
                for (int toleranceIndex = 0; toleranceIndex < sheetTolerancesMeters.Length; toleranceIndex++)
                {
                    double sheetTolerance = sheetTolerancesMeters[toleranceIndex];
                    try
                    {
                        profileSheet = plane.CreateTrimmedSheet5(
                            profileCurves.ToArray(), true, sheetTolerance) as Body2;
                        MyPatternMapperAddin.WriteDiagnosticLog(
                            "CUSTOM PROFILE SHEET5: result=" + (profileSheet != null ? "created" : "NULL") +
                            "; curveCount=" + profileCurves.Count.ToString(CultureInfo.InvariantCulture) +
                            "; toleranceMeters=" + sheetTolerance.ToString("G17", CultureInfo.InvariantCulture) +
                            "; preserveAnalyticCurves=true.");
                        if (profileSheet != null) break;
                    }
                    catch (Exception sheet5Ex)
                    {
                        MyPatternMapperAddin.WriteDiagnosticLog(
                            "CUSTOM PROFILE SHEET5: exception at tolerance=" +
                            sheetTolerance.ToString("G17", CultureInfo.InvariantCulture) + "; " +
                            sheet5Ex.GetType().FullName + ": " + sheet5Ex.Message);
                    }
                }
            }

            // Keep the established API path as a comparison/fallback for built-in
            // profiles and for custom profiles if the tolerance-aware call fails.
            if (profileSheet == null)
            {
                try
                {
                    profileSheet = plane.CreateTrimmedSheet4(profileCurves.ToArray(), true) as Body2;
                    MyPatternMapperAddin.WriteDiagnosticLog("CUSTOM PROFILE SHEET4: result=" +
                        (profileSheet != null ? "created" : "NULL") + "; curveCount=" +
                        profileCurves.Count.ToString(CultureInfo.InvariantCulture) + "; element=" +
                        elementNumber.ToString(CultureInfo.InvariantCulture));
                }
                catch (Exception sheet4Ex)
                {
                    MyPatternMapperAddin.WriteDiagnosticLog("CUSTOM PROFILE SHEET4: exception=" +
                        sheet4Ex.GetType().FullName + ": " + sheet4Ex.Message);
                }
            }
            MyPatternMapperAddin.WriteDiagnosticLog("CUSTOM PROFILE SHEET FINAL: result=" +
                (profileSheet != null ? "created" : "NULL") + "; curveCount=" +
                profileCurves.Count.ToString(CultureInfo.InvariantCulture) + "; element=" +
                elementNumber.ToString(CultureInfo.InvariantCulture));
            if (profileSheet == null)
                throw new Exception("SOLIDWORKS не смог создать плоский замкнутый профиль элемента №" + elementNumber +
                    ". Проверьте, что контуры замкнуты, не пересекаются сами с собой и не имеют разрывов.");

            MyPatternMapperAddin.WriteDiagnosticLog("EXTRUSION DIAGNOSTIC: element=" +
                elementNumber.ToString(CultureInfo.InvariantCulture) +
                "; curves=" + profileCurves.Count.ToString(CultureInfo.InvariantCulture) +
                "; root=(" + root[0].ToString("G17", CultureInfo.InvariantCulture) + "," +
                root[1].ToString("G17", CultureInfo.InvariantCulture) + "," +
                root[2].ToString("G17", CultureInfo.InvariantCulture) + ")" +
                "; profileNormal=(" + profilePlaneNormal[0].ToString("G17", CultureInfo.InvariantCulture) + "," +
                profilePlaneNormal[1].ToString("G17", CultureInfo.InvariantCulture) + "," +
                profilePlaneNormal[2].ToString("G17", CultureInfo.InvariantCulture) + ")" +
                "; extrusionAxis=(" + extrusionAxis[0].ToString("G17", CultureInfo.InvariantCulture) + "," +
                extrusionAxis[1].ToString("G17", CultureInfo.InvariantCulture) + "," +
                extrusionAxis[2].ToString("G17", CultureInfo.InvariantCulture) + ")" +
                "; length=" + extrusionLength.ToString("G17", CultureInfo.InvariantCulture) + " m.");

            Body2 extrudedBody = null;
            string primaryError = null;
            try
            {
                extrudedBody = modeler.CreateExtrudedBody(profileSheet, direction, extrusionLength) as Body2;
            }
            catch (Exception ex)
            {
                primaryError = ex.GetType().FullName + ": " + ex.Message;
            }

            if (extrudedBody != null)
            {
                MyPatternMapperAddin.WriteDiagnosticLog("EXTRUSION DIAGNOSTIC: primary direction succeeded; element=" +
                    elementNumber.ToString(CultureInfo.InvariantCulture) + ".");
                return extrudedBody;
            }

            MyPatternMapperAddin.WriteDiagnosticLog("EXTRUSION DIAGNOSTIC: primary direction returned null" +
                (String.IsNullOrEmpty(primaryError) ? "." : "; exception=" + primaryError));

            // Diagnostic-only reverse test. Do not use this body for the feature:
            // it would extend into the source part and could silently change boss/cut semantics.
            double[] reverseAxis = { -extrusionAxis[0], -extrusionAxis[1], -extrusionAxis[2] };
            MathVector reverseDirection = mathUtility.CreateVector(reverseAxis) as MathVector;
            if (reverseDirection != null)
            {
                try
                {
                    Body2 reverseTestBody = modeler.CreateExtrudedBody(profileSheet, reverseDirection, extrusionLength) as Body2;
                    MyPatternMapperAddin.WriteDiagnosticLog("EXTRUSION DIAGNOSTIC: reverse direction " +
                        (reverseTestBody != null ? "succeeded" : "also returned null") +
                        "; element=" + elementNumber.ToString(CultureInfo.InvariantCulture) +
                        ". Reverse test body is not used.");
                    if (reverseTestBody != null)
                        throw new Exception("SOLIDWORKS выдавливает профиль только в обратном направлении. " +
                            "Проверьте ориентацию плоского профиля и нормаль поверхности элемента №" + elementNumber + ".");
                }
                catch (Exception ex)
                {
                    if (ex.Message.StartsWith("SOLIDWORKS выдавливает профиль только", StringComparison.Ordinal))
                        throw;
                    MyPatternMapperAddin.WriteDiagnosticLog("EXTRUSION DIAGNOSTIC: reverse direction exception=" +
                        ex.GetType().FullName + ": " + ex.Message);
                }
            }

            throw new Exception("SOLIDWORKS не смог выдавить профиль элемента №" + elementNumber +
                ". Первое направление вернуло null" +
                (String.IsNullOrEmpty(primaryError) ? String.Empty : " (" + primaryError + ")") +
                ". Проверка контрольного круглого профиля записана в журнал.");
        }

        private static bool TryCreateStraightLineSketchExtrusion(
            ISldWorks swApp,
            Modeler modeler,
            List<Curve> profileCurves,
            double[] profileNormal,
            MathVector extrusionDirection,
            double extrusionLength,
            int elementNumber,
            out Body2 extrudedBody)
        {
            extrudedBody = null;
            if (swApp == null || modeler == null || profileCurves == null ||
                profileCurves.Count < 3 || profileNormal == null || profileNormal.Length < 3)
                return false;

            // This branch deliberately handles only one uninterrupted, line-only loop.
            // Do not reinterpret arcs, ellipses, or multiple loops as polygons.
            if (profileCurves.Any(c => c == null))
                return false;

            List<double[]> vertices = new List<double[]>(profileCurves.Count);
            List<double[]> starts = new List<double[]>(profileCurves.Count);
            List<double[]> ends = new List<double[]>(profileCurves.Count);

            try
            {
                for (int i = 0; i < profileCurves.Count; i++)
                {
                    Curve curve = profileCurves[i];
                    if (!Convert.ToBoolean(((dynamic)curve).IsLine(), CultureInfo.InvariantCulture))
                    {
                        MyPatternMapperAddin.WriteDiagnosticLog(
                            "CUSTOM STRAIGHT TRIM: skipped; non-line curve at index=" +
                            (i + 1).ToString(CultureInfo.InvariantCulture) + ".");
                        return false;
                    }

                    double startParam = 0.0;
                    double endParam = 0.0;
                    bool closed = false;
                    bool periodic = false;
                    if (!Convert.ToBoolean(((dynamic)curve).GetEndParams(
                        out startParam, out endParam, out closed, out periodic), CultureInfo.InvariantCulture))
                        throw new Exception("GetEndParams вернул false для линейного сегмента " + (i + 1) + ".");

                    double[] start = ((dynamic)curve).Evaluate2(startParam, 0) as double[];
                    double[] end = ((dynamic)curve).Evaluate2(endParam, 0) as double[];
                    if (start == null || end == null || start.Length < 3 || end.Length < 3)
                        throw new Exception("Не удалось получить конечные точки линейного сегмента " + (i + 1) + ".");

                    starts.Add(new double[] { start[0], start[1], start[2] });
                    ends.Add(new double[] { end[0], end[1], end[2] });
                    vertices.Add(new double[] { start[0], start[1], start[2] });
                }

                const double endpointToleranceMeters = 1e-7; // 0.0001 mm
                double maxGapMeters = 0.0;
                for (int i = 0; i < ends.Count; i++)
                {
                    double[] a = ends[i];
                    double[] b = starts[(i + 1) % starts.Count];
                    double dx = a[0] - b[0];
                    double dy = a[1] - b[1];
                    double dz = a[2] - b[2];
                    double gap = Math.Sqrt(dx * dx + dy * dy + dz * dz);
                    if (gap > maxGapMeters) maxGapMeters = gap;
                    if (gap > endpointToleranceMeters)
                    {
                        MyPatternMapperAddin.WriteDiagnosticLog(
                            "CUSTOM STRAIGHT TRIM: skipped; loop gap=" +
                            (gap * 1000.0).ToString("G17", CultureInfo.InvariantCulture) +
                            " mm at edge=" + (i + 1).ToString(CultureInfo.InvariantCulture) + ".");
                        return false;
                    }
                }

                double[] points = new double[vertices.Count * 3];
                for (int i = 0; i < vertices.Count; i++)
                {
                    points[i * 3] = vertices[i][0];
                    points[i * 3 + 1] = vertices[i][1];
                    points[i * 3 + 2] = vertices[i][2];
                }

                PartDoc activePart = swApp.ActiveDoc as PartDoc;
                if (activePart == null)
                    throw new Exception("Для прямолинейного эскиза требуется активный документ Part.");

                Body2 surfaceContainer = activePart.ICreateNewBody2();
                if (surfaceContainer == null)
                    throw new Exception("ICreateNewBody2 не создал контейнер поверхности.");

                bool trimCreated = surfaceContainer.CreatePlanarTrimSurfaceDLL(
                    (object)points, (object)profileNormal);
                MyPatternMapperAddin.WriteDiagnosticLog(
                    "CUSTOM STRAIGHT PLANAR TRIM: result=" + (trimCreated ? "SUCCESS" : "FALSE") +
                    "; vertices=" + vertices.Count.ToString(CultureInfo.InvariantCulture) +
                    "; maxEndpointGapMm=" + (maxGapMeters * 1000.0).ToString("G17", CultureInfo.InvariantCulture) +
                    "; exactLineSegments=true; tessellation=false; element=" +
                    elementNumber.ToString(CultureInfo.InvariantCulture) + ".");
                if (!trimCreated)
                    throw new Exception("CreatePlanarTrimSurfaceDLL вернул false для замкнутого линейного эскиза элемента №" + elementNumber + ".");

                Body2 temporarySheetBody = surfaceContainer.ICreateTempBodyFromSurfaces();
                if (temporarySheetBody == null)
                    throw new Exception("ICreateTempBodyFromSurfaces вернул null для линейного эскиза элемента №" + elementNumber + ".");

                extrudedBody = modeler.CreateExtrudedBody(
                    temporarySheetBody, extrusionDirection, extrusionLength) as Body2;
                MyPatternMapperAddin.WriteDiagnosticLog(
                    "CUSTOM STRAIGHT PLANAR EXTRUSION: result=" +
                    (extrudedBody != null ? "SUCCESS" : "NULL") +
                    "; element=" + elementNumber.ToString(CultureInfo.InvariantCulture) + ".");
                if (extrudedBody == null)
                    throw new Exception("CreateExtrudedBody вернул null для линейного эскиза элемента №" + elementNumber + ".");
                return true;
            }
            catch (Exception ex)
            {
                MyPatternMapperAddin.WriteDiagnosticLog(
                    "CUSTOM STRAIGHT PLANAR TRIM ERROR: element=" +
                    elementNumber.ToString(CultureInfo.InvariantCulture) + "; " +
                    ex.GetType().FullName + ": " + ex.Message);
                throw;
            }
        }

        private static void CloseAnalyticProfileWireGaps(Modeler modeler, List<Curve> curves, int elementNumber)
        {
            if (modeler == null || curves == null || curves.Count == 0) return;

            List<Curve> rebuilt = new List<Curve>();
            List<Curve> loop = new List<Curve>();
            int connectorCount = 0;
            double joinToleranceMeters = JoinToleranceMm * 0.001;
            // Iteration 42 canonicalizes sub-0.0005 mm shared endpoints before
            // curve creation. This method remains a guard for larger gaps and
            // does not create degenerate connector edges for machine-precision noise.
            double negligibleGapMeters = 5e-7; // 0.0005 mm

            Action closeLoop = delegate
            {
                if (loop.Count == 0) return;
                for (int i = 0; i < loop.Count; i++)
                {
                    Curve current = loop[i];
                    Curve next = loop[(i + 1) % loop.Count];
                    rebuilt.Add(current);

                    dynamic currentNative = current;
                    dynamic nextNative = next;
                    double currentStart = 0.0, currentEnd = 0.0;
                    double nextStart = 0.0, nextEnd = 0.0;
                    bool currentClosed = false, currentPeriodic = false;
                    bool nextClosed = false, nextPeriodic = false;
                    if (!Convert.ToBoolean(currentNative.GetEndParams(out currentStart, out currentEnd,
                        out currentClosed, out currentPeriodic), CultureInfo.InvariantCulture) ||
                        !Convert.ToBoolean(nextNative.GetEndParams(out nextStart, out nextEnd,
                        out nextClosed, out nextPeriodic), CultureInfo.InvariantCulture))
                        throw new Exception("Не удалось получить концы аналитических кривых при замыкании профиля элемента №" + elementNumber + ".");

                    double[] endPoint = currentNative.Evaluate2(currentEnd, 0) as double[];
                    double[] nextPoint = nextNative.Evaluate2(nextStart, 0) as double[];
                    if (endPoint == null || nextPoint == null || endPoint.Length < 3 || nextPoint.Length < 3)
                        throw new Exception("Не удалось вычислить концы аналитических кривых при замыкании профиля элемента №" + elementNumber + ".");

                    double dx = nextPoint[0] - endPoint[0];
                    double dy = nextPoint[1] - endPoint[1];
                    double dz = nextPoint[2] - endPoint[2];
                    double gapMeters = Math.Sqrt(dx * dx + dy * dy + dz * dz);
                    if (gapMeters <= negligibleGapMeters)
                    {
                        MyPatternMapperAddin.WriteDiagnosticLog("PROFILE WIRE MICRO-GAP IGNORED: element=" +
                            elementNumber.ToString(CultureInfo.InvariantCulture) +
                            "; gap=" + (gapMeters * 1000.0).ToString("G9", CultureInfo.InvariantCulture) +
                            " мм; below 0.0005 mm threshold; no connector edge created.");
                        continue;
                    }
                    if (gapMeters > joinToleranceMeters)
                        throw new Exception("Разрыв аналитического профиля элемента №" + elementNumber +
                            " превышает допуск соединения: " + (gapMeters * 1000.0).ToString("G9", CultureInfo.InvariantCulture) + " мм.");

                    double[] lineStart = { endPoint[0], endPoint[1], endPoint[2] };
                    double[] lineDirection = { dx, dy, dz };
                    Curve connector = modeler.ICreateLine(ref lineStart[0], ref lineDirection[0]) as Curve;
                    if (connector != null)
                        connector = connector.CreateTrimmedCurve2(
                            endPoint[0], endPoint[1], endPoint[2],
                            nextPoint[0], nextPoint[1], nextPoint[2]) as Curve;
                    if (connector == null)
                        throw new Exception("Не удалось создать аналитический соединительный сегмент длиной " +
                            (gapMeters * 1000.0).ToString("G9", CultureInfo.InvariantCulture) +
                            " мм в профиле элемента №" + elementNumber + ".");
                    rebuilt.Add(connector);
                    connectorCount++;
                    MyPatternMapperAddin.WriteDiagnosticLog("PROFILE WIRE CONNECTOR: element=" +
                        elementNumber.ToString(CultureInfo.InvariantCulture) +
                        "; gap=" + (gapMeters * 1000.0).ToString("G9", CultureInfo.InvariantCulture) +
                        " мм; analytic line connector added.");
                }
                loop.Clear();
            };

            for (int i = 0; i < curves.Count; i++)
            {
                if (curves[i] == null)
                {
                    closeLoop();
                    rebuilt.Add(null);
                }
                else
                {
                    loop.Add(curves[i]);
                }
            }
            closeLoop();

            curves.Clear();
            curves.AddRange(rebuilt);
            MyPatternMapperAddin.WriteDiagnosticLog("PROFILE WIRE CLOSURE: element=" +
                elementNumber.ToString(CultureInfo.InvariantCulture) +
                "; analytic connectors=" + connectorCount.ToString(CultureInfo.InvariantCulture) +
                "; original conic curves preserved; polygon fallback not used.");
        }

        private static void LogProfileCurveContinuity(List<Curve> curves, int elementNumber)
        {
            List<double[][]> endpoints = new List<double[][]>();
            List<int> sourceIndices = new List<int>();
            for (int i = 0; i < curves.Count; i++)
            {
                Curve curve = curves[i];
                if (curve == null)
                {
                    endpoints.Add(null);
                    sourceIndices.Add(i + 1);
                    MyPatternMapperAddin.WriteDiagnosticLog("PROFILE WIRE: element=" +
                        elementNumber.ToString(CultureInfo.InvariantCulture) +
                        "; curveIndex=" + (i + 1).ToString(CultureInfo.InvariantCulture) + "; loop separator.");
                    continue;
                }

                try
                {
                    dynamic nativeCurve = curve;
                    double start = 0.0, end = 0.0;
                    bool closed = false, periodic = false;
                    bool gotParams = Convert.ToBoolean(nativeCurve.GetEndParams(
                        out start, out end, out closed, out periodic), CultureInfo.InvariantCulture);
                    if (!gotParams)
                        throw new Exception("GetEndParams returned false");
                    double[] p0 = nativeCurve.Evaluate2(start, 0) as double[];
                    double[] p1 = nativeCurve.Evaluate2(end, 0) as double[];
                    if (p0 == null || p1 == null || p0.Length < 3 || p1.Length < 3)
                        throw new Exception("Evaluate2 did not return 3D endpoints");
                    endpoints.Add(new double[][] { p0, p1 });
                    sourceIndices.Add(i + 1);
                    MyPatternMapperAddin.WriteDiagnosticLog("PROFILE WIRE: element=" +
                        elementNumber.ToString(CultureInfo.InvariantCulture) +
                        "; curveIndex=" + (i + 1).ToString(CultureInfo.InvariantCulture) +
                        "; start=(" + (p0[0] * 1000.0).ToString("G9", CultureInfo.InvariantCulture) + "," +
                        (p0[1] * 1000.0).ToString("G9", CultureInfo.InvariantCulture) + "," +
                        (p0[2] * 1000.0).ToString("G9", CultureInfo.InvariantCulture) + ") mm" +
                        "; end=(" + (p1[0] * 1000.0).ToString("G9", CultureInfo.InvariantCulture) + "," +
                        (p1[1] * 1000.0).ToString("G9", CultureInfo.InvariantCulture) + "," +
                        (p1[2] * 1000.0).ToString("G9", CultureInfo.InvariantCulture) + ") mm" +
                        "; closed=" + closed.ToString() + "; periodic=" + periodic.ToString());
                }
                catch (Exception ex)
                {
                    endpoints.Add(null);
                    sourceIndices.Add(i + 1);
                    MyPatternMapperAddin.WriteDiagnosticLog("PROFILE WIRE: element=" +
                        elementNumber.ToString(CultureInfo.InvariantCulture) +
                        "; curveIndex=" + (i + 1).ToString(CultureInfo.InvariantCulture) +
                        "; endpoint inspection failed: " + ex.GetType().FullName + ": " + ex.Message);
                }
            }

            for (int i = 0; i < endpoints.Count; i++)
            {
                if (endpoints[i] == null) continue;
                int next = i + 1;
                while (next < endpoints.Count && endpoints[next] == null) next++;
                if (next >= endpoints.Count)
                {
                    next = 0;
                    while (next < endpoints.Count && endpoints[next] == null) next++;
                }
                if (next >= endpoints.Count || endpoints[next] == null) continue;
                double[] endA = endpoints[i][1];
                double[] startB = endpoints[next][0];
                double[] endB = endpoints[next][1];
                double[] startA = endpoints[i][0];
                double direct = Math.Sqrt(Math.Pow(endA[0] - startB[0], 2) +
                    Math.Pow(endA[1] - startB[1], 2) + Math.Pow(endA[2] - startB[2], 2)) * 1000.0;
                double reversed = Math.Sqrt(Math.Pow(endA[0] - endB[0], 2) +
                    Math.Pow(endA[1] - endB[1], 2) + Math.Pow(endA[2] - endB[2], 2)) * 1000.0;
                MyPatternMapperAddin.WriteDiagnosticLog("PROFILE WIRE GAP: element=" +
                    elementNumber.ToString(CultureInfo.InvariantCulture) +
                    "; curve=" + sourceIndices[i].ToString(CultureInfo.InvariantCulture) +
                    "->" + sourceIndices[next].ToString(CultureInfo.InvariantCulture) +
                    "; end-to-next-start=" + direct.ToString("G9", CultureInfo.InvariantCulture) +
                    " мм; end-to-next-end=" + reversed.ToString("G9", CultureInfo.InvariantCulture) + " мм.");
            }
        }

        // The editor and contour topology are strictly 2D. This helper only
        // inspects a native curve created by SOLIDWORKS and projects its endpoints
        // back onto the sketch plane before deciding whether its direction is correct.
        private static Curve EnsureNativeCurveDirection2D(Curve curve, PointF expectedStart,
            PointF expectedEnd, double[] root, double[] frameU, double[] frameV,
            double scale, PointF anchor, int elementNumber, int segmentNumber)
        {
            if (curve == null) return null;
            dynamic native = curve;
            double t0 = 0.0, t1 = 0.0;
            bool closed = false, periodic = false;
            if (!Convert.ToBoolean(native.GetEndParams(out t0, out t1, out closed, out periodic),
                CultureInfo.InvariantCulture))
                throw new Exception("Не удалось прочитать параметры кривой для проверки направления 2D-контура.");

            double[] a = native.Evaluate2(t0, 0) as double[];
            double[] b = native.Evaluate2(t1, 0) as double[];
            if (a == null || b == null || a.Length < 3 || b.Length < 3)
                throw new Exception("Не удалось вычислить концы кривой для проверки направления 2D-контура.");

            double unit = scale * 0.001;
            if (Math.Abs(unit) < 1e-15)
                throw new Exception("Некорректный масштаб при проверке направления 2D-контура.");

            Func<double[], PointF> projectToSketch = delegate (double[] p)
            {
                double dx = p[0] - root[0];
                double dy = p[1] - root[1];
                double dz = p[2] - root[2];
                double x = (dx * frameU[0] + dy * frameU[1] + dz * frameU[2]) / unit + anchor.X;
                double y = (dx * frameV[0] + dy * frameV[1] + dz * frameV[2]) / unit + anchor.Y;
                return new PointF((float)x, (float)y);
            };

            PointF actualStart = projectToSketch(a);
            PointF actualEnd = projectToSketch(b);
            double forward = Distance(actualStart, expectedStart) + Distance(actualEnd, expectedEnd);
            double backward = Distance(actualStart, expectedEnd) + Distance(actualEnd, expectedStart);
            double tolerance = Math.Max(JoinToleranceMm * 2.0, 0.002);

            if (forward <= backward && forward <= tolerance)
                return curve;

            if (backward < forward && backward <= tolerance)
            {
                Curve reversed = native.ReverseCurve() as Curve;
                if (reversed == null)
                    throw new Exception("Не удалось развернуть направление нативной кривой в 2D-контуре, элемент №" +
                        elementNumber + ", сегмент №" + segmentNumber + ".");
                return reversed;
            }

            throw new Exception("Нативная кривая не совпала с ожидаемыми концами 2D-эскиза. Элемент №" +
                elementNumber + ", сегмент №" + segmentNumber +
                "; ошибка прямого направления=" + forward.ToString("G9", CultureInfo.InvariantCulture) +
                " мм; обратного=" + backward.ToString("G9", CultureInfo.InvariantCulture) + " мм.");
        }

        private static bool IsSingleFullCustomEllipse(string encodedGeometry)
        {
            if (String.IsNullOrWhiteSpace(encodedGeometry)) return false;
            List<Sketch2DEntity> entities = SketchGeometryCodec.Deserialize(encodedGeometry);
            return entities != null && entities.Count == 1 && entities[0] != null &&
                !entities[0].Construction && entities[0].Kind == "ellipse" &&
                entities[0].Points != null && entities[0].Points.Count >= 3;
        }

        private static double[] ReverseEvaluateUv(Surface plane, double[] point, int elementNumber,
            string pointLabel)
        {
            object raw = plane.ReverseEvaluate(point[0], point[1], point[2]);
            double[] uv = raw as double[];
            if (uv == null || uv.Length < 2)
                throw new Exception("ReverseEvaluate не вернул UV для " + pointLabel +
                    " эллипса элемента №" + elementNumber + ".");
            if (Double.IsNaN(uv[0]) || Double.IsNaN(uv[1]) ||
                Double.IsInfinity(uv[0]) || Double.IsInfinity(uv[1]))
                throw new Exception("ReverseEvaluate вернул некорректные UV для " + pointLabel +
                    " эллипса элемента №" + elementNumber + ".");
            return new double[] { uv[0], uv[1] };
        }

        private static Body2 CreateExactUvEllipseExtrusion(ISldWorks swApp, Modeler modeler,
            double[] root, double[] planeNormal, double[] extrusionAxis, MathVector extrusionDirection,
            double extrusionLength, int shapeType, double scale, string encodedGeometry,
            double anchorXmm, double anchorYmm, double[] frameU, double[] frameV, int elementNumber)
        {
            PartDoc part = swApp.ActiveDoc as PartDoc;
            if (part == null)
                throw new Exception("UV-эксперимент эллипса требует активного документа детали (Part).");

            double[] center = (double[])root.Clone();
            double[] axisA = new double[3];
            double[] axisB = new double[3];
            string sourceDescription;

            if (shapeType == 2)
            {
                double major = 0.0004 * scale;
                double minor = 0.0002 * scale;
                for (int k = 0; k < 3; k++)
                {
                    axisA[k] = frameU[k] * major;
                    axisB[k] = frameV[k] * minor;
                }
                sourceDescription = "built-in-ellipse";
            }
            else
            {
                List<Sketch2DEntity> entities = SketchGeometryCodec.Deserialize(encodedGeometry);
                if (entities == null || entities.Count != 1 || entities[0] == null ||
                    entities[0].Construction || entities[0].Kind != "ellipse" ||
                    entities[0].Points == null || entities[0].Points.Count < 3)
                    throw new Exception("UV-маршрут поддерживает только один полный пользовательский эллипс.");

                PointF c = entities[0].Points[0];
                PointF a = entities[0].Points[1];
                PointF b = entities[0].Points[2];
                double ax = a.X - c.X, ay = a.Y - c.Y;
                double bx = b.X - c.X, by = b.Y - c.Y;
                double ra = Math.Sqrt(ax * ax + ay * ay);
                double rb = Math.Sqrt(bx * bx + by * by);
                double dot = ax * bx + ay * by;
                if (ra <= 1e-6 || rb <= 1e-6 || Math.Abs(dot) > ra * rb * 1e-3)
                    throw new Exception("Полуоси пользовательского эллипса вырождены или не перпендикулярны.");

                center = LocalToModel(root, frameU, frameV, c, scale, new PointF((float)anchorXmm, (float)anchorYmm));
                for (int k = 0; k < 3; k++)
                {
                    axisA[k] = (frameU[k] * ax + frameV[k] * ay) * scale * 0.001;
                    axisB[k] = (frameU[k] * bx + frameV[k] * by) * scale * 0.001;
                }
                sourceDescription = "custom-full-ellipse";
            }

            Body2 surfaceContainer = part.ICreateNewBody2();
            if (surfaceContainer == null)
                throw new Exception("ICreateNewBody2 не создал временный контейнер для UV-эллипса.");

            Surface basePlane = null;
            try
            {
                basePlane = surfaceContainer.CreatePlanarSurface((object)root, (object)planeNormal) as Surface;
            }
            catch (Exception createPlaneEx)
            {
                throw new Exception("CreatePlanarSurface завершился ошибкой для UV-эллипса: " +
                    createPlaneEx.GetType().Name + ": " + createPlaneEx.Message);
            }
            if (basePlane == null)
                throw new Exception("CreatePlanarSurface вернул NULL для UV-эллипса.");

            // Four exact rational quadratic arcs. Each is a 90-degree conic segment:
            // order=3, three control points, six clamped knots, dimension=3 (U,V,W).
            const int curveCount = 4;
            int[] orders = { 3, 3, 3, 3 };
            int[] dimensions = { 3, 3, 3, 3 };
            int[] periodic = { 0, 0, 0, 0 };
            int[] knotCounts = { 6, 6, 6, 6 };
            int[] controlCounts = { 3, 3, 3, 3 };
            double[] knots = new double[curveCount * 6];
            double[] controlData = new double[curveCount * 9];
            double weight = Math.Sqrt(0.5);
            double maxJoinGap = 0.0;

            Func<double, double, double, double[]> ellipsePoint = delegate (double ca, double sb, double divisor)
            {
                return new double[] {
                    center[0] + (axisA[0] * ca + axisB[0] * sb) / divisor,
                    center[1] + (axisA[1] * ca + axisB[1] * sb) / divisor,
                    center[2] + (axisA[2] * ca + axisB[2] * sb) / divisor
                };
            };

            double[][] uvStarts = new double[curveCount][];
            double[][] uvEnds = new double[curveCount][];
            for (int arc = 0; arc < curveCount; arc++)
            {
                double a0 = arc * Math.PI * 0.5;
                double a1 = (arc + 1) * Math.PI * 0.5;
                double am = (a0 + a1) * 0.5;
                double[] p0 = ellipsePoint(Math.Cos(a0), Math.Sin(a0), 1.0);
                double[] p1 = ellipsePoint(Math.Cos(am), Math.Sin(am), weight);
                double[] p2 = ellipsePoint(Math.Cos(a1), Math.Sin(a1), 1.0);
                double[] uv0 = ReverseEvaluateUv(basePlane, p0, elementNumber, "start");
                double[] uv1 = ReverseEvaluateUv(basePlane, p1, elementNumber, "control");
                double[] uv2 = ReverseEvaluateUv(basePlane, p2, elementNumber, "end");
                uvStarts[arc] = uv0;
                uvEnds[arc] = uv2;

                int knotOffset = arc * 6;
                knots[knotOffset + 0] = 0.0;
                knots[knotOffset + 1] = 0.0;
                knots[knotOffset + 2] = 0.0;
                knots[knotOffset + 3] = 1.0;
                knots[knotOffset + 4] = 1.0;
                knots[knotOffset + 5] = 1.0;

                int cp = arc * 9;
                controlData[cp + 0] = uv0[0]; controlData[cp + 1] = uv0[1]; controlData[cp + 2] = 1.0;
                controlData[cp + 3] = uv1[0]; controlData[cp + 4] = uv1[1]; controlData[cp + 5] = weight;
                controlData[cp + 6] = uv2[0]; controlData[cp + 7] = uv2[1]; controlData[cp + 8] = 1.0;
            }

            for (int arc = 0; arc < curveCount; arc++)
            {
                double[] end = uvEnds[arc];
                double[] next = uvStarts[(arc + 1) % curveCount];
                double du = end[0] - next[0], dv = end[1] - next[1];
                double gap = Math.Sqrt(du * du + dv * dv);
                if (gap > maxJoinGap) maxJoinGap = gap;
            }

            MyPatternMapperAddin.WriteDiagnosticLog(
                "UV ELLIPSE PREPARED: element=" + elementNumber.ToString(CultureInfo.InvariantCulture) +
                "; source=" + sourceDescription + "; curves=4; order=3; dimension=3(X,Y,Weight); " +
                "quarterSweepDeg=90; exactRationalConics=true; uvJoinGap=" +
                maxJoinGap.ToString("G17", CultureInfo.InvariantCulture) + ".");

            bool loopAdded = false;
            try
            {
                loopAdded = basePlane.AddTrimmingLoop2(curveCount,
                    (object)orders, (object)dimensions, (object)periodic,
                    (object)knotCounts, (object)controlCounts,
                    (object)knots, (object)controlData, null);
            }
            catch (Exception addLoopEx)
            {
                MyPatternMapperAddin.WriteDiagnosticLog("UV ELLIPSE ADD LOOP: exception=" +
                    addLoopEx.GetType().FullName + ": " + addLoopEx.Message + ".");
                throw;
            }
            MyPatternMapperAddin.WriteDiagnosticLog("UV ELLIPSE ADD LOOP: result=" +
                (loopAdded ? "SUCCESS" : "FALSE") + "; curves=4; rational=true.");
            if (!loopAdded)
                throw new Exception("AddTrimmingLoop2 не смог добавить точный UV-контур эллипса элемента №" + elementNumber + ".");

            bool trimmed = false;
            try { trimmed = surfaceContainer.CreateTrimmedSurface(); }
            catch (Exception trimEx)
            {
                MyPatternMapperAddin.WriteDiagnosticLog("UV ELLIPSE CREATE TRIMMED SURFACE: exception=" +
                    trimEx.GetType().FullName + ": " + trimEx.Message + ".");
                throw;
            }
            MyPatternMapperAddin.WriteDiagnosticLog("UV ELLIPSE CREATE TRIMMED SURFACE: result=" +
                (trimmed ? "SUCCESS" : "FALSE") + ".");
            if (!trimmed)
                throw new Exception("CreateTrimmedSurface не смог создать поверхность эллипса элемента №" + elementNumber + ".");

            Body2 temporarySheet = null;
            try { temporarySheet = surfaceContainer.ICreateTempBodyFromSurfaces(); }
            catch (Exception tempBodyEx)
            {
                throw new Exception("ICreateTempBodyFromSurfaces завершился ошибкой: " +
                    tempBodyEx.GetType().Name + ": " + tempBodyEx.Message);
            }
            MyPatternMapperAddin.WriteDiagnosticLog("UV ELLIPSE TEMP SHEET: result=" +
                (temporarySheet != null ? "SUCCESS" : "NULL") + "; persistentBody=false.");
            if (temporarySheet == null)
                throw new Exception("Не удалось сформировать временное листовое тело UV-эллипса.");

            Body2 extruded = null;
            try { extruded = modeler.CreateExtrudedBody(temporarySheet, extrusionDirection, extrusionLength) as Body2; }
            catch (Exception extrudeEx)
            {
                throw new Exception("CreateExtrudedBody завершился ошибкой для UV-эллипса: " +
                    extrudeEx.GetType().Name + ": " + extrudeEx.Message);
            }
            MyPatternMapperAddin.WriteDiagnosticLog("UV ELLIPSE EXTRUSION: result=" +
                (extruded != null ? "SUCCESS" : "NULL") + "; source=" + sourceDescription +
                "; tessellation=false.");
            if (extruded == null)
                throw new Exception("CreateExtrudedBody вернул NULL для UV-эллипса элемента №" + elementNumber + ".");
            return extruded;
        }

        private sealed class MixedUvSourceSegment
        {
            public Sketch2DEntity Entity;
            public PointF A;
            public PointF B;
            public bool Reverse;
            public bool Used;
            public int Kind; // 0=line, 1=ellipse arc, 2=Catmull-Rom spline, 3=circular arc
        }

        private sealed class MixedUvBezier
        {
            public int Order;
            public PointF[] Controls;
            public double[] Weights;
        }

        public static bool CanBuildMixedUvContourPreview(string encodedGeometry)
        {
            // Public preview gate intentionally shares the exact candidate predicate
            // used by CreateExtrudedToolBody, so preview and final feature dispatch
            // cannot silently disagree about supported mixed profile entity kinds.
            return IsMixedUvContourCandidate(encodedGeometry);
        }

        private static bool IsMixedUvContourCandidate(string encodedGeometry)
        {
            if (String.IsNullOrWhiteSpace(encodedGeometry)) return false;
            List<Sketch2DEntity> es = SketchGeometryCodec.Deserialize(encodedGeometry);
            if (es == null || es.Count < 2) return false;
            bool hasCurve = false;
            for (int i = 0; i < es.Count; i++)
            {
                Sketch2DEntity e = es[i];
                if (e == null || e.Construction) continue;
                if (e.Kind == "ellipseArc" && e.Points != null && e.Points.Count >= 5) hasCurve = true;
                else if (e.Kind == "arc" && e.Points != null && e.Points.Count >= 3) hasCurve = true;
                else if (e.Kind == "spline" && e.Points != null && e.Points.Count >= 2) hasCurve = true;
                else if (e.Kind != "line" && e.Kind != "chain" && e.Kind != "poly") return false;
            }
            return hasCurve;
        }

        private static Body2 CreateMixedUvContourExtrusion(ISldWorks swApp, Modeler modeler,
            double[] root, double[] planeNormal, MathVector extrusionDirection, double extrusionLength,
            string encodedGeometry, double scale, double anchorXmm, double anchorYmm,
            double[] frameU, double[] frameV, int elementNumber)
        {
            PartDoc part = swApp.ActiveDoc as PartDoc;
            if (part == null) throw new Exception("Смешанный UV-контур требует активной детали (Part).");
            List<Sketch2DEntity> entities = SketchGeometryCodec.Deserialize(encodedGeometry);
            if (entities == null) throw new Exception("Не удалось прочитать геометрию смешанного контура.");
            List<MixedUvSourceSegment> source = new List<MixedUvSourceSegment>();
            int splineEntities = 0, ellipseEntities = 0, circularArcEntities = 0;
            for (int i = 0; i < entities.Count; i++)
            {
                Sketch2DEntity e = entities[i];
                if (e == null || e.Construction || e.Points == null) continue;
                if (e.Kind == "line" && e.Points.Count >= 2)
                    source.Add(new MixedUvSourceSegment { Entity = e, A = e.Points[0], B = e.Points[1], Kind = 0 });
                else if (e.Kind == "chain" && e.Points.Count >= 2)
                {
                    for (int j = 0; j < e.Points.Count - 1; j++)
                        source.Add(new MixedUvSourceSegment { Entity = e, A = e.Points[j], B = e.Points[j + 1], Kind = 0 });
                }
                else if (e.Kind == "poly" && e.Points.Count >= 3)
                {
                    for (int j = 0; j < e.Points.Count; j++)
                        source.Add(new MixedUvSourceSegment { Entity = e, A = e.Points[j], B = e.Points[(j + 1) % e.Points.Count], Kind = 0 });
                }
                else if (e.Kind == "ellipseArc" && e.Points.Count >= 5)
                {
                    source.Add(new MixedUvSourceSegment { Entity = e, A = e.Points[3], B = e.Points[4], Kind = 1 });
                    ellipseEntities++;
                }
                else if (e.Kind == "arc" && e.Points.Count >= 3)
                {
                    source.Add(new MixedUvSourceSegment { Entity = e, A = e.Points[1], B = e.Points[2], Kind = 3 });
                    circularArcEntities++;
                }
                else if (e.Kind == "spline" && e.Points.Count >= 2)
                {
                    double a, b;
                    if (!TryGetSplineRangeForMixedUv(e, out a, out b)) { a = 0.0; b = e.Points.Count - 1.0; }
                    source.Add(new MixedUvSourceSegment { Entity = e, A = EvaluateCatmullRomForMixedUv(e.Points, a), B = EvaluateCatmullRomForMixedUv(e.Points, b), Kind = 2 });
                    splineEntities++;
                }
                else throw new Exception("Смешанный UV-маршрут пока не поддерживает объект '" + e.Kind + "' (элемент " + elementNumber + ").");
            }
            if (source.Count < 2) throw new Exception("Для смешанного UV-контура требуется не менее двух сегментов.");

            // Assemble one closed contour by endpoint connectivity. No endpoint is
            // moved or snapped; the tolerance is used only to establish adjacency.
            List<MixedUvSourceSegment> ordered = new List<MixedUvSourceSegment>();
            MixedUvSourceSegment first = source[0]; first.Used = true; ordered.Add(first);
            PointF contourStart = first.A, tail = first.B;
            double maxJoinMm = 0.0;
            for (int guard = 0; guard < source.Count + 2; guard++)
            {
                double gap = Distance(tail, contourStart);
                if (gap <= JoinToleranceMm) { maxJoinMm = Math.Max(maxJoinMm, gap); break; }
                int found = -1; bool rev = false; double best = Double.MaxValue;
                for (int j = 0; j < source.Count; j++) if (!source[j].Used)
                {
                    double da = Distance(source[j].A, tail), db = Distance(source[j].B, tail);
                    if (da < best && da <= JoinToleranceMm) { best = da; found = j; rev = false; }
                    if (db < best && db <= JoinToleranceMm) { best = db; found = j; rev = true; }
                }
                if (found < 0) throw new Exception("Смешанный контур не замкнут: разрыв у сегмента " + ordered.Count + ", остаток " + Distance(tail, contourStart).ToString("G9", CultureInfo.InvariantCulture) + " мм.");
                MixedUvSourceSegment next = source[found]; next.Used = true; next.Reverse = rev; ordered.Add(next);
                double join = Distance(tail, rev ? next.B : next.A); maxJoinMm = Math.Max(maxJoinMm, join);
                tail = rev ? next.A : next.B;
            }
            if (ordered.Count != source.Count || Distance(tail, contourStart) > JoinToleranceMm)
                throw new Exception("Смешанный UV-маршрут поддерживает один полностью замкнутый контур; найдены несвязанные или открытые сегменты.");

            List<MixedUvBezier> curves = new List<MixedUvBezier>();
            int splineSpans = 0, ellipseSpans = 0;
            for (int i = 0; i < ordered.Count; i++)
            {
                MixedUvSourceSegment seg = ordered[i];
                if (seg.Kind == 0)
                {
                    PointF a = seg.Reverse ? seg.B : seg.A, b = seg.Reverse ? seg.A : seg.B;
                    curves.Add(new MixedUvBezier { Order = 2, Controls = new PointF[] { a, b }, Weights = new double[] { 1, 1 } });
                }
                else if (seg.Kind == 1)
                {
                    List<MixedUvBezier> arcs = BuildEllipseArcBezier(seg.Entity, seg.Reverse);
                    curves.AddRange(arcs); ellipseSpans += arcs.Count;
                }
                else if (seg.Kind == 3)
                {
                    List<MixedUvBezier> arcs = BuildCircularArcBezier(seg.Entity, seg.Reverse);
                    curves.AddRange(arcs);
                }
                else
                {
                    List<MixedUvBezier> spans = BuildCatmullBezier(seg.Entity, seg.Reverse);
                    curves.AddRange(spans); splineSpans += spans.Count;
                }
            }
            if (curves.Count < 2) throw new Exception("После разбиения смешанного контура получено слишком мало UV-кривых.");

            Body2 container = part.ICreateNewBody2();
            if (container == null) throw new Exception("ICreateNewBody2 вернул NULL для смешанного UV-контура.");
            Surface plane = container.CreatePlanarSurface((object)root, (object)planeNormal) as Surface;
            if (plane == null) throw new Exception("CreatePlanarSurface вернул NULL для смешанного UV-контура.");

            List<int> orders = new List<int>(), dims = new List<int>(), periodic = new List<int>(), knotCounts = new List<int>(), cpCounts = new List<int>();
            List<double> knots = new List<double>(), data = new List<double>();
            PointF anchor = new PointF((float)anchorXmm, (float)anchorYmm);
            for (int i = 0; i < curves.Count; i++)
            {
                MixedUvBezier c = curves[i];
                int cp = c.Controls.Length;
                orders.Add(c.Order); dims.Add(c.Order == 3 ? 3 : 2); periodic.Add(0);
                knotCounts.Add(c.Order == 2 ? 4 : (c.Order == 3 ? 6 : 8)); cpCounts.Add(cp);
                if (c.Order == 2) { knots.Add(0); knots.Add(0); knots.Add(1); knots.Add(1); }
                else if (c.Order == 3) { knots.Add(0); knots.Add(0); knots.Add(0); knots.Add(1); knots.Add(1); knots.Add(1); }
                else { knots.Add(0); knots.Add(0); knots.Add(0); knots.Add(0); knots.Add(1); knots.Add(1); knots.Add(1); knots.Add(1); }
                for (int j = 0; j < cp; j++)
                {
                    double[] p3 = LocalToModel(root, frameU, frameV, c.Controls[j], scale, anchor);
                    double[] uv = ReverseEvaluateUv(plane, p3, elementNumber, "mixed-curve-control");
                    double w = (c.Weights != null && j < c.Weights.Length) ? c.Weights[j] : 1.0;
                    data.Add(uv[0]); data.Add(uv[1]); if (dims[dims.Count - 1] == 3) data.Add(w);
                }
            }
            MyPatternMapperAddin.WriteDiagnosticLog("MIXED UV PREPARED: element=" + elementNumber + "; sourceSegments=" + ordered.Count + "; uvCurves=" + curves.Count + "; ellipseArcs=" + ellipseEntities + "; ellipseSpans=" + ellipseSpans + "; circularArcs=" + circularArcEntities + "; splines=" + splineEntities + "; splineSpans=" + splineSpans + "; maxJoinGapMm=" + maxJoinMm.ToString("G17", CultureInfo.InvariantCulture) + "; exactBezierAndConics=true; tessellation=false.");
            bool added = plane.AddTrimmingLoop2(curves.Count, (object)orders.ToArray(), (object)dims.ToArray(), (object)periodic.ToArray(), (object)knotCounts.ToArray(), (object)cpCounts.ToArray(), (object)knots.ToArray(), (object)data.ToArray(), null);
            MyPatternMapperAddin.WriteDiagnosticLog("MIXED UV ADD LOOP: result=" + (added ? "SUCCESS" : "FALSE") + "; curves=" + curves.Count + ".");
            if (!added) throw new Exception("AddTrimmingLoop2 не смог добавить смешанный UV-контур элемента №" + elementNumber + ".");
            bool trimmed = container.CreateTrimmedSurface();
            MyPatternMapperAddin.WriteDiagnosticLog("MIXED UV TRIMMED SURFACE: result=" + (trimmed ? "SUCCESS" : "FALSE") + ".");
            if (!trimmed) throw new Exception("CreateTrimmedSurface не смог создать смешанный контур элемента №" + elementNumber + ".");
            Body2 sheet = container.ICreateTempBodyFromSurfaces();
            MyPatternMapperAddin.WriteDiagnosticLog("MIXED UV TEMP SHEET: result=" + (sheet != null ? "SUCCESS" : "NULL") + ".");
            if (sheet == null) throw new Exception("ICreateTempBodyFromSurfaces вернул NULL для смешанного контура.");
            Body2 result = modeler.CreateExtrudedBody(sheet, extrusionDirection, extrusionLength) as Body2;
            MyPatternMapperAddin.WriteDiagnosticLog("MIXED UV EXTRUSION: result=" + (result != null ? "SUCCESS" : "NULL") + "; tessellation=false.");
            if (result == null) throw new Exception("CreateExtrudedBody вернул NULL для смешанного контура.");
            return result;
        }

        public static Body2 CreateMixedUvContourSheet(ISldWorks swApp, Modeler modeler,
            double[] root, double[] planeNormal,
            string encodedGeometry, double scale, double anchorXmm, double anchorYmm,
            double[] frameU, double[] frameV, int elementNumber)
        {
            PartDoc part = swApp.ActiveDoc as PartDoc;
            if (part == null) throw new Exception("Смешанный UV-контур требует активной детали (Part).");
            List<Sketch2DEntity> entities = SketchGeometryCodec.Deserialize(encodedGeometry);
            if (entities == null) throw new Exception("Не удалось прочитать геометрию смешанного контура.");
            List<MixedUvSourceSegment> source = new List<MixedUvSourceSegment>();
            int splineEntities = 0, ellipseEntities = 0, circularArcEntities = 0;
            for (int i = 0; i < entities.Count; i++)
            {
                Sketch2DEntity e = entities[i];
                if (e == null || e.Construction || e.Points == null) continue;
                if (e.Kind == "line" && e.Points.Count >= 2)
                    source.Add(new MixedUvSourceSegment { Entity = e, A = e.Points[0], B = e.Points[1], Kind = 0 });
                else if (e.Kind == "chain" && e.Points.Count >= 2)
                {
                    for (int j = 0; j < e.Points.Count - 1; j++)
                        source.Add(new MixedUvSourceSegment { Entity = e, A = e.Points[j], B = e.Points[j + 1], Kind = 0 });
                }
                else if (e.Kind == "poly" && e.Points.Count >= 3)
                {
                    for (int j = 0; j < e.Points.Count; j++)
                        source.Add(new MixedUvSourceSegment { Entity = e, A = e.Points[j], B = e.Points[(j + 1) % e.Points.Count], Kind = 0 });
                }
                else if (e.Kind == "ellipseArc" && e.Points.Count >= 5)
                {
                    source.Add(new MixedUvSourceSegment { Entity = e, A = e.Points[3], B = e.Points[4], Kind = 1 });
                    ellipseEntities++;
                }
                else if (e.Kind == "arc" && e.Points.Count >= 3)
                {
                    source.Add(new MixedUvSourceSegment { Entity = e, A = e.Points[1], B = e.Points[2], Kind = 3 });
                    circularArcEntities++;
                }
                else if (e.Kind == "spline" && e.Points.Count >= 2)
                {
                    double a, b;
                    if (!TryGetSplineRangeForMixedUv(e, out a, out b)) { a = 0.0; b = e.Points.Count - 1.0; }
                    source.Add(new MixedUvSourceSegment { Entity = e, A = EvaluateCatmullRomForMixedUv(e.Points, a), B = EvaluateCatmullRomForMixedUv(e.Points, b), Kind = 2 });
                    splineEntities++;
                }
                else throw new Exception("Смешанный UV-маршрут пока не поддерживает объект '" + e.Kind + "' (элемент " + elementNumber + ").");
            }
            if (source.Count < 2) throw new Exception("Для смешанного UV-контура требуется не менее двух сегментов.");

            // Assemble one closed contour by endpoint connectivity. No endpoint is
            // moved or snapped; the tolerance is used only to establish adjacency.
            List<MixedUvSourceSegment> ordered = new List<MixedUvSourceSegment>();
            MixedUvSourceSegment first = source[0]; first.Used = true; ordered.Add(first);
            PointF contourStart = first.A, tail = first.B;
            double maxJoinMm = 0.0;
            for (int guard = 0; guard < source.Count + 2; guard++)
            {
                double gap = Distance(tail, contourStart);
                if (gap <= JoinToleranceMm) { maxJoinMm = Math.Max(maxJoinMm, gap); break; }
                int found = -1; bool rev = false; double best = Double.MaxValue;
                for (int j = 0; j < source.Count; j++) if (!source[j].Used)
                {
                    double da = Distance(source[j].A, tail), db = Distance(source[j].B, tail);
                    if (da < best && da <= JoinToleranceMm) { best = da; found = j; rev = false; }
                    if (db < best && db <= JoinToleranceMm) { best = db; found = j; rev = true; }
                }
                if (found < 0) throw new Exception("Смешанный контур не замкнут: разрыв у сегмента " + ordered.Count + ", остаток " + Distance(tail, contourStart).ToString("G9", CultureInfo.InvariantCulture) + " мм.");
                MixedUvSourceSegment next = source[found]; next.Used = true; next.Reverse = rev; ordered.Add(next);
                double join = Distance(tail, rev ? next.B : next.A); maxJoinMm = Math.Max(maxJoinMm, join);
                tail = rev ? next.A : next.B;
            }
            if (ordered.Count != source.Count || Distance(tail, contourStart) > JoinToleranceMm)
                throw new Exception("Смешанный UV-маршрут поддерживает один полностью замкнутый контур; найдены несвязанные или открытые сегменты.");

            List<MixedUvBezier> curves = new List<MixedUvBezier>();
            int splineSpans = 0, ellipseSpans = 0;
            for (int i = 0; i < ordered.Count; i++)
            {
                MixedUvSourceSegment seg = ordered[i];
                if (seg.Kind == 0)
                {
                    PointF a = seg.Reverse ? seg.B : seg.A, b = seg.Reverse ? seg.A : seg.B;
                    curves.Add(new MixedUvBezier { Order = 2, Controls = new PointF[] { a, b }, Weights = new double[] { 1, 1 } });
                }
                else if (seg.Kind == 1)
                {
                    List<MixedUvBezier> arcs = BuildEllipseArcBezier(seg.Entity, seg.Reverse);
                    curves.AddRange(arcs); ellipseSpans += arcs.Count;
                }
                else if (seg.Kind == 3)
                {
                    List<MixedUvBezier> arcs = BuildCircularArcBezier(seg.Entity, seg.Reverse);
                    curves.AddRange(arcs);
                }
                else
                {
                    List<MixedUvBezier> spans = BuildCatmullBezier(seg.Entity, seg.Reverse);
                    curves.AddRange(spans); splineSpans += spans.Count;
                }
            }
            if (curves.Count < 2) throw new Exception("После разбиения смешанного контура получено слишком мало UV-кривых.");

            Body2 container = part.ICreateNewBody2();
            if (container == null) throw new Exception("ICreateNewBody2 вернул NULL для смешанного UV-контура.");
            Surface plane = container.CreatePlanarSurface((object)root, (object)planeNormal) as Surface;
            if (plane == null) throw new Exception("CreatePlanarSurface вернул NULL для смешанного UV-контура.");

            List<int> orders = new List<int>(), dims = new List<int>(), periodic = new List<int>(), knotCounts = new List<int>(), cpCounts = new List<int>();
            List<double> knots = new List<double>(), data = new List<double>();
            PointF anchor = new PointF((float)anchorXmm, (float)anchorYmm);
            for (int i = 0; i < curves.Count; i++)
            {
                MixedUvBezier c = curves[i];
                int cp = c.Controls.Length;
                orders.Add(c.Order); dims.Add(c.Order == 3 ? 3 : 2); periodic.Add(0);
                knotCounts.Add(c.Order == 2 ? 4 : (c.Order == 3 ? 6 : 8)); cpCounts.Add(cp);
                if (c.Order == 2) { knots.Add(0); knots.Add(0); knots.Add(1); knots.Add(1); }
                else if (c.Order == 3) { knots.Add(0); knots.Add(0); knots.Add(0); knots.Add(1); knots.Add(1); knots.Add(1); }
                else { knots.Add(0); knots.Add(0); knots.Add(0); knots.Add(0); knots.Add(1); knots.Add(1); knots.Add(1); knots.Add(1); }
                for (int j = 0; j < cp; j++)
                {
                    double[] p3 = LocalToModel(root, frameU, frameV, c.Controls[j], scale, anchor);
                    double[] uv = ReverseEvaluateUv(plane, p3, elementNumber, "mixed-curve-control");
                    double w = (c.Weights != null && j < c.Weights.Length) ? c.Weights[j] : 1.0;
                    data.Add(uv[0]); data.Add(uv[1]); if (dims[dims.Count - 1] == 3) data.Add(w);
                }
            }
            MyPatternMapperAddin.WriteDiagnosticLog("MIXED UV PREPARED: element=" + elementNumber + "; sourceSegments=" + ordered.Count + "; uvCurves=" + curves.Count + "; ellipseArcs=" + ellipseEntities + "; ellipseSpans=" + ellipseSpans + "; circularArcs=" + circularArcEntities + "; splines=" + splineEntities + "; splineSpans=" + splineSpans + "; maxJoinGapMm=" + maxJoinMm.ToString("G17", CultureInfo.InvariantCulture) + "; exactBezierAndConics=true; tessellation=false.");
            bool added = plane.AddTrimmingLoop2(curves.Count, (object)orders.ToArray(), (object)dims.ToArray(), (object)periodic.ToArray(), (object)knotCounts.ToArray(), (object)cpCounts.ToArray(), (object)knots.ToArray(), (object)data.ToArray(), null);
            MyPatternMapperAddin.WriteDiagnosticLog("MIXED UV ADD LOOP: result=" + (added ? "SUCCESS" : "FALSE") + "; curves=" + curves.Count + ".");
            if (!added) throw new Exception("AddTrimmingLoop2 не смог добавить смешанный UV-контур элемента №" + elementNumber + ".");
            bool trimmed = container.CreateTrimmedSurface();
            MyPatternMapperAddin.WriteDiagnosticLog("MIXED UV TRIMMED SURFACE: result=" + (trimmed ? "SUCCESS" : "FALSE") + ".");
            if (!trimmed) throw new Exception("CreateTrimmedSurface не смог создать смешанный контур элемента №" + elementNumber + ".");
            Body2 sheet = container.ICreateTempBodyFromSurfaces();
            MyPatternMapperAddin.WriteDiagnosticLog("MIXED UV TEMP SHEET: result=" + (sheet != null ? "SUCCESS" : "NULL") + ".");
            if (sheet == null) throw new Exception("ICreateTempBodyFromSurfaces вернул NULL для смешанного контура.");
            MyPatternMapperAddin.WriteDiagnosticLog("MIXED UV CONTOUR SHEET: result=SUCCESS; boundaryOnly=true; tessellation=false.");
            return sheet;
        }


        private static List<MixedUvBezier> BuildEllipseArcBezier(Sketch2DEntity e, bool reverse)
        {
            PointF c = e.Points[0], u = e.Points[1], v = e.Points[2], p0 = reverse ? e.Points[4] : e.Points[3], p1 = reverse ? e.Points[3] : e.Points[4];
            double ux = u.X - c.X, uy = u.Y - c.Y, vx = v.X - c.X, vy = v.Y - c.Y;
            double det = ux * vy - uy * vx;
            if (Math.Abs(det) < 1e-10) throw new Exception("Вырождена матрица полуосей дуги эллипса.");
            Func<PointF, double> angle = delegate (PointF p) { double x = p.X - c.X, y = p.Y - c.Y; double a = (x * vy - y * vx) / det, b = (ux * y - uy * x) / det; return Math.Atan2(b, a); };
            double a0 = angle(p0), a1 = angle(p1), sweep = a1 - a0;
            if (!reverse) { while (sweep <= 0) sweep += Math.PI * 2; } else { while (sweep >= 0) sweep -= Math.PI * 2; }
            if (Math.Abs(sweep) > Math.PI * 2 + 1e-6) throw new Exception("Недопустимый угол дуги эллипса.");
            int count = Math.Max(1, (int)Math.Ceiling(Math.Abs(sweep) / (Math.PI * 0.5)));
            List<MixedUvBezier> result = new List<MixedUvBezier>();
            for (int i = 0; i < count; i++)
            {
                double a = a0 + sweep * i / count, b = a0 + sweep * (i + 1) / count, m = (a + b) * 0.5, w = Math.Cos((b - a) * 0.5);
                Func<double, double, double, PointF> pt = delegate (double ca, double sb, double div) { return new PointF((float)(c.X + (ux * ca + vx * sb) / div), (float)(c.Y + (uy * ca + vy * sb) / div)); };
                result.Add(new MixedUvBezier { Order = 3, Controls = new PointF[] { pt(Math.Cos(a), Math.Sin(a), 1), pt(Math.Cos(m), Math.Sin(m), w), pt(Math.Cos(b), Math.Sin(b), 1) }, Weights = new double[] { 1, w, 1 } });
            }
            return result;
        }

        // A circular arc is represented exactly by rational quadratic Bezier
        // spans (at most 90 degrees each); no sampled/polyline approximation.
        // The editor's Evaluate() convention defines arc sweep counter-clockwise.
        private static List<MixedUvBezier> BuildCircularArcBezier(Sketch2DEntity e, bool reverse)
        {
            if (e == null || e.Points == null || e.Points.Count < 3)
                throw new Exception("Недостаточно данных для круговой дуги.");

            PointF center = e.Points[0];
            PointF start = reverse ? e.Points[2] : e.Points[1];
            PointF end = reverse ? e.Points[1] : e.Points[2];

            double sx = start.X - center.X;
            double sy = start.Y - center.Y;
            double ex = end.X - center.X;
            double ey = end.Y - center.Y;
            double r0 = Math.Sqrt(sx * sx + sy * sy);
            double r1 = Math.Sqrt(ex * ex + ey * ey);
            if (r0 <= 1e-9 || r1 <= 1e-9)
                throw new Exception("Радиус круговой дуги слишком мал.");
            if (Math.Abs(r0 - r1) > Math.Max(1e-5, Math.Max(r0, r1) * 1e-4))
                throw new Exception("Начальная и конечная точки круговой дуги имеют разные радиусы.");

            double radius = (r0 + r1) * 0.5;
            double a0 = Math.Atan2(sy, sx);
            double a1 = Math.Atan2(ey, ex);
            double sweep = a1 - a0;

            if (!reverse)
            {
                while (sweep <= 0.0) sweep += Math.PI * 2.0;
            }
            else
            {
                while (sweep >= 0.0) sweep -= Math.PI * 2.0;
            }

            if (Math.Abs(sweep) <= 1e-10)
                throw new Exception("У круговой дуги нулевой угол.");
            if (Math.Abs(sweep) > Math.PI * 2.0 + 1e-6)
                throw new Exception("Недопустимый угол круговой дуги.");

            int count = Math.Max(1, (int)Math.Ceiling(Math.Abs(sweep) / (Math.PI * 0.5)));
            List<MixedUvBezier> result = new List<MixedUvBezier>();
            for (int i = 0; i < count; i++)
            {
                double a = a0 + sweep * i / count;
                double b = a0 + sweep * (i + 1) / count;
                double mid = (a + b) * 0.5;
                double weight = Math.Cos((b - a) * 0.5);
                if (weight <= 1e-10)
                    throw new Exception("Не удалось построить рациональный сегмент круговой дуги.");

                PointF p0 = new PointF(
                    (float)(center.X + radius * Math.Cos(a)),
                    (float)(center.Y + radius * Math.Sin(a)));
                PointF p1 = new PointF(
                    (float)(center.X + radius * Math.Cos(mid) / weight),
                    (float)(center.Y + radius * Math.Sin(mid) / weight));
                PointF p2 = new PointF(
                    (float)(center.X + radius * Math.Cos(b)),
                    (float)(center.Y + radius * Math.Sin(b)));

                result.Add(new MixedUvBezier
                {
                    Order = 3,
                    Controls = new PointF[] { p0, p1, p2 },
                    Weights = new double[] { 1.0, weight, 1.0 }
                });
            }
            return result;
        }

        // These helpers live in SketchProfileBuilder deliberately. The editor's
        // similarly named methods are private members of SketchEditorForm and
        // therefore cannot be called from this geometry builder.
        private static bool TryGetSplineRangeForMixedUv(Sketch2DEntity entity, out double start, out double end)
        {
            start = 0.0;
            end = entity == null || entity.Points == null ? 0.0 : Math.Max(0, entity.Points.Count - 1);
            const string trimTag = "@TRIM_SPLINE@";
            if (entity == null || String.IsNullOrEmpty(entity.Text) ||
                !entity.Text.StartsWith(trimTag + "|", StringComparison.Ordinal))
                return false;

            string[] fields = entity.Text.Split('|');
            double a, b;
            if (fields.Length != 3 ||
                !Double.TryParse(fields[1], NumberStyles.Float, CultureInfo.InvariantCulture, out a) ||
                !Double.TryParse(fields[2], NumberStyles.Float, CultureInfo.InvariantCulture, out b) ||
                b - a <= 1e-9)
                return false;

            double max = Math.Max(0, entity.Points.Count - 1);
            start = Math.Max(0.0, Math.Min(max, a));
            end = Math.Max(start, Math.Min(max, b));
            return end - start > 1e-9;
        }

        private static PointF EvaluateCatmullRomForMixedUv(IList<PointF> control, double parameter)
        {
            if (control == null || control.Count == 0) return PointF.Empty;
            if (control.Count == 1) return control[0];

            double max = control.Count - 1.0;
            parameter = Math.Max(0.0, Math.Min(max, parameter));
            int span = Math.Min(control.Count - 2, (int)Math.Floor(parameter));
            double t = parameter - span, t2 = t * t, t3 = t2 * t;
            PointF p0 = control[Math.Max(0, span - 1)];
            PointF p1 = control[span];
            PointF p2 = control[span + 1];
            PointF p3 = control[Math.Min(control.Count - 1, span + 2)];

            double x = 0.5 * ((2 * p1.X) + (-p0.X + p2.X) * t +
                (2 * p0.X - 5 * p1.X + 4 * p2.X - p3.X) * t2 +
                (-p0.X + 3 * p1.X - 3 * p2.X + p3.X) * t3);
            double y = 0.5 * ((2 * p1.Y) + (-p0.Y + p2.Y) * t +
                (2 * p0.Y - 5 * p1.Y + 4 * p2.Y - p3.Y) * t2 +
                (-p0.Y + 3 * p1.Y - 3 * p2.Y + p3.Y) * t3);
            return new PointF((float)x, (float)y);
        }

        private static List<MixedUvBezier> BuildCatmullBezier(Sketch2DEntity e, bool reverse)
        {
            double start, end; if (!TryGetSplineRangeForMixedUv(e, out start, out end)) { start = 0; end = e.Points.Count - 1.0; }
            List<MixedUvBezier> result = new List<MixedUvBezier>();
            int first = (int)Math.Floor(start), last = (int)Math.Ceiling(end);
            for (int span = first; span < last; span++)
            {
                double lo = Math.Max(start, span) - span, hi = Math.Min(end, span + 1.0) - span;
                if (hi - lo <= 1e-10) continue;
                PointF p0 = e.Points[Math.Max(0, span - 1)], p1 = e.Points[span], p2 = e.Points[span + 1], p3 = e.Points[Math.Min(e.Points.Count - 1, span + 2)];
                PointF b0 = p1;
                PointF b1 = new PointF((float)(p1.X + (-p0.X + p2.X) / 6.0), (float)(p1.Y + (-p0.Y + p2.Y) / 6.0));
                PointF b2 = new PointF((float)(p2.X - (p3.X - p1.X) / 6.0), (float)(p2.Y - (p3.Y - p1.Y) / 6.0));
                PointF b3 = p2;
                PointF[] sub = ExtractCubicBezier(new PointF[] { b0, b1, b2, b3 }, lo, hi);
                if (reverse) Array.Reverse(sub);
                result.Add(new MixedUvBezier { Order = 4, Controls = sub, Weights = new double[] { 1, 1, 1, 1 } });
            }
            if (reverse) result.Reverse();
            return result;
        }

        private static PointF[] ExtractCubicBezier(PointF[] p, double t0, double t1)
        {
            PointF[] left, right;
            SplitCubicBezier(p, t1, out left, out right);
            if (t0 <= 1e-12) return left;
            PointF[] discard, segment;
            SplitCubicBezier(left, t0 / t1, out discard, out segment);
            return segment;
        }

        private static void SplitCubicBezier(PointF[] p, double t, out PointF[] left, out PointF[] right)
        {
            PointF a = LerpPoint(p[0], p[1], t), b = LerpPoint(p[1], p[2], t), c = LerpPoint(p[2], p[3], t);
            PointF d = LerpPoint(a, b, t), e = LerpPoint(b, c, t), f = LerpPoint(d, e, t);
            left = new PointF[] { p[0], a, d, f }; right = new PointF[] { f, e, c, p[3] };
        }

        private static PointF LerpPoint(PointF a, PointF b, double t)
        { return new PointF((float)(a.X + (b.X - a.X) * t), (float)(a.Y + (b.Y - a.Y) * t)); }

        public static bool AppendAnalyticCustomCurveLoops(Modeler modeler, List<Curve> target,
            string encodedGeometry, double[] root, double[] frameU, double[] frameV,
            double scale, PointF anchor, int elementNumber)
        {
            List<Sketch2DEntity> entities = SketchGeometryCodec.Deserialize(encodedGeometry);
            // Ensure legacy V1-V4 sketches also have a current endpoint graph
            // before canonical coordinates are collected for native curve creation.
            ContourNodeModel.Synchronize(entities, 0.015f);

            // A single closed circle is the most common native-editor profile.
            // Its geometric centroid is its center, so the profile must be
            // created at the operation's anchor (root), not at a separately
            // reconstructed center from the legacy point-pair representation.
            // This also uses the same canonical circle construction as the
            // proven circular-profile control below.
            if (entities.Count == 1 && entities[0] != null &&
                !entities[0].Construction && entities[0].Kind == "circle" &&
                entities[0].Points != null && entities[0].Points.Count >= 2)
            {
                PointF circleCenter = entities[0].Points[0];
                double radiusMm = Distance(circleCenter, entities[0].Points[1]);
                if (radiusMm <= 1e-6 || Double.IsNaN(radiusMm) || Double.IsInfinity(radiusMm))
                    throw new Exception("Радиус окружности эскиза слишком мал или некорректен.");

                double centerAnchorOffsetMm = Distance(circleCenter, anchor);
                Curve singleCircle = modeler.CreateEllipse(
                    root, radiusMm * scale * 0.001, radiusMm * scale * 0.001,
                    frameU, frameV) as Curve;
                if (singleCircle == null)
                    throw new Exception("SOLIDWORKS не смог создать замкнутую окружность профиля из нативного эскиза.");

                target.Add(singleCircle);
                MyPatternMapperAddin.WriteDiagnosticLog(
                    "ANALYTIC SINGLE CIRCLE ANCHOR FIX: element=" +
                    elementNumber.ToString(CultureInfo.InvariantCulture) +
                    "; radius=" + (radiusMm * scale).ToString("G9", CultureInfo.InvariantCulture) +
                    " мм; centerAnchorOffset=" + centerAnchorOffsetMm.ToString("G9", CultureInfo.InvariantCulture) +
                    " мм; profileCenter=operationRoot; nativeCircle=true.");
                return true;
            }

            // Iteration 41: all profile curves are passed as native SOLIDWORKS
            // analytic curves. No sampled-polyline fallback is permitted here.
            // Long conic arcs may be split into multiple analytic curve pieces;
            // this changes parameter intervals, not the underlying geometry.
            bool onlyClosedConics = entities.Count > 0;
            List<Curve> completeConics = new List<Curve>();
            for (int i = 0; i < entities.Count; i++)
            {
                Sketch2DEntity entity = entities[i];
                if (entity == null || entity.Construction || entity.Points == null || entity.Points.Count == 0)
                    continue;

                List<PointF> pts = entity.Points;
                if (entity.Kind == "circle" && pts.Count >= 2)
                {
                    PointF center = pts[0];
                    double radiusMm = Distance(center, pts[1]);
                    if (radiusMm <= 1e-6)
                        throw new Exception("Радиус окружности эскиза слишком мал (объект " + (i + 1) + ").");
                    double[] center3 = LocalToModel(root, frameU, frameV, center, scale, anchor);
                    double radiusMeters = radiusMm * scale * 0.001;
                    Curve circle = modeler.CreateEllipse(center3, radiusMeters, radiusMeters, frameU, frameV) as Curve;
                    if (circle == null)
                        throw new Exception("SOLIDWORKS не смог создать аналитическую окружность профиля (объект " + (i + 1) + ").");
                    completeConics.Add(circle);
                }
                else if (entity.Kind == "ellipse" && pts.Count >= 3)
                {
                    PointF center = pts[0];
                    double ux = pts[1].X - center.X, uy = pts[1].Y - center.Y;
                    double vx = pts[2].X - center.X, vy = pts[2].Y - center.Y;
                    double ru = Math.Sqrt(ux * ux + uy * uy);
                    double rv = Math.Sqrt(vx * vx + vy * vy);
                    double dot = ux * vx + uy * vy;
                    if (ru <= 1e-6 || rv <= 1e-6 || Math.Abs(dot) > ru * rv * 1e-3)
                        throw new Exception("Полуоси эллипса эскиза вырождены или не перпендикулярны (объект " + (i + 1) + ").");

                    double[] center3 = LocalToModel(root, frameU, frameV, center, scale, anchor);
                    double[] axisU3 = {
                        (frameU[0] * ux + frameV[0] * uy) / ru,
                        (frameU[1] * ux + frameV[1] * uy) / ru,
                        (frameU[2] * ux + frameV[2] * uy) / ru
                    };
                    double[] axisV3 = {
                        (frameU[0] * vx + frameV[0] * vy) / rv,
                        (frameU[1] * vx + frameV[1] * vy) / rv,
                        (frameU[2] * vx + frameV[2] * vy) / rv
                    };
                    double[] majorAxis = axisU3;
                    double[] minorAxis = axisV3;
                    if (rv > ru)
                    {
                        majorAxis = axisV3;
                        minorAxis = new double[] { -axisU3[0], -axisU3[1], -axisU3[2] };
                    }
                    Curve ellipse = modeler.CreateEllipse(center3, Math.Max(ru, rv) * scale * 0.001,
                        Math.Min(ru, rv) * scale * 0.001, majorAxis, minorAxis) as Curve;
                    if (ellipse == null)
                        throw new Exception("SOLIDWORKS не смог создать аналитический эллипс профиля (объект " + (i + 1) + ").");
                    completeConics.Add(ellipse);
                }
                else
                {
                    onlyClosedConics = false;
                    break;
                }
            }

            if (onlyClosedConics && completeConics.Count > 0)
            {
                for (int i = 0; i < completeConics.Count; i++)
                {
                    if (i > 0) target.Add(null);
                    target.Add(completeConics[i]);
                }
                MyPatternMapperAddin.WriteDiagnosticLog("ANALYTIC CLOSED CONICS: element=" +
                    elementNumber.ToString(CultureInfo.InvariantCulture) +
                    "; nativeCurves=" + completeConics.Count.ToString(CultureInfo.InvariantCulture) +
                    "; source circle/ellipse entities kept analytic; polygon fallback skipped.");
                return true;
            }

            List<AnalyticProfileSegment> segments = new List<AnalyticProfileSegment>();
            for (int i = 0; i < entities.Count; i++)
            {
                Sketch2DEntity entity = entities[i];
                if (entity == null || entity.Construction || entity.Points == null || entity.Points.Count == 0) continue;
                List<PointF> pts = entity.Points;
                if (entity.Kind == "line" && pts.Count >= 2)
                {
                    segments.Add(new AnalyticProfileSegment { Entity = entity, A = pts[0], B = pts[1], IsLine = true });
                }
                else if (entity.Kind == "chain" && pts.Count >= 2)
                {
                    for (int j = 0; j < pts.Count - 1; j++)
                        segments.Add(new AnalyticProfileSegment { Entity = entity, A = pts[j], B = pts[j + 1], IsLine = true });
                }
                else if (entity.Kind == "ellipseArc" && pts.Count >= 5)
                {
                    PointF c = pts[0], u = pts[1], v = pts[2];
                    double det = (u.X - c.X) * (v.Y - c.Y) - (u.Y - c.Y) * (v.X - c.X);
                    if (Math.Abs(det) < 1e-10 || Distance(pts[3], pts[4]) <= 1e-6f)
                        throw new Exception("Параметры аналитической дуги эскиза вырождены (объект " + (i + 1) + ").");
                    segments.Add(new AnalyticProfileSegment { Entity = entity, A = pts[3], B = pts[4], IsLine = false });
                }
                else if (entity.Kind == "circle" && pts.Count >= 2)
                {
                    // A complete circle mixed with open segments is not yet
                    // assembled into the same mixed loop; avoid silently
                    // polygonizing it through this analytic-segment path.
                    return false;
                }
                else if (entity.Kind == "poly" && pts.Count >= 3)
                {
                    for (int j = 0; j < pts.Count; j++)
                        segments.Add(new AnalyticProfileSegment { Entity = entity, A = pts[j], B = pts[(j + 1) % pts.Count], IsLine = true });
                }
                else
                {
                    // Preserve existing support for text, rectangles, full
                    // ellipses and legacy arcs via the established contour path.
                    return false;
                }
            }
            // A closed contour made only from straight line segments is a valid
            // analytic profile too. Do not require a conic segment here:
            // the contour walker below can assemble line-only loops.
            if (segments.Count == 0) return false;

            List<List<AnalyticProfileSegment>> loops = new List<List<AnalyticProfileSegment>>();
            for (int seed = 0; seed < segments.Count; seed++)
            {
                if (segments[seed].Used) continue;
                List<AnalyticProfileSegment> loop = new List<AnalyticProfileSegment>();
                AnalyticProfileSegment first = segments[seed];
                first.Used = true;
                loop.Add(first);
                PointF startPoint = first.A;
                PointF tail = first.B;
                bool closed = false;
                int guard = 0;
                while (guard++ <= segments.Count + 2)
                {
                    if (Distance(tail, startPoint) <= JoinToleranceMm)
                    {
                        closed = true;
                        break;
                    }
                    int match = -1; bool reverse = false;
                    for (int j = 0; j < segments.Count; j++)
                    {
                        if (segments[j].Used) continue;
                        if (Distance(segments[j].A, tail) <= JoinToleranceMm) { match = j; reverse = false; break; }
                        if (Distance(segments[j].B, tail) <= JoinToleranceMm) { match = j; reverse = true; break; }
                    }
                    if (match < 0) break;
                    AnalyticProfileSegment next = segments[match];
                    next.Used = true;
                    next.Reverse = reverse;
                    loop.Add(next);
                    tail = reverse ? next.A : next.B;
                }
                if (!closed)
                    throw new Exception("Аналитический контур из дуг и линий не замкнут. Проверьте совпадение конечных точек; разрыв возле объекта " + (seed + 1) + ".");
                loops.Add(loop);
            }

            // Iteration 42: persistent node IDs now provide a canonical 2D
            // coordinate for each shared endpoint when independently created
            // analytic curves are transferred to SOLIDWORKS. Only sub-0.0005 mm
            // discrepancies are normalized; larger differences are never
            // silently moved and remain subject to the existing gap validation.
            Dictionary<int, PointF> canonicalNodePoints = new Dictionary<int, PointF>();
            Dictionary<int, float> canonicalNodeMaxDeviation = new Dictionary<int, float>();
            for (int ni = 0; ni < entities.Count; ni++)
            {
                Sketch2DEntity nodeEntity = entities[ni];
                if (nodeEntity == null || nodeEntity.Construction) continue;
                PointF nodeStart, nodeEnd;
                if (!ContourTopologyDiagnostic.TryGetEndpointsForNodeModel(nodeEntity, out nodeStart, out nodeEnd)) continue;
                RegisterCanonicalNodePoint(canonicalNodePoints, canonicalNodeMaxDeviation,
                    nodeEntity.StartNodeId, nodeStart);
                RegisterCanonicalNodePoint(canonicalNodePoints, canonicalNodeMaxDeviation,
                    nodeEntity.EndNodeId, nodeEnd);
            }

            int canonicalizedEndpointCount = 0;
            for (int l = 0; l < loops.Count; l++)
            {
                if (l > 0) target.Add(null);
                List<AnalyticProfileSegment> loop = loops[l];
                for (int i = 0; i < loop.Count; i++)
                {
                    AnalyticProfileSegment seg = loop[i];
                    PointF localA = seg.Reverse ? seg.B : seg.A;
                    PointF localB = seg.Reverse ? seg.A : seg.B;
                    int startNodeId = 0;
                    int endNodeId = 0;
                    if (seg.Entity != null)
                    {
                        if (seg.Entity.Kind == "ellipseArc" || seg.Entity.Kind == "line")
                        {
                            startNodeId = seg.Reverse ? seg.Entity.EndNodeId : seg.Entity.StartNodeId;
                            endNodeId = seg.Reverse ? seg.Entity.StartNodeId : seg.Entity.EndNodeId;
                        }
                    }
                    PointF canonicalPoint;
                    if (startNodeId > 0 && canonicalNodePoints.TryGetValue(startNodeId, out canonicalPoint) &&
                        Distance(localA, canonicalPoint) <= 0.0005f)
                    {
                        if (Distance(localA, canonicalPoint) > 0.00000001f) canonicalizedEndpointCount++;
                        localA = canonicalPoint;
                    }
                    if (endNodeId > 0 && canonicalNodePoints.TryGetValue(endNodeId, out canonicalPoint) &&
                        Distance(localB, canonicalPoint) <= 0.0005f)
                    {
                        if (Distance(localB, canonicalPoint) > 0.00000001f) canonicalizedEndpointCount++;
                        localB = canonicalPoint;
                    }
                    double[] p0 = LocalToModel(root, frameU, frameV, localA, scale, anchor);
                    double[] p1 = LocalToModel(root, frameU, frameV, localB, scale, anchor);
                    Curve curve;
                    if (seg.IsLine)
                    {
                        double[] direction = { p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2] };
                        curve = modeler.ICreateLine(ref p0[0], ref direction[0]) as Curve;
                        if (curve != null)
                            curve = curve.CreateTrimmedCurve2(p0[0], p0[1], p0[2], p1[0], p1[1], p1[2]) as Curve;
                    }
                    else
                    {
                        Sketch2DEntity entity = seg.Entity;
                        PointF c = entity.Points[0], u = entity.Points[1], v = entity.Points[2];
                        PointF sketchStart = entity.Points[3];
                        PointF sketchEnd = entity.Points[4];
                        PointF canonicalArcPoint;
                        if (entity.StartNodeId > 0 && canonicalNodePoints.TryGetValue(entity.StartNodeId, out canonicalArcPoint) &&
                            Distance(sketchStart, canonicalArcPoint) <= 0.0005f)
                            sketchStart = canonicalArcPoint;
                        if (entity.EndNodeId > 0 && canonicalNodePoints.TryGetValue(entity.EndNodeId, out canonicalArcPoint) &&
                            Distance(sketchEnd, canonicalArcPoint) <= 0.0005f)
                            sketchEnd = canonicalArcPoint;
                        double ux = u.X - c.X, uy = u.Y - c.Y;
                        double vx = v.X - c.X, vy = v.Y - c.Y;
                        double ru = Math.Sqrt(ux * ux + uy * uy);
                        double rv = Math.Sqrt(vx * vx + vy * vy);
                        double det = ux * vy - uy * vx;
                        double dot = ux * vx + uy * vy;
                        if (ru < 1e-8 || rv < 1e-8 || Math.Abs(det) < 1e-10 ||
                            Math.Abs(dot) > ru * rv * 1e-3)
                            throw new Exception("Для аналитического построения дуги нужны ненулевые взаимно перпендикулярные оси. Объект эскиза " + (i + 1) + ".");

                        // Recover the exact positive sweep used by the sketch editor.
                        // Coordinates are expressed in the original U/V basis, so
                        // this also works when the ellipse is rotated or its axes
                        // are not aligned with the editor's X/Y directions.
                        Func<PointF, double> parameterOf = delegate (PointF point)
                        {
                            double qx = point.X - c.X, qy = point.Y - c.Y;
                            double cos = (qx * vy - qy * vx) / det;
                            double sin = (ux * qy - uy * qx) / det;
                            return Math.Atan2(sin, cos);
                        };
                        double startAngle = parameterOf(sketchStart);
                        double endAngle = parameterOf(sketchEnd);
                        double sweep = endAngle - startAngle;
                        double twoPi = Math.PI * 2.0;
                        sweep %= twoPi;
                        if (sweep < 0.0) sweep += twoPi;
                        if (sweep < 1e-7)
                            throw new Exception("У дуги эллипса нулевой угол раскрытия (объект эскиза " + (i + 1) + ").");

                        double[] center3 = LocalToModel(root, frameU, frameV, c, scale, anchor);
                        double[] axisU3 = {
                            (frameU[0] * ux + frameV[0] * uy) / ru,
                            (frameU[1] * ux + frameV[1] * uy) / ru,
                            (frameU[2] * ux + frameV[2] * uy) / ru
                        };
                        double[] axisV3 = {
                            (frameU[0] * vx + frameV[0] * vy) / rv,
                            (frameU[1] * vx + frameV[1] * vy) / rv,
                            (frameU[2] * vx + frameV[2] * vy) / rv
                        };

                        // CreateEllipse requires MajorAxis to match MajorRadius and
                        // MinorAxis to match MinorRadius. The point-based trimming
                        // below is independent of the ellipse's internal parameter
                        // origin, so the axis swap does not change the intended arc.
                        double[] majorAxis3;
                        double[] minorAxis3;
                        if (rv > ru)
                        {
                            majorAxis3 = axisV3;
                            minorAxis3 = new double[] { -axisU3[0], -axisU3[1], -axisU3[2] };
                        }
                        else
                        {
                            majorAxis3 = axisU3;
                            minorAxis3 = axisV3;
                        }

                        double major = Math.Max(ru, rv) * scale * 0.001;
                        double minor = Math.Min(ru, rv) * scale * 0.001;
                        Curve fullEllipse = modeler.CreateEllipse(center3, major, minor, majorAxis3, minorAxis3) as Curve;
                        if (fullEllipse == null)
                            throw new Exception("SOLIDWORKS не смог создать аналитический эллипс объекта " + (i + 1) + ".");

                        // A single endpoint pair cannot unambiguously describe an
                        // arc longer than 180 degrees. Split every arc into <=170°
                        // analytic trims. Each piece is still a true ellipse arc;
                        // no polygonal approximation or faceted side walls arise.
                        int pieceCount = Math.Max(1, (int)Math.Ceiling(sweep / (Math.PI * (170.0 / 180.0))));
                        List<Curve> arcPieces = new List<Curve>();
                        for (int piece = 0; piece < pieceCount; piece++)
                        {
                            double a0 = startAngle + sweep * piece / pieceCount;
                            double a1 = startAngle + sweep * (piece + 1) / pieceCount;
                            // Keep the original sketch endpoints byte-for-byte at
                            // the two ends of the arc. Reconstructing them from the
                            // recovered parameter angle introduces a small float
                            // displacement; the contour walker may accept that
                            // displacement (JoinToleranceMm), while CreateTrimmedSheet4
                            // still sees a microscopic open wire. Only internal split
                            // points are evaluated from the ellipse equation.
                            PointF localStart = piece == 0 ? sketchStart : new PointF(
                                (float)(c.X + ux * Math.Cos(a0) + vx * Math.Sin(a0)),
                                (float)(c.Y + uy * Math.Cos(a0) + vy * Math.Sin(a0)));
                            PointF localEnd = piece == pieceCount - 1 ? sketchEnd : new PointF(
                                (float)(c.X + ux * Math.Cos(a1) + vx * Math.Sin(a1)),
                                (float)(c.Y + uy * Math.Cos(a1) + vy * Math.Sin(a1)));
                            double[] arcStart = LocalToModel(root, frameU, frameV, localStart, scale, anchor);
                            double[] arcEnd = LocalToModel(root, frameU, frameV, localEnd, scale, anchor);
                            Curve pieceCurve = fullEllipse.CreateTrimmedCurve2(
                                arcStart[0], arcStart[1], arcStart[2],
                                arcEnd[0], arcEnd[1], arcEnd[2]) as Curve;
                            if (pieceCurve == null)
                                throw new Exception("SOLIDWORKS не смог ограничить аналитическую дугу эллипса, сегмент " +
                                    (piece + 1) + " из " + pieceCount + " (объект эскиза " + (i + 1) + ").");
                            arcPieces.Add(pieceCurve);
                        }

                        // Match the direction in which the contour walker connected
                        // this segment. Reversing both order and curve direction
                        // preserves endpoint continuity around the trimming loop.
                        for (int piece = 0; piece < arcPieces.Count; piece++)
                        {
                            int sourcePiece = seg.Reverse ? arcPieces.Count - 1 - piece : piece;
                            PointF expectedPieceStart = sourcePiece == 0
                                ? sketchStart
                                : new PointF((float)(c.X + ux * Math.Cos(startAngle + sweep * sourcePiece / pieceCount) +
                                    vx * Math.Sin(startAngle + sweep * sourcePiece / pieceCount)),
                                    (float)(c.Y + uy * Math.Cos(startAngle + sweep * sourcePiece / pieceCount) +
                                    vy * Math.Sin(startAngle + sweep * sourcePiece / pieceCount)));
                            PointF expectedPieceEnd = sourcePiece == pieceCount - 1
                                ? sketchEnd
                                : new PointF((float)(c.X + ux * Math.Cos(startAngle + sweep * (sourcePiece + 1) / pieceCount) +
                                    vx * Math.Sin(startAngle + sweep * (sourcePiece + 1) / pieceCount)),
                                    (float)(c.Y + uy * Math.Cos(startAngle + sweep * (sourcePiece + 1) / pieceCount) +
                                    vy * Math.Sin(startAngle + sweep * (sourcePiece + 1) / pieceCount)));

                            if (seg.Reverse)
                            {
                                PointF swap = expectedPieceStart;
                                expectedPieceStart = expectedPieceEnd;
                                expectedPieceEnd = swap;
                            }

                            Curve pieceToAdd = arcPieces[sourcePiece];
                            pieceToAdd = EnsureNativeCurveDirection2D(pieceToAdd,
                                expectedPieceStart, expectedPieceEnd, root, frameU, frameV,
                                scale, anchor, elementNumber, i + 1);
                            target.Add(pieceToAdd);
                        }
                        continue;
                    }
                    if (curve == null)
                        throw new Exception("SOLIDWORKS не смог создать аналитический сегмент профиля элемента №" +
                            elementNumber + " (тип=" + (seg.IsLine ? "line" : "ellipseArc") +
                            ", reverse=" + seg.Reverse.ToString() + "). Проверьте параметрическое направление дуги и совпадение её концов с соседними линиями.");

                    curve = EnsureNativeCurveDirection2D(curve, localA, localB,
                        root, frameU, frameV, scale, anchor, elementNumber, i + 1);
                    target.Add(curve);
                }
            }
            MyPatternMapperAddin.WriteDiagnosticLog("ANALYTIC NODE CANONICALIZATION: element=" +
                elementNumber.ToString(CultureInfo.InvariantCulture) +
                "; canonicalNodes=" + canonicalNodePoints.Count.ToString(CultureInfo.InvariantCulture) +
                "; adjustedEndpoints=" + canonicalizedEndpointCount.ToString(CultureInfo.InvariantCulture) +
                "; maxNodeDeviationMm=" + (canonicalNodeMaxDeviation.Count == 0 ? 0.0f : canonicalNodeMaxDeviation.Values.Max()).ToString("G9", CultureInfo.InvariantCulture) +
                "; snapLimitMm=0.0005; sharedNodeCoordinates=true.");
            MyPatternMapperAddin.WriteDiagnosticLog("ANALYTIC CUSTOM PROFILE: element=" +
                elementNumber.ToString(CultureInfo.InvariantCulture) +
                "; ellipse arcs kept analytic; long arcs split into <=170-degree native curve segments; curve direction validated by 2D sketch-plane projection; polygon fallback skipped.");
            return true;
        }

        private static void RegisterCanonicalNodePoint(Dictionary<int, PointF> points,
            Dictionary<int, float> maxDeviation, int nodeId, PointF candidate)
        {
            if (nodeId <= 0) return;
            PointF existing;
            if (!points.TryGetValue(nodeId, out existing))
            {
                points[nodeId] = candidate;
                maxDeviation[nodeId] = 0.0f;
                return;
            }
            float deviation = Distance(existing, candidate);
            float prior;
            if (!maxDeviation.TryGetValue(nodeId, out prior) || deviation > prior)
                maxDeviation[nodeId] = deviation;
            // Keep the first serialized endpoint as the stable canonical value.
            // The caller only applies it to another endpoint within 0.0005 mm.
        }

        private static void AppendLoopCurves(Modeler modeler, List<Curve> target,
            List<PointF> points, double[] root, double[] axisU, double[] axisV,
            double scale, int elementNumber, PointF anchor)
        {
            List<PointF> loop = CleanClosedContour(points);
            if (loop.Count < 3)
                throw new Exception("Контур элемента №" + elementNumber + " содержит меньше трёх вершин.");

            for (int i = 0; i < loop.Count; i++)
            {
                PointF p0Local = loop[i];
                PointF p1Local = loop[(i + 1) % loop.Count];
                double[] p0 = LocalToModel(root, axisU, axisV, p0Local, scale, anchor);
                double[] p1 = LocalToModel(root, axisU, axisV, p1Local, scale, anchor);
                double[] direction = { p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2] };
                double length = Math.Sqrt(direction[0] * direction[0] + direction[1] * direction[1] + direction[2] * direction[2]);
                if (length < 1e-10) continue;
                Curve line = modeler.ICreateLine(ref p0[0], ref direction[0]) as Curve;
                if (line == null)
                    throw new Exception("Не удалось создать сегмент контура элемента №" + elementNumber + ".");
                Curve trimmed = line.CreateTrimmedCurve2(
                    p0[0], p0[1], p0[2], p1[0], p1[1], p1[2]) as Curve;
                if (trimmed == null)
                    throw new Exception("Не удалось ограничить сегмент контура элемента №" + elementNumber + ".");
                target.Add(trimmed);
            }
        }

        private static double[] LocalToModel(double[] root, double[] axisU, double[] axisV,
            PointF localMm, double scale, PointF anchor)
        {
            double x = (localMm.X - anchor.X) * scale * 0.001;
            double y = (localMm.Y - anchor.Y) * scale * 0.001;
            return new double[] {
                root[0] + axisU[0] * x + axisV[0] * y,
                root[1] + axisU[1] * x + axisV[1] * y,
                root[2] + axisU[2] * x + axisV[2] * y
            };
        }

        private static List<PointF> CreateRegularPolygon(int sides, float radius)
        {
            List<PointF> points = new List<PointF>();
            for (int i = 0; i < sides; i++)
            {
                double angle = -Math.PI * (170.0 / 180.0) + 2.0 * Math.PI * i / sides;
                points.Add(new PointF(radius * (float)Math.Cos(angle), radius * (float)Math.Sin(angle)));
            }
            return points;
        }

        private static List<PointF> SampleSplineForProfile(IList<PointF> control, int stepsPerSpan)
        {
            List<PointF> result = new List<PointF>();
            if (control == null || control.Count < 2) return result;
            for (int i = 0; i < control.Count - 1; i++)
            {
                PointF p0 = control[Math.Max(0, i - 1)], p1 = control[i], p2 = control[i + 1], p3 = control[Math.Min(control.Count - 1, i + 2)];
                for (int j = 0; j < stepsPerSpan; j++)
                {
                    double t = (double)j / stepsPerSpan, t2 = t * t, t3 = t2 * t;
                    result.Add(new PointF((float)(0.5 * ((2 * p1.X) + (-p0.X + p2.X) * t + (2 * p0.X - 5 * p1.X + 4 * p2.X - p3.X) * t2 + (-p0.X + 3 * p1.X - 3 * p2.X + p3.X) * t3)),
                        (float)(0.5 * ((2 * p1.Y) + (-p0.Y + p2.Y) * t + (2 * p0.Y - 5 * p1.Y + 4 * p2.Y - p3.Y) * t2 + (-p0.Y + 3 * p1.Y - 3 * p2.Y + p3.Y) * t3))));
                }
            }
            result.Add(control[control.Count - 1]); return result;
        }

        private static bool TryGetProfileSplineRange(Sketch2DEntity entity, out double start, out double end)
        {
            start = 0.0;
            end = entity == null || entity.Points == null ? 0.0 : Math.Max(0, entity.Points.Count - 1);
            if (entity == null || String.IsNullOrEmpty(entity.Text) ||
                !entity.Text.StartsWith("@TRIM_SPLINE@|", StringComparison.Ordinal)) return false;
            string[] fields = entity.Text.Split('|');
            double a, b;
            if (fields.Length != 3 ||
                !Double.TryParse(fields[1], NumberStyles.Float, CultureInfo.InvariantCulture, out a) ||
                !Double.TryParse(fields[2], NumberStyles.Float, CultureInfo.InvariantCulture, out b) ||
                b - a <= 1e-9) return false;
            start = Math.Max(0.0, Math.Min(end, a));
            end = Math.Max(start, Math.Min(Math.Max(0, entity.Points.Count - 1), b));
            return end - start > 1e-9;
        }

        private static PointF EvaluateProfileSpline(IList<PointF> control, double parameter)
        {
            parameter = Math.Max(0.0, Math.Min(control.Count - 1.0, parameter));
            int span = Math.Min(control.Count - 2, (int)Math.Floor(parameter));
            double t = parameter - span, t2 = t * t, t3 = t2 * t;
            PointF p0 = control[Math.Max(0, span - 1)], p1 = control[span];
            PointF p2 = control[span + 1], p3 = control[Math.Min(control.Count - 1, span + 2)];
            return new PointF(
                (float)(0.5 * ((2 * p1.X) + (-p0.X + p2.X) * t + (2 * p0.X - 5 * p1.X + 4 * p2.X - p3.X) * t2 + (-p0.X + 3 * p1.X - 3 * p2.X + p3.X) * t3)),
                (float)(0.5 * ((2 * p1.Y) + (-p0.Y + p2.Y) * t + (2 * p0.Y - 5 * p1.Y + 4 * p2.Y - p3.Y) * t2 + (-p0.Y + 3 * p1.Y - 3 * p2.Y + p3.Y) * t3)));
        }

        private static List<PointF> SampleSplineForProfile(Sketch2DEntity entity, int stepsPerSpan)
        {
            double start, end;
            if (TryGetProfileSplineRange(entity, out start, out end))
            {
                List<PointF> result = new List<PointF>();
                int steps = Math.Max(2, (int)Math.Ceiling((end - start) * Math.Max(4, stepsPerSpan)));
                for (int i = 0; i <= steps; i++)
                    result.Add(EvaluateProfileSpline(entity.Points, start + (end - start) * i / steps));
                return result;
            }
            return SampleSplineForProfile(entity.Points, stepsPerSpan);
        }

        private static List<List<PointF>> BuildCustomContours(string encodedGeometry)
        {
            List<Sketch2DEntity> entities = SketchGeometryCodec.Deserialize(encodedGeometry);
            List<List<PointF>> closedContours = new List<List<PointF>>();
            List<ProfileSegment> openSegments = new List<ProfileSegment>();

            for (int i = 0; i < entities.Count; i++)
            {
                Sketch2DEntity entity = entities[i];
                if (entity == null || entity.Construction || entity.Points == null || entity.Points.Count == 0)
                    continue;
                List<PointF> p = entity.Points;
                switch (entity.Kind)
                {
                    case "line":
                        if (p.Count >= 2) AddOpenPolyline(openSegments, p);
                        break;
                    case "chain":
                        if (p.Count >= 2) AddOpenPolyline(openSegments, p);
                        break;
                    case "spline":
                        if (p.Count >= 2)
                        {
                            List<PointF> splineSamples = SampleSplineForProfile(entity, 20);
                            if (splineSamples.Count >= 3 && Distance(splineSamples[0], splineSamples[splineSamples.Count - 1]) <= 0.015)
                                closedContours.Add(CleanClosedContour(splineSamples));
                            else AddOpenPolyline(openSegments, splineSamples);
                        }
                        break;
                    case "poly":
                        if (p.Count >= 3) closedContours.Add(CleanClosedContour(p));
                        break;
                    case "circle":
                        if (p.Count >= 2) closedContours.Add(SampleCircle(p[0], Distance(p[0], p[1]), CurveSamples));
                        break;
                    case "ellipse":
                        if (p.Count >= 3) closedContours.Add(SampleEllipse(p[0], p[1], p[2], CurveSamples));
                        else if (p.Count >= 2) closedContours.Add(SampleAxisAlignedEllipse(p[0], p[1], CurveSamples));
                        break;
                    case "rect":
                        if (p.Count >= 3)
                        {
                            PointF[] corners = GetOrientedRectangleCorners(p[0], p[1], p[2]);
                            if (corners != null) closedContours.Add(new List<PointF>(corners));
                        }
                        else if (p.Count >= 2)
                        {
                            float left = Math.Min(p[0].X, p[1].X), right = Math.Max(p[0].X, p[1].X);
                            float bottom = Math.Min(p[0].Y, p[1].Y), top = Math.Max(p[0].Y, p[1].Y);
                            closedContours.Add(new List<PointF> { new PointF(left, bottom), new PointF(right, bottom), new PointF(right, top), new PointF(left, top) });
                        }
                        break;
                    case "arc":
                        if (p.Count >= 3) AddOpenPolyline(openSegments, SampleArc(p[0], p[1], p[2], 48));
                        break;
                    case "ellipseArc":
                        if (p.Count >= 5) AddOpenPolyline(openSegments, SampleEllipseArcProfile(entity, 96));
                        break;
                    case "text":
                        AddTextContours(closedContours, entity);
                        break;
                    default:
                        throw new Exception("Тип геометрии «" + entity.Kind + "» пока нельзя использовать как профиль 3D-элемента.");
                }
            }

            BuildClosedLoopsFromSegments(openSegments, closedContours);
            List<List<PointF>> cleaned = new List<List<PointF>>();
            for (int i = 0; i < closedContours.Count; i++)
            {
                List<PointF> contour = CleanClosedContour(closedContours[i]);
                if (contour.Count >= 3) cleaned.Add(contour);
            }
            if (cleaned.Count == 0)
                throw new Exception("Не найдено ни одного замкнутого контура. Соедините линии в замкнутую петлю или используйте круг, эллипс или многоугольник.");
            if (cleaned.Count > 64)
                throw new Exception("Профиль содержит слишком много отдельных контуров (максимум 64).");
            return cleaned;
        }

        private static List<PointF> SampleEllipseArcProfile(Sketch2DEntity entity, int samples)
        {
            List<PointF> result = new List<PointF>();
            if (entity == null || entity.Points == null || entity.Points.Count < 5 || samples < 2)
                return result;
            PointF center = entity.Points[0];
            PointF axisU = entity.Points[1];
            PointF axisV = entity.Points[2];
            double ux = axisU.X - center.X, uy = axisU.Y - center.Y;
            double vx = axisV.X - center.X, vy = axisV.Y - center.Y;
            double det = ux * vy - uy * vx;
            if (Math.Abs(det) < 1e-10) return result;
            Func<PointF, float> angleOf = delegate (PointF point)
            {
                double qx = point.X - center.X, qy = point.Y - center.Y;
                double cos = (qx * vy - qy * vx) / det;
                double sin = (ux * qy - uy * qx) / det;
                return (float)Math.Atan2(sin, cos);
            };
            float start = angleOf(entity.Points[3]);
            float end = angleOf(entity.Points[4]);
            float sweep = end - start;
            float full = (float)(Math.PI * 2.0);
            sweep %= full;
            if (sweep < 0) sweep += full;
            if (sweep < 1e-5f) return result;
            for (int i = 0; i <= samples; i++)
            {
                float a = start + sweep * i / samples;
                result.Add(new PointF(center.X + (float)(ux * Math.Cos(a) + vx * Math.Sin(a)),
                    center.Y + (float)(uy * Math.Cos(a) + vy * Math.Sin(a))));
            }
            return result;
        }

        private static void AddTextContours(List<List<PointF>> contours, Sketch2DEntity entity)
        {
            if (entity.Points.Count == 0 || String.IsNullOrWhiteSpace(entity.Text)) return;
            using (GraphicsPath path = new GraphicsPath())
            {
                path.AddString(entity.Text, FontFamily.GenericSansSerif, (int)FontStyle.Regular,
                    4.0f, entity.Points[0], StringFormat.GenericDefault);
                path.Flatten(null, 0.04f);
                PointF[] points = path.PathPoints;
                byte[] types = path.PathTypes;
                List<PointF> current = null;
                for (int i = 0; i < points.Length; i++)
                {
                    if ((types[i] & 0x07) == (byte)PathPointType.Start)
                    {
                        if (current != null && current.Count >= 3)
                            contours.Add(CleanClosedContour(current));
                        current = new List<PointF>();
                    }
                    if (current == null) current = new List<PointF>();
                    current.Add(points[i]);
                    if ((types[i] & 0x80) != 0)
                    {
                        if (current.Count >= 3) contours.Add(CleanClosedContour(current));
                        current = null;
                    }
                }
                if (current != null && current.Count >= 3)
                {
                    if (Distance(current[0], current[current.Count - 1]) <= JoinToleranceMm)
                        contours.Add(CleanClosedContour(current));
                }
            }
        }

        private static void AddOpenPolyline(List<ProfileSegment> segments, IList<PointF> points)
        {
            if (points == null || points.Count < 2) return;
            for (int i = 0; i < points.Count - 1; i++)
            {
                if (Distance(points[i], points[i + 1]) <= 1e-5f) continue;
                segments.Add(new ProfileSegment { A = points[i], B = points[i + 1], Used = false });
            }
        }

        private static void BuildClosedLoopsFromSegments(List<ProfileSegment> segments, List<List<PointF>> contours)
        {
            for (int seed = 0; seed < segments.Count; seed++)
            {
                if (segments[seed].Used) continue;
                ProfileSegment first = segments[seed];
                first.Used = true;
                List<PointF> path = new List<PointF> { first.A, first.B };
                bool closed = false;
                int safety = 0;
                while (safety++ <= segments.Count + 2)
                {
                    PointF tail = path[path.Count - 1];
                    if (Distance(tail, path[0]) <= JoinToleranceMm)
                    {
                        closed = true;
                        break;
                    }
                    int match = -1;
                    bool reverse = false;
                    for (int j = 0; j < segments.Count; j++)
                    {
                        if (segments[j].Used) continue;
                        if (Distance(segments[j].A, tail) <= JoinToleranceMm) { match = j; reverse = false; break; }
                        if (Distance(segments[j].B, tail) <= JoinToleranceMm) { match = j; reverse = true; break; }
                    }
                    if (match < 0) break;
                    ProfileSegment next = segments[match];
                    next.Used = true;
                    PointF nextPoint = reverse ? next.A : next.B;
                    if (Distance(nextPoint, path[0]) <= JoinToleranceMm)
                    {
                        closed = true;
                        break;
                    }
                    path.Add(nextPoint);
                }
                if (!closed)
                    throw new Exception("В пользовательском профиле обнаружена незамкнутая цепочка линий. Замкните контур магнитной привязкой к начальной точке.");
                contours.Add(CleanClosedContour(path));
            }
        }

        private static List<PointF> CleanClosedContour(IList<PointF> points)
        {
            List<PointF> result = new List<PointF>();
            if (points == null) return result;
            for (int i = 0; i < points.Count; i++)
            {
                if (result.Count == 0 || Distance(result[result.Count - 1], points[i]) > 1e-5f)
                    result.Add(points[i]);
            }
            if (result.Count > 2 && Distance(result[0], result[result.Count - 1]) <= JoinToleranceMm)
                result.RemoveAt(result.Count - 1);
            return result;
        }

        private static List<PointF> SampleCircle(PointF center, float radius, int samples)
        {
            if (radius <= 1e-5f) throw new Exception("Радиус окружности профиля слишком мал.");
            List<PointF> points = new List<PointF>();
            for (int i = 0; i < samples; i++)
            {
                double angle = 2.0 * Math.PI * i / samples;
                points.Add(new PointF(center.X + radius * (float)Math.Cos(angle), center.Y + radius * (float)Math.Sin(angle)));
            }
            return points;
        }

        private static List<PointF> SampleEllipse(PointF center, PointF firstAxis, PointF secondAxis, int samples)
        {
            float ux = firstAxis.X - center.X, uy = firstAxis.Y - center.Y;
            float vx = secondAxis.X - center.X, vy = secondAxis.Y - center.Y;
            if (Math.Abs(ux * vy - uy * vx) < 1e-6f)
                throw new Exception("Полуоси эллипса профиля вырождены или параллельны.");
            List<PointF> points = new List<PointF>();
            for (int i = 0; i < samples; i++)
            {
                double angle = 2.0 * Math.PI * i / samples;
                points.Add(new PointF(center.X + ux * (float)Math.Cos(angle) + vx * (float)Math.Sin(angle),
                    center.Y + uy * (float)Math.Cos(angle) + vy * (float)Math.Sin(angle)));
            }
            return points;
        }

        private static List<PointF> SampleAxisAlignedEllipse(PointF a, PointF b, int samples)
        {
            float cx = (a.X + b.X) * 0.5f, cy = (a.Y + b.Y) * 0.5f;
            float rx = Math.Abs(b.X - a.X) * 0.5f, ry = Math.Abs(b.Y - a.Y) * 0.5f;
            if (rx <= 1e-5f || ry <= 1e-5f) throw new Exception("Размер эллипса профиля слишком мал.");
            List<PointF> points = new List<PointF>();
            for (int i = 0; i < samples; i++)
            {
                double angle = 2.0 * Math.PI * i / samples;
                points.Add(new PointF(cx + rx * (float)Math.Cos(angle), cy + ry * (float)Math.Sin(angle)));
            }
            return points;
        }

        private static List<PointF> SampleArc(PointF center, PointF start, PointF end, int samples)
        {
            float radius = Distance(center, start);
            if (radius <= 1e-5f) throw new Exception("Радиус дуги профиля слишком мал.");
            double startAngle = Math.Atan2(start.Y - center.Y, start.X - center.X);
            double endAngle = Math.Atan2(end.Y - center.Y, end.X - center.X);
            double sweep = endAngle - startAngle;
            while (sweep < 0) sweep += Math.PI * 2.0;
            List<PointF> points = new List<PointF>();
            for (int i = 0; i <= samples; i++)
            {
                double angle = startAngle + sweep * i / samples;
                points.Add(new PointF(center.X + radius * (float)Math.Cos(angle), center.Y + radius * (float)Math.Sin(angle)));
            }
            return points;
        }

        private static PointF[] GetOrientedRectangleCorners(PointF center, PointF firstAxisPoint, PointF secondAxisPoint)
        {
            float ux = firstAxisPoint.X - center.X, uy = firstAxisPoint.Y - center.Y;
            float vx = secondAxisPoint.X - center.X, vy = secondAxisPoint.Y - center.Y;
            float lenU = (float)Math.Sqrt(ux * ux + uy * uy);
            float lenV = (float)Math.Sqrt(vx * vx + vy * vy);
            if (lenU < 1e-5f || lenV < 1e-5f) return null;
            ux /= lenU; uy /= lenU;
            vx = -uy * lenV; vy = ux * lenV;
            return new PointF[] {
                new PointF(center.X + ux*lenU + vx, center.Y + uy*lenU + vy),
                new PointF(center.X - ux*lenU + vx, center.Y - uy*lenU + vy),
                new PointF(center.X - ux*lenU - vx, center.Y - uy*lenU - vy),
                new PointF(center.X + ux*lenU - vx, center.Y + uy*lenU - vy)
            };
        }

        private static float Distance(PointF a, PointF b)
        {
            float dx = a.X - b.X, dy = a.Y - b.Y;
            return (float)Math.Sqrt(dx * dx + dy * dy);
        }
    }

    // ---------------------------------------------------------------------
    // Iteration 56: new editor host connected to the analytic rendering core.
    // The editor currently supports viewport navigation and entity selection.
    // Geometry is preserved byte-for-byte until editing tools are introduced.
    // ---------------------------------------------------------------------
    internal sealed class SketchEditorForm : Form
    {
        private sealed class RenderItem
        {
            public MyPatternMapper.Geometry.IPmCurve2 Curve;
            public int EntityIndex;
            public bool IsConstruction;
        }

        private sealed class TextAnnotation
        {
            public string Text;
            public MyPatternMapper.Geometry.PmPoint2 Position;
        }

        private readonly string originalGeometry;
        private readonly List<Sketch2DEntity> entities;
        private readonly Stack<List<Sketch2DEntity>> undoHistory = new Stack<List<Sketch2DEntity>>();
        private const int MaxUndoHistory = 100;

        private void PushUndoSnapshot()
        {
            List<Sketch2DEntity> snapshot = new List<Sketch2DEntity>(entities.Count);
            for (int i = 0; i < entities.Count; i++)
                if (entities[i] != null) snapshot.Add(entities[i].Clone());
            undoHistory.Push(snapshot);
            if (undoHistory.Count > MaxUndoHistory)
            {
                List<List<Sketch2DEntity>> keep = new List<List<Sketch2DEntity>>(undoHistory);
                keep.RemoveAt(keep.Count - 1);
                undoHistory.Clear();
                for (int i = keep.Count - 1; i >= 0; i--) undoHistory.Push(keep[i]);
            }
        }

        private void UndoLastAction()
        {
            TraceEditor("UNDO_REQUEST", TraceGeometryState());
            if (undoHistory.Count == 0) { UpdateStatus("Отменять пока нечего."); return; }
            entities.Clear();
            List<Sketch2DEntity> snapshot = undoHistory.Pop();
            for (int i = 0; i < snapshot.Count; i++) entities.Add(snapshot[i].Clone());
            activeChain = null;
            activeSpline = null;
            activePrimitivePoints.Clear();
            activePrimitiveTool = String.Empty;
            mirrorAxisPicking = false;
            mirrorAxisStart = null;
            ClearSelection();
            canvas.PreviewWorldPoint = null;
            canvas.PreviewAnchorWorldPoint = null;
            canvas.PreviewPolylineWorldPoints = null;
            RefreshEditorGeometry();
            UpdateStatus("Последнее действие отменено (Ctrl+Z).");
            TraceEditor("UNDO_COMPLETE", TraceGeometryState());
            canvas.Focus();
        }
        private readonly List<RenderItem> renderItems = new List<RenderItem>();
        private readonly List<TextAnnotation> annotations = new List<TextAnnotation>();
        private readonly List<MyPatternMapper.Geometry.IPmCurve2> renderCurves =
            new List<MyPatternMapper.Geometry.IPmCurve2>();
        private readonly List<Tuple<PointF, PointF>> constructionSegments =
            new List<Tuple<PointF, PointF>>();

        private readonly MyPatternMapper.Geometry.PmSketchViewport2 viewport;
        private readonly MyPatternMapper.Geometry.PmRenderOptions2 renderOptions;
        private readonly MyPatternMapper.Geometry.PmSketchRenderer2 renderer;
        private readonly SketchCanvasControl canvas;
        private readonly ToolStripStatusLabel statusLabel;
        private readonly ToolStripStatusLabel selectionLabel;

        private int selectedEntityIndex = -1;
        private readonly HashSet<int> selectedEntityIndices = new HashSet<int>();
        private string activeTool = "select";
        private Sketch2DEntity activeChain;
        private string activePrimitiveTool = String.Empty;
        private readonly List<PointF> activePrimitivePoints = new List<PointF>();
        private Sketch2DEntity activeSpline;
        private bool isDraggingSelection;
        private bool isDraggingNode;
        private PointF draggedNodePosition;
        private PointF dragStartWorld;
        private PointF lastDragWorld;
        private bool isMarqueeSelecting;
        private Point marqueeStart;
        private Point marqueeCurrent;
        private bool snapEnabled = true;
        // Reference scale is captured at the initial 15 mm view. Snap radii are
        // kept constant in screen pixels and converted back to model millimetres.
        private double initialPixelsPerMillimetre = 1.0;
        private bool constructionMode;
        private bool mirrorAxisPicking;
        private PointF? mirrorAxisStart;
        private readonly List<Button> toolButtons = new List<Button>();
        private Button mirrorButton;
        private Button constructionButton;
        private bool hasGeometryWarnings;
        private readonly string editorTraceSessionId = Guid.NewGuid().ToString("N").Substring(0, 8);
        private long editorTraceSequence;
        private PointF? lastTraceWorldPoint;

        private void TraceEditor(string action, string details)
        {
            try
            {
                editorTraceSequence++;
                MyPatternMapperAddin.WriteDiagnosticLog("EDITOR TRACE: session=" + editorTraceSessionId +
                    "; seq=" + editorTraceSequence.ToString(CultureInfo.InvariantCulture) +
                    "; action=" + action + "; tool=" + activeTool +
                    "; details=" + (details ?? String.Empty));
            }
            catch { }
        }

        private static string TracePoint(PointF p)
        {
            return "(" + p.X.ToString("R", CultureInfo.InvariantCulture) + "," +
                p.Y.ToString("R", CultureInfo.InvariantCulture) + ")mm";
        }

        private string TraceGeometryState()
        {
            Dictionary<string, int> counts = new Dictionary<string, int>(StringComparer.OrdinalIgnoreCase);
            for (int i = 0; i < entities.Count; i++)
            {
                Sketch2DEntity e = entities[i];
                string kind = e == null ? "<null>" : (String.IsNullOrEmpty(e.Kind) ? "<empty>" : e.Kind);
                if (!counts.ContainsKey(kind)) counts[kind] = 0;
                counts[kind]++;
            }
            List<string> parts = new List<string>();
            foreach (KeyValuePair<string, int> pair in counts)
                parts.Add(pair.Key + "=" + pair.Value.ToString(CultureInfo.InvariantCulture));
            return "entities=" + entities.Count + "; byKind=" + String.Join(",", parts.ToArray()) +
                "; selected=" + selectedEntityIndices.Count + "; undo=" + undoHistory.Count;
        }

        public string SerializedGeometry { get; private set; }

        public SketchEditorForm(string savedGeometry)
        {
            MyPatternMapperAddin.WriteDiagnosticLog("========== EDITOR TRACE SESSION BEGIN; session=" + editorTraceSessionId + "; source=Iteration99-instrumented; logPath=" + MyPatternMapperAddin.GetDiagnosticLogPath() + "; ==========");
            originalGeometry = savedGeometry ?? String.Empty;
            entities = SketchGeometryCodec.Deserialize(originalGeometry);
            TraceEditor("OPEN", "serializedLength=" + originalGeometry.Length + "; " + TraceGeometryState());

            viewport = new MyPatternMapper.Geometry.PmSketchViewport2();
            renderOptions = new MyPatternMapper.Geometry.PmRenderOptions2();
            renderer = new MyPatternMapper.Geometry.PmSketchRenderer2(viewport, renderOptions);

            Text = "MyPatternMapper — Редактор эскиза";
            StartPosition = FormStartPosition.CenterParent;
            Width = 1120;
            Height = 760;
            MinimumSize = new Size(760, 520);
            ShowInTaskbar = false;
            FormBorderStyle = FormBorderStyle.Sizable;
            MinimizeBox = true;
            MaximizeBox = true;
            KeyPreview = true;

            FlowLayoutPanel toolbar = new FlowLayoutPanel();
            toolbar.Dock = DockStyle.Top;
            toolbar.Height = 76;
            toolbar.WrapContents = false;
            toolbar.FlowDirection = FlowDirection.LeftToRight;
            toolbar.Padding = new Padding(6, 5, 6, 4);
            toolbar.BackColor = Color.FromArgb(43, 46, 52);

            Button fitButton = CreateToolbarButton("Вписать", 76);
            fitButton.Click += delegate { FitGeometry(); };
            toolbar.Controls.Add(fitButton);

            Button resetButton = CreateToolbarButton("1:1", 52);
            resetButton.Click += delegate
            {
                SetInitialView();
                canvas.Invalidate();
                UpdateStatus("Начальный масштаб: около 15 мм по ширине линейки.");
            };
            toolbar.Controls.Add(resetButton);

            Button clearSelectionButton = CreateToolbarButton("Снять выделение", 118);
            clearSelectionButton.Click += delegate
            {
                ClearSelection();
                canvas.Invalidate();
                UpdateSelectionLabel();
                UpdateStatus("Выделение снято.");
            };
            toolbar.Controls.Add(clearSelectionButton);

            Button lineButton = CreateToolbarButton("Линия", 66);
            lineButton.Click += delegate { SetTool("line"); };
            toolButtons.Add(lineButton);
            toolbar.Controls.Add(lineButton);

            Button splineButton = CreateToolbarButton("Сплайн", 72);
            splineButton.Click += delegate { SetTool("spline"); };
            toolButtons.Add(splineButton);
            toolbar.Controls.Add(splineButton);

            Button circleButton = CreateToolbarButton("Окружность", 92);
            circleButton.Click += delegate { SetTool("circle"); };
            toolButtons.Add(circleButton);
            toolbar.Controls.Add(circleButton);

            Button ellipseButton = CreateToolbarButton("Овал", 64);
            ellipseButton.Click += delegate { SetTool("ellipse"); };
            toolButtons.Add(ellipseButton);
            toolbar.Controls.Add(ellipseButton);

            Button trimButton = CreateToolbarButton("Отсечь", 72);
            trimButton.Click += delegate { SetTool("trim"); };
            toolButtons.Add(trimButton);
            toolbar.Controls.Add(trimButton);

            Button moveButton = CreateToolbarButton("Перемещение", 105);
            moveButton.Click += delegate { SetTool("move"); };
            toolButtons.Add(moveButton);
            toolbar.Controls.Add(moveButton);

            Button deleteButton = CreateToolbarButton("Удалить", 72);
            deleteButton.Click += delegate { DeleteSelection(); };
            toolbar.Controls.Add(deleteButton);

            mirrorButton = CreateToolbarButton("Зеркало", 78);
            mirrorButton.Click += delegate { BeginMirrorAxis(); };
            toolbar.Controls.Add(mirrorButton);

            Button snapButton = CreateToolbarButton("Привязки: Вкл", 100);
            snapButton.Click += delegate
            {
                snapEnabled = !snapEnabled;
                snapButton.Text = snapEnabled ? "Привязки: Вкл" : "Привязки: Выкл";
                UpdateStatus(snapEnabled ? "Геометрические привязки включены." : "Геометрические привязки отключены.");
            };
            toolbar.Controls.Add(snapButton);

            Label help = new Label();
            help.AutoSize = true;
            help.ForeColor = Color.FromArgb(220, 224, 230);
            help.Text = "Выбор по умолчанию   Линия: первая точка свободно (0,0 — 3 мм); далее узлы/середины 0,7 мм, линии 0,5 мм; мягкие углы 45°; без сетки";
            help.Margin = new Padding(12, 8, 4, 0);
            toolbar.Controls.Add(help);

            FlowLayoutPanel secondaryToolbar = new FlowLayoutPanel();
            secondaryToolbar.Dock = DockStyle.Top;
            secondaryToolbar.Height = 32;
            secondaryToolbar.WrapContents = false;
            secondaryToolbar.Padding = new Padding(6, 2, 6, 2);
            secondaryToolbar.BackColor = Color.FromArgb(52, 55, 62);
            constructionButton = CreateToolbarButton("Вспомогательный: выкл", 170);
            constructionButton.Click += delegate
            {
                constructionMode = !constructionMode;
                constructionButton.Text = constructionMode ? "Вспомогательный: вкл" : "Вспомогательный: выкл";
                constructionButton.BackColor = constructionMode ? Color.FromArgb(35, 105, 190) : Color.FromArgb(58, 62, 70);
                UpdateStatus(constructionMode ? "Новая геометрия будет вспомогательной." : "Обычная геометрия.");
                canvas.Invalidate();
            };
            secondaryToolbar.Controls.Add(constructionButton);

            Button nativeKernelTestButton = CreateToolbarButton("Тест C-ядра", 112);
            nativeKernelTestButton.Click += delegate { RunNativeKernelEditorTest(); };
            secondaryToolbar.Controls.Add(nativeKernelTestButton);

            canvas = new SketchCanvasControl(renderer);
            canvas.Dock = DockStyle.Fill;
            canvas.TabStop = true;
            canvas.Curves = renderCurves;
            canvas.ConstructionSegments = constructionSegments;
            canvas.EntityIndexResolver = delegate (int curveIndex)
            {
                return curveIndex >= 0 && curveIndex < renderItems.Count
                    ? renderItems[curveIndex].EntityIndex : -1;
            };
            canvas.SelectedEntityIndex = selectedEntityIndex;
            canvas.Annotations = annotations;
            canvas.CursorPositionChanged += OnCanvasCursorPositionChanged;
            canvas.EntitySelected += OnCanvasEntitySelected;
            canvas.PointerPressed += OnCanvasPointerPressed;
            canvas.PointerMoved += OnCanvasPointerMoved;
            canvas.PointerReleased += OnCanvasPointerReleased;
            canvas.ViewChanged += delegate { canvas.Invalidate(); };

            StatusStrip status = new StatusStrip();
            status.Dock = DockStyle.Bottom;
            status.SizingGrip = true;
            statusLabel = new ToolStripStatusLabel("Готово");
            statusLabel.Spring = true;
            statusLabel.TextAlign = ContentAlignment.MiddleLeft;
            selectionLabel = new ToolStripStatusLabel("Выбрано: нет");
            status.Items.Add(statusLabel);
            status.Items.Add(new ToolStripStatusLabel("|"));
            status.Items.Add(selectionLabel);

            Controls.Add(canvas);
            Controls.Add(status);
            Controls.Add(secondaryToolbar);
            Controls.Add(toolbar);

            Load += delegate
            {
                TraceEditor("LOAD_BEGIN", TraceGeometryState());
                BuildRenderGeometry();
                SetInitialView();
                TraceEditor("LOAD_COMPLETE", "renderItems=" + renderItems.Count + "; warnings=" + hasGeometryWarnings + "; " + TraceGeometryState());
                canvas.Focus();
                SetTool("select");
                UpdateSelectionLabel();
                if (hasGeometryWarnings)
                    UpdateStatus("Некоторые типы сущностей не поддерживаются отображением; исходные данные сохранены.");
                else
                    UpdateStatus("Геометрия загружена. Режим просмотра и выбора.");
            };

            FormClosing += delegate
            {
                // Geometry is committed only by the Save button.
            };
            KeyDown += delegate (object sender, KeyEventArgs e)
            {
                if (e.KeyCode == Keys.Escape) TraceEditor("KEY_ESCAPE", "activeTool=" + activeTool + "; " + TraceGeometryState());
                else if (e.Control && e.KeyCode == Keys.Z) TraceEditor("KEY_CTRL_Z", TraceGeometryState());
                else if (e.KeyCode == Keys.Delete) TraceEditor("KEY_DELETE", TraceGeometryState());
                if (e.KeyCode == Keys.Escape)
                {
                    ExitActiveToolOnEscape();
                    e.Handled = true;
                    e.SuppressKeyPress = true;
                }
                else if (e.Control && e.KeyCode == Keys.Z)
                {
                    UndoLastAction();
                    e.Handled = true;
                    e.SuppressKeyPress = true;
                }
                else if (e.KeyCode == Keys.Delete)
                {
                    DeleteSelection();
                    e.Handled = true;
                }
                else if (e.Control && e.KeyCode == Keys.A)
                {
                    SelectAllEntities();
                    e.Handled = true;
                }
            };

            FlowLayoutPanel actionBar = new FlowLayoutPanel();
            actionBar.Dock = DockStyle.Bottom;
            actionBar.Height = 44;
            actionBar.FlowDirection = FlowDirection.RightToLeft;
            actionBar.WrapContents = false;
            actionBar.Padding = new Padding(8, 6, 8, 4);
            actionBar.BackColor = Color.FromArgb(43, 46, 52);

            Button accept = CreateToolbarButton("Сохранить", 100);
            accept.DialogResult = DialogResult.OK;
            accept.Click += delegate
            {
                if (activeChain != null) FinishActiveChain();
                TraceEditor("SAVE_BEGIN", TraceGeometryState());
                SerializedGeometry = SketchGeometryCodec.Serialize(entities);
                TraceEditor("SAVE_COMPLETE", "serializedLength=" + SerializedGeometry.Length + "; " + TraceGeometryState());
            };
            actionBar.Controls.Add(accept);

            Button cancel = CreateToolbarButton("Отмена", 90);
            cancel.Click += delegate { TraceEditor("CANCEL", TraceGeometryState()); };
            cancel.DialogResult = DialogResult.Cancel;
            actionBar.Controls.Add(cancel);

            Controls.Add(actionBar);
            AcceptButton = accept;
            CancelButton = null;
        }

        protected override bool ProcessCmdKey(ref Message msg, Keys keyData)
        {
            if (keyData == (Keys.Control | Keys.Z))
            {
                UndoLastAction();
                return true;
            }
            if (keyData == Keys.Escape)
            {
                ExitActiveToolOnEscape();
                return true;
            }
            return base.ProcessCmdKey(ref msg, keyData);
        }

        private static Button CreateToolbarButton(string text, int width)
        {
            Button button = new Button();
            button.Text = text;
            button.Width = width;
            button.Height = 28;
            button.FlatStyle = FlatStyle.Flat;
            button.FlatAppearance.BorderColor = Color.FromArgb(90, 96, 106);
            button.BackColor = Color.FromArgb(58, 62, 70);
            button.ForeColor = Color.White;
            button.Margin = new Padding(2, 1, 4, 1);
            return button;
        }

        // Runs the native C geometry test against the editor's live in-memory model.
        // No SOLIDWORKS sketch API, SOLIDWORKS solver, or temporary tessellated geometry is used.
        private void RunNativeKernelEditorTest()
        {
            Dictionary<string, ulong> pointIds = new Dictionary<string, ulong>(StringComparer.Ordinal);
            List<string> skipped = new List<string>();
            int importedCurves = 0;
            int importedEntities = 0;

            try
            {
                TraceEditor("NATIVE_C_TEST_BEGIN", TraceGeometryState());
                using (MyPatternMapper.Geometry.GeometryDocument native =
                    new MyPatternMapper.Geometry.GeometryDocument())
                {
                    for (int i = 0; i < entities.Count; i++)
                    {
                        Sketch2DEntity entity = entities[i];
                        if (entity == null || entity.Points == null || entity.Points.Count == 0)
                            continue;

                        int before = importedCurves;
                        try
                        {
                            if (entity.Kind == "line" || entity.Kind == "chain" ||
                                entity.Kind == "polyline" || entity.Kind == "poly" ||
                                entity.Kind == "polygon")
                            {
                                int segmentCount = entity.Points.Count - 1;
                                bool close = entity.Kind == "poly" || entity.Kind == "polygon";
                                if (close && entity.Points.Count > 2) segmentCount++;
                                for (int j = 0; j < segmentCount; j++)
                                {
                                    PointF a = entity.Points[j % entity.Points.Count];
                                    PointF b = entity.Points[(j + 1) % entity.Points.Count];
                                    if (DistanceMm(a, b) <= 1e-7f) continue;
                                    ulong pa = GetOrAddNativeEditorPoint(native, pointIds, a);
                                    ulong pb = GetOrAddNativeEditorPoint(native, pointIds, b);
                                    native.AddLine(pa, pb);
                                    importedCurves++;
                                }
                            }
                            else if (entity.Kind == "circle" && entity.Points.Count >= 2)
                            {
                                PointF center = entity.Points[0];
                                double radius = DistanceMm(center, entity.Points[1]);
                                if (radius <= 1e-9) throw new InvalidOperationException("Нулевой радиус окружности.");
                                ulong centerId = GetOrAddNativeEditorPoint(native, pointIds, center);
                                native.AddCircle(centerId, radius);
                                importedCurves++;
                            }
                            else if (entity.Kind == "arc" && entity.Points.Count >= 3)
                            {
                                ulong centerId = GetOrAddNativeEditorPoint(native, pointIds, entity.Points[0]);
                                ulong startId = GetOrAddNativeEditorPoint(native, pointIds, entity.Points[1]);
                                ulong endId = GetOrAddNativeEditorPoint(native, pointIds, entity.Points[2]);
                                native.AddArc(centerId, startId, endId);
                                importedCurves++;
                            }
                            else if (entity.Kind == "ellipse" && entity.Points.Count >= 3)
                            {
                                PointF center = entity.Points[0];
                                PointF axisU = entity.Points[1];
                                PointF axisV = entity.Points[2];
                                double a = DistanceMm(center, axisU);
                                double b = DistanceMm(center, axisV);
                                if (a <= 1e-9 || b <= 1e-9)
                                    throw new InvalidOperationException("Нулевая полуось эллипса.");
                                PointF major = a >= b ? axisU : axisV;
                                double semiMinor = Math.Min(a, b);
                                ulong centerId = GetOrAddNativeEditorPoint(native, pointIds, center);
                                ulong majorId = GetOrAddNativeEditorPoint(native, pointIds, major);
                                native.AddEllipse(centerId, majorId, semiMinor);
                                importedCurves++;
                            }
                            else
                            {
                                skipped.Add("№" + (i + 1).ToString(CultureInfo.InvariantCulture) +
                                    " «" + entity.Kind + "»: тип пока не поддерживается API v2 без аппроксимации.");
                            }

                            if (importedCurves > before) importedEntities++;
                        }
                        catch (Exception entityError)
                        {
                            skipped.Add("№" + (i + 1).ToString(CultureInfo.InvariantCulture) +
                                " «" + entity.Kind + "»: " + entityError.Message);
                        }
                    }

                    ulong pointCount = native.PointCount;
                    ulong curveCount = native.CurveCount;
                    ulong constraintCount = native.ConstraintCount;
                    if ((ulong)importedCurves != curveCount)
                        throw new InvalidOperationException("Количество кривых после импорта не совпало с количеством созданных.");

                    // Read every native curve back. This verifies the native model's stored records,
                    // rather than merely checking that the add calls returned without errors.
                    for (ulong i = 0; i < curveCount; i++)
                    {
                        MyPatternMapper.Geometry.GeometryDocument.CurveInfo curve = native.GetCurve(i);
                        if (curve.Id == 0 || curve.Kind < MyPatternMapper.Geometry.GeometryDocument.CurveLine ||
                            curve.Kind > MyPatternMapper.Geometry.GeometryDocument.CurveEllipse)
                            throw new InvalidOperationException("Некорректная запись кривой при чтении обратно, индекс " + i + ".");
                    }

                    StringBuilder report = new StringBuilder();
                    report.AppendLine("Проверка редактора → Native C Geometry API v2: пройдена.");
                    report.AppendLine("Сущностей в редакторе: " + entities.Count.ToString(CultureInfo.InvariantCulture));
                    report.AppendLine("Сущностей передано: " + importedEntities.ToString(CultureInfo.InvariantCulture));
                    report.AppendLine("Точек в C-ядре: " + pointCount.ToString(CultureInfo.InvariantCulture));
                    report.AppendLine("Кривых в C-ядре: " + curveCount.ToString(CultureInfo.InvariantCulture));
                    report.AppendLine("Прочитано обратно: " + curveCount.ToString(CultureInfo.InvariantCulture));
                    report.AppendLine("Ограничений: " + constraintCount.ToString(CultureInfo.InvariantCulture) +
                        " (редактор пока не передаёт параметрические ограничения).");
                    if (skipped.Count > 0)
                    {
                        report.AppendLine("Пропущено без аппроксимации: " + skipped.Count.ToString(CultureInfo.InvariantCulture));
                        for (int i = 0; i < skipped.Count; i++) report.AppendLine(" - " + skipped[i]);
                    }
                    else report.AppendLine("Неподдерживаемых сущностей нет.");

                    string result = report.ToString();
                    MyPatternMapperAddin.WriteDiagnosticLog("EDITOR -> NATIVE C GEOMETRY TEST:\r\n" + result);
                    UpdateStatus("Тест C-ядра пройден: точек " + pointCount + ", кривых " + curveCount +
                        "; пропущено " + skipped.Count + ". Подробности — в журнале.");
                    TraceEditor("NATIVE_C_TEST_SUCCESS", "points=" + pointCount + "; curves=" + curveCount +
                        "; skipped=" + skipped.Count + "; constraints=" + constraintCount);
                }
            }
            catch (Exception ex)
            {
                MyPatternMapperAddin.WriteDiagnosticLog("EDITOR -> NATIVE C GEOMETRY TEST ERROR: " + ex);
                UpdateStatus("Ошибка теста C-ядра: " + ex.Message);
                TraceEditor("NATIVE_C_TEST_ERROR", ex.ToString());
            }
            canvas.Focus();
        }

        private static ulong GetOrAddNativeEditorPoint(
            MyPatternMapper.Geometry.GeometryDocument native,
            Dictionary<string, ulong> pointIds,
            PointF point)
        {
            if (native == null) throw new ArgumentNullException("native");
            if (pointIds == null) throw new ArgumentNullException("pointIds");
            if (Single.IsNaN(point.X) || Single.IsInfinity(point.X) ||
                Single.IsNaN(point.Y) || Single.IsInfinity(point.Y))
                throw new InvalidOperationException("Координаты точки не являются конечными числами.");

            // The editor works in millimetres. Reuse coincident coordinates to preserve
            // shared endpoints in the native point graph; no geometry is tessellated.
            string key = Math.Round((double)point.X, 6).ToString("R", CultureInfo.InvariantCulture) + ":" +
                Math.Round((double)point.Y, 6).ToString("R", CultureInfo.InvariantCulture);
            ulong id;
            if (pointIds.TryGetValue(key, out id)) return id;
            id = native.AddPoint(point.X, point.Y);
            pointIds.Add(key, id);
            return id;
        }

        private void BuildRenderGeometry()
        {
            renderItems.Clear();
            renderCurves.Clear();
            constructionSegments.Clear();
            annotations.Clear();
            hasGeometryWarnings = false;

            for (int entityIndex = 0; entityIndex < entities.Count; entityIndex++)
            {
                Sketch2DEntity entity = entities[entityIndex];
                if (entity == null || entity.Points == null || entity.Points.Count == 0)
                    continue;

                List<PointF> p = entity.Points;
                string kind = (entity.Kind ?? String.Empty).Trim();

                try
                {
                    if (kind == "line" || kind == "chain")
                    {
                        for (int i = 0; i + 1 < p.Count; i++)
                            AddLine(entityIndex, p[i], p[i + 1], entity.Construction);
                    }
                    else if (kind == "spline")
                    {
                        List<PointF> sampled = SampleSplineEntity(entity, 16);
                        for (int i = 0; i + 1 < sampled.Count; i++)
                            AddLine(entityIndex, sampled[i], sampled[i + 1], entity.Construction);
                    }
                    else if (kind == "poly" || kind == "polygon")
                    {
                        if (p.Count >= 3)
                            for (int i = 0; i < p.Count; i++)
                                AddLine(entityIndex, p[i], p[(i + 1) % p.Count], entity.Construction);
                    }
                    else if (kind == "circle")
                    {
                        if (p.Count >= 2)
                        {
                            double radius = DistanceMm(p[0], p[1]);
                            AddCurve(entityIndex, new MyPatternMapper.Geometry.PmCircle2(ToPmPoint(p[0]), radius), entity.Construction);
                        }
                    }
                    else if (kind == "ellipse")
                    {
                        if (p.Count >= 3)
                        {
                            MyPatternMapper.Geometry.PmEllipse2 ellipse = CreateEllipse(p[0], p[1], p[2]);
                            AddCurve(entityIndex, ellipse, entity.Construction);
                        }
                        else if (p.Count >= 2)
                        {
                            // Legacy two-point ellipse representation: centre and opposite corner.
                            double rx = Math.Abs(p[1].X - p[0].X);
                            double ry = Math.Abs(p[1].Y - p[0].Y);
                            AddCurve(entityIndex, new MyPatternMapper.Geometry.PmEllipse2(
                                ToPmPoint(p[0]), Math.Max(rx, ry), Math.Min(rx, ry),
                                rx >= ry ? 0.0 : Math.PI * 0.5), entity.Construction);
                        }
                    }
                    else if (kind == "arc")
                    {
                        if (p.Count >= 3)
                        {
                            double radius = DistanceMm(p[0], p[1]);
                            double startAngle = Math.Atan2(p[1].Y - p[0].Y, p[1].X - p[0].X);
                            double endAngle = Math.Atan2(p[2].Y - p[0].Y, p[2].X - p[0].X);
                            double sweep = endAngle - startAngle;
                            while (sweep < 0.0) sweep += Math.PI * 2.0;
                            AddCurve(entityIndex, new MyPatternMapper.Geometry.PmCircularArc2(
                                ToPmPoint(p[0]), radius, startAngle, sweep), entity.Construction);
                        }
                    }
                    else if (kind == "ellipseArc")
                    {
                        if (p.Count >= 5)
                            AddCurve(entityIndex, CreateEllipticalArc(p), entity.Construction);
                    }
                    else if (kind == "rect")
                    {
                        if (p.Count >= 3)
                        {
                            PointF[] corners = GetRectangleCorners(p[0], p[1], p[2]);
                            for (int i = 0; i < corners.Length; i++)
                                AddLine(entityIndex, corners[i], corners[(i + 1) % corners.Length], entity.Construction);
                        }
                        else if (p.Count >= 2)
                        {
                            float left = Math.Min(p[0].X, p[1].X);
                            float right = Math.Max(p[0].X, p[1].X);
                            float bottom = Math.Min(p[0].Y, p[1].Y);
                            float top = Math.Max(p[0].Y, p[1].Y);
                            PointF[] corners = {
                                new PointF(left, bottom), new PointF(right, bottom),
                                new PointF(right, top), new PointF(left, top)
                            };
                            for (int i = 0; i < corners.Length; i++)
                                AddLine(entityIndex, corners[i], corners[(i + 1) % corners.Length], entity.Construction);
                        }
                    }
                    else if (kind == "text")
                    {
                        if (!String.IsNullOrEmpty(entity.Text))
                            annotations.Add(new TextAnnotation { Text = entity.Text, Position = ToPmPoint(p[0]) });
                    }
                    else
                    {
                        hasGeometryWarnings = true;
                    }
                }
                catch
                {
                    hasGeometryWarnings = true;
                }
            }
            TraceEditor("RENDER_REBUILT", "renderItems=" + renderItems.Count + "; renderCurves=" + renderCurves.Count + "; constructionSegments=" + constructionSegments.Count + "; warnings=" + hasGeometryWarnings + "; " + TraceGeometryState());
        }

        private void AddLine(int entityIndex, PointF a, PointF b, bool construction)
        {
            if (DistanceMm(a, b) <= 1e-9) return;
            if (construction)
            {
                constructionSegments.Add(Tuple.Create(a, b));
                return;
            }
            AddCurve(entityIndex, new MyPatternMapper.Geometry.PmLine2(ToPmPoint(a), ToPmPoint(b)), false);
        }

        private void AddCurve(int entityIndex, MyPatternMapper.Geometry.IPmCurve2 curve, bool construction)
        {
            if (curve == null) return;
            renderItems.Add(new RenderItem { Curve = curve, EntityIndex = entityIndex, IsConstruction = construction });
            renderCurves.Add(curve);
        }

        private static MyPatternMapper.Geometry.PmPoint2 ToPmPoint(PointF point)
        {
            return new MyPatternMapper.Geometry.PmPoint2(point.X, point.Y);
        }

        private static double DistanceMm(PointF a, PointF b)
        {
            double dx = (double)a.X - b.X;
            double dy = (double)a.Y - b.Y;
            return Math.Sqrt(dx * dx + dy * dy);
        }

        private static MyPatternMapper.Geometry.PmEllipse2 CreateEllipse(PointF center, PointF axisU, PointF axisV)
        {
            double ux = axisU.X - center.X, uy = axisU.Y - center.Y;
            double vx = axisV.X - center.X, vy = axisV.Y - center.Y;
            double ru = Math.Sqrt(ux * ux + uy * uy);
            double rv = Math.Sqrt(vx * vx + vy * vy);
            double dot = ux * vx + uy * vy;
            if (ru <= 1e-9 || rv <= 1e-9 || Math.Abs(dot) > ru * rv * 1e-3)
                throw new InvalidOperationException("Вырожденные или неперпендикулярные полуоси эллипса.");

            if (ru >= rv)
                return new MyPatternMapper.Geometry.PmEllipse2(ToPmPoint(center), ru, rv, Math.Atan2(uy, ux));

            // Rotate the major axis to the former V axis. The minor direction is
            // the positive perpendicular, matching the ellipse renderer convention.
            return new MyPatternMapper.Geometry.PmEllipse2(ToPmPoint(center), rv, ru, Math.Atan2(vy, vx));
        }

        private static MyPatternMapper.Geometry.PmEllipticalArc2 CreateEllipticalArc(List<PointF> p)
        {
            PointF center = p[0];
            double ux = p[1].X - center.X, uy = p[1].Y - center.Y;
            double vx = p[2].X - center.X, vy = p[2].Y - center.Y;
            double ru = Math.Sqrt(ux * ux + uy * uy);
            double rv = Math.Sqrt(vx * vx + vy * vy);
            double det = ux * vy - uy * vx;
            double dot = ux * vx + uy * vy;
            if (ru <= 1e-9 || rv <= 1e-9 || Math.Abs(det) <= 1e-12 ||
                Math.Abs(dot) > ru * rv * 1e-3)
                throw new InvalidOperationException("Вырожденные полуоси эллиптической дуги.");

            Func<PointF, double> parameter = delegate (PointF point)
            {
                double qx = point.X - center.X, qy = point.Y - center.Y;
                double cosine = (qx * vy - qy * vx) / det;
                double sine = (ux * qy - uy * qx) / det;
                return Math.Atan2(sine, cosine);
            };

            double oldStart = parameter(p[3]);
            double oldEnd = parameter(p[4]);
            double oldSweep = oldEnd - oldStart;
            while (oldSweep < 0.0) oldSweep += Math.PI * 2.0;
            if (oldSweep <= 1e-10) throw new InvalidOperationException("Нулевая дуга эллипса.");

            double major, minor, rotation, newStart, newSweep;
            double orientation = det >= 0.0 ? 1.0 : -1.0;
            if (ru >= rv)
            {
                major = ru; minor = rv;
                rotation = Math.Atan2(uy, ux);
                newStart = orientation > 0.0 ? oldStart : -oldStart;
                newSweep = orientation * oldSweep;
            }
            else
            {
                major = rv; minor = ru;
                rotation = Math.Atan2(vy, vx);
                if (orientation > 0.0)
                    newStart = oldStart - Math.PI * 0.5;
                else
                    newStart = Math.PI * 0.5 - oldStart;
                newSweep = orientation * oldSweep;
            }

            return new MyPatternMapper.Geometry.PmEllipticalArc2(
                ToPmPoint(center), major, minor, rotation, newStart, newSweep);
        }

        private static PointF[] GetRectangleCorners(PointF center, PointF firstAxisPoint, PointF secondAxisPoint)
        {
            float ux = firstAxisPoint.X - center.X, uy = firstAxisPoint.Y - center.Y;
            float vx = secondAxisPoint.X - center.X, vy = secondAxisPoint.Y - center.Y;
            float lenU = (float)Math.Sqrt(ux * ux + uy * uy);
            float lenV = (float)Math.Sqrt(vx * vx + vy * vy);
            if (lenU <= 1e-6f || lenV <= 1e-6f) return new PointF[0];
            ux /= lenU; uy /= lenU;
            vx = -uy * lenV; vy = ux * lenV;
            return new PointF[] {
                new PointF(center.X + ux * lenU + vx, center.Y + uy * lenU + vy),
                new PointF(center.X - ux * lenU + vx, center.Y - uy * lenU + vy),
                new PointF(center.X - ux * lenU - vx, center.Y - uy * lenU - vy),
                new PointF(center.X + ux * lenU - vx, center.Y + uy * lenU - vy)
            };
        }

        private void SetTool(string tool)
        {
            TraceEditor("TOOL_CHANGE", "from=" + activeTool + "; to=" + tool + "; " + TraceGeometryState());
            if (activeChain != null && tool != "line") FinishActiveChain();
            if (activeSpline != null && tool != "spline") FinishActiveSpline();
            if (!String.IsNullOrEmpty(activePrimitiveTool) && tool != activePrimitiveTool)
                CancelActivePrimitive();
            activeTool = tool;
            foreach (Button toolButton in toolButtons)
            {
                bool active = (tool == "line" && toolButton.Text == "Линия") ||
                    (tool == "spline" && toolButton.Text == "Сплайн") ||
                    (tool == "circle" && toolButton.Text == "Окружность") ||
                    (tool == "ellipse" && toolButton.Text == "Овал") ||
                    (tool == "trim" && toolButton.Text == "Отсечь") ||
                    (tool == "move" && toolButton.Text == "Перемещение");
                toolButton.BackColor = active ? Color.FromArgb(35, 105, 190) : Color.FromArgb(58, 62, 70);
            }
            if (tool == "select")
            {
                canvas.PreviewPolylineWorldPoints = null;
                canvas.PreviewWorldPoint = null;
                canvas.PreviewAnchorWorldPoint = null;
                canvas.PreviewIsFirstPoint = false;
            }
            canvas.Cursor = tool == "trim" ? Cursors.Cross : Cursors.Default;
            canvas.Focus();
            UpdateStatus(tool == "line" ? "Линия: щёлкайте для добавления вершин; Esc — выйти из инструмента." :
                tool == "spline" ? "Сплайн: задавайте точки щелчками; Esc или двойной щелчок завершает по уже заданным точкам." :
                tool == "circle" ? "Окружность: укажите центр, затем радиус." :
                tool == "ellipse" ? "Овал: укажите центр, конец первой полуоси, затем конец второй полуоси." :
                tool == "trim" ? "Отсечь: щёлкните по удаляемому участку линии, сплайна, окружности или овала. Esc — выход из инструмента." :
                tool == "move" ? "Перемещение: перетащите выбранные объекты." :
                "Режим выбора активен: Ctrl — добавить/убрать объект; рамка слева направо — полностью внутри, справа налево — пересечение.");
            canvas.Invalidate();
        }

        private void ExitActiveToolOnEscape()
        {
            if (mirrorAxisPicking)
            {
                mirrorAxisPicking = false;
                mirrorAxisStart = null;
                if (mirrorButton != null) mirrorButton.BackColor = Color.FromArgb(58, 62, 70);
                UpdateStatus("Построение оси зеркала отменено. Активен режим выбора.");
            }
            else if (activeChain != null)
            {
                // Keep only segments already confirmed by clicks; discard the live preview endpoint.
                CancelPreviewSegmentAndFinish();
            }
            else if (activeSpline != null)
            {
                // The live next point exists only in the preview; activeSpline.Points
                // contains committed clicks. Finish from committed points and never
                // append the cursor's current preview point on Escape.
                FinishActiveSpline();
            }
            else if (!String.IsNullOrEmpty(activePrimitiveTool))
            {
                CancelActivePrimitive();
            }
            else if (activeTool != "select")
            {
                SetTool("select");
            }
            else if (isMarqueeSelecting)
            {
                isMarqueeSelecting = false;
                canvas.SetMarquee(Point.Empty, Point.Empty, false);
                canvas.Invalidate();
            }
            else
            {
                // Escape in the default selection mode clears selection, but does not close the editor.
                ClearSelection();
            }
            SetTool("select");
            canvas.PreviewWorldPoint = null;
            canvas.PreviewAnchorWorldPoint = null;
            canvas.PreviewIsFirstPoint = false;
            canvas.Invalidate();
        }

        private void ClearSelection()
        {
            selectedEntityIndices.Clear();
            selectedEntityIndex = -1;
            canvas.SelectedEntityIndices = selectedEntityIndices;
            canvas.SelectedEntityIndex = -1;
            UpdateSelectionLabel();
            canvas.Invalidate();
        }

        private void SelectAllEntities()
        {
            selectedEntityIndices.Clear();
            for (int i = 0; i < entities.Count; i++) selectedEntityIndices.Add(i);
            selectedEntityIndex = selectedEntityIndices.Count > 0 ? 0 : -1;
            canvas.SelectedEntityIndices = selectedEntityIndices;
            canvas.SelectedEntityIndex = selectedEntityIndex;
            UpdateSelectionLabel();
            canvas.Invalidate();
        }

        private void DeleteSelection()
        {
            if (selectedEntityIndices.Count == 0) { TraceEditor("DELETE_IGNORED", "nothing selected"); return; }
            TraceEditor("DELETE_BEGIN", "indices=" + String.Join(",", selectedEntityIndices.Select(x => x.ToString(CultureInfo.InvariantCulture)).ToArray()) + "; " + TraceGeometryState());
            PushUndoSnapshot();
            List<int> indices = new List<int>(selectedEntityIndices);
            indices.Sort();
            for (int i = indices.Count - 1; i >= 0; i--)
                if (indices[i] >= 0 && indices[i] < entities.Count) entities.RemoveAt(indices[i]);
            ClearSelection();
            RefreshEditorGeometry();
            UpdateStatus("Выбранные объекты удалены.");
            TraceEditor("DELETE_COMPLETE", TraceGeometryState());
        }

        private void BeginMirrorAxis()
        {
            if (selectedEntityIndices.Count == 0) { UpdateStatus("Сначала выберите объекты для зеркального отражения."); return; }
            mirrorAxisPicking = true; mirrorAxisStart = null;
            mirrorButton.BackColor = Color.FromArgb(35, 105, 190);
            UpdateStatus("Зеркало: укажите первую, затем вторую точку оси отражения.");
            canvas.Focus(); canvas.Invalidate();
        }

        private void MirrorSelection(PointF a, PointF b)
        {
            PushUndoSnapshot();
            double dx = b.X - a.X, dy = b.Y - a.Y;
            double length2 = dx * dx + dy * dy;
            if (length2 < 1e-12) { UpdateStatus("Ось зеркала слишком короткая."); return; }
            foreach (int index in selectedEntityIndices)
            {
                if (index < 0 || index >= entities.Count) continue;
                Sketch2DEntity entity = entities[index];
                for (int i = 0; i < entity.Points.Count; i++)
                {
                    PointF p = entity.Points[i];
                    double t = ((p.X - a.X) * dx + (p.Y - a.Y) * dy) / length2;
                    double qx = a.X + t * dx, qy = a.Y + t * dy;
                    entity.Points[i] = new PointF((float)(2 * qx - p.X), (float)(2 * qy - p.Y));
                }
            }
            RefreshEditorGeometry(); UpdateStatus("Зеркальное отражение выполнено относительно указанной оси.");
        }

        private void RefreshEditorGeometry()
        {
            BuildRenderGeometry();

            // Expose actual editable vertices as blue node markers. The live
            // preview endpoint of the active line chain is deliberately omitted.
            List<PointF> nodePoints = new List<PointF>();
            foreach (Sketch2DEntity entity in entities)
            {
                if (entity == null || entity.Points == null || entity.Points.Count == 0)
                    continue;

                if (entity.Kind == "arc" && entity.Points.Count >= 3)
                {
                    nodePoints.Add(entity.Points[1]);
                    nodePoints.Add(entity.Points[2]);
                    continue;
                }
                if (entity.Kind == "ellipseArc" && entity.Points.Count >= 5)
                {
                    nodePoints.Add(entity.Points[3]);
                    nodePoints.Add(entity.Points[4]);
                    continue;
                }
                bool isLinearEntity = entity.Kind == "line" || entity.Kind == "chain" ||
                    entity.Kind == "poly" || entity.Kind == "polygon" || entity.Kind == "spline";
                if (!isLinearEntity) continue;

                if (entity.Kind == "spline")
                {
                    double trimStart, trimEnd;
                    if (TryGetSplineRange(entity, out trimStart, out trimEnd))
                    {
                        // A trimmed spline keeps its original control polygon internally,
                        // but only control points participating in the retained parameter
                        // interval are shown as editable handles. Controls outside the
                        // retained fragment are hidden, otherwise they look like orphan
                        // nodes floating away from the visible spline.
                        nodePoints.Add(EvaluateCatmullRom(entity.Points, trimStart));
                        nodePoints.Add(EvaluateCatmullRom(entity.Points, trimEnd));

                        // Show only original spline controls whose own parameter
                        // lies inside the retained interval. Neighbouring controls
                        // may still shape Catmull-Rom tangents, but are not editable
                        // nodes on this trimmed fragment.
                        int firstCtrl = (int)Math.Ceiling(trimStart - 1e-9);
                        int lastCtrl = (int)Math.Floor(trimEnd + 1e-9);
                        firstCtrl = Math.Max(0, Math.Min(entity.Points.Count - 1, firstCtrl));
                        lastCtrl = Math.Max(firstCtrl, Math.Min(entity.Points.Count - 1, lastCtrl));
                        for (int cp = firstCtrl; cp <= lastCtrl; cp++)
                            nodePoints.Add(entity.Points[cp]);
                        continue;
                    }
                }

                int count = entity == activeChain
                    ? Math.Max(1, entity.Points.Count - 1)
                    : entity.Points.Count;

                for (int i = 0; i < count; i++)
                    nodePoints.Add(entity.Points[i]);
            }

            canvas.NodeWorldPoints = nodePoints;
            canvas.SelectedEntityIndices = selectedEntityIndices;
            canvas.SelectedEntityIndex = selectedEntityIndex;
            canvas.Invalidate();
            UpdateSelectionLabel();
        }

        private PointF ScreenToWorldPoint(Point screen)
        {
            MyPatternMapper.Geometry.PmPoint2 p = viewport.ScreenToWorld(screen.X, screen.Y,
                Math.Max(1, canvas.ClientSize.Width), Math.Max(1, canvas.ClientSize.Height));
            return new PointF((float)p.X, (float)p.Y);
        }

        // -----------------------------------------------------------------
        // LINE TOOL v2
        // A deliberately small, deterministic pipeline:
        // 1) first point: raw cursor position, except origin within 3 mm;
        // 2) following points: geometry snaps (nodes/midpoints 0.7 mm,
        //    line projection 0.5 mm), then soft 45-degree inference;
        // 3) no grid quantization or coordinate rounding.
        // -----------------------------------------------------------------
        private PointF ResolveLineStart(PointF raw)
        {
            // The first point of every new contour uses the same scale-aware
            // geometry snapping pipeline as subsequent line vertices. This lets
            // a new contour start on an existing contour's vertex, midpoint, or
            // any point along its segments. The origin is already included by
            // TryFindGeometrySnap as a node candidate with the same radius.
            PointF candidate;
            if (snapEnabled && TryFindGeometrySnap(raw, out candidate))
                return candidate;

            // No nearby eligible geometry: preserve the exact cursor coordinate.
            return raw;
        }

        private PointF ResolveGeometryPoint(PointF raw)
        {
            PointF candidate;
            return snapEnabled && TryFindGeometrySnap(raw, out candidate) ? candidate : raw;
        }

        // The ellipse's first semi-axis follows the same soft 45-degree
        // directional inference as a line endpoint. A real geometry snap has
        // priority and is never displaced by angular inference.
        private PointF ResolveEllipseAxisPoint(PointF center, PointF raw)
        {
            PointF candidate;
            if (snapEnabled && TryFindGeometrySnap(raw, out candidate))
                return candidate;
            return ApplySoftAngleInference(center, raw, 2.5);
        }

        private PointF ResolveLineEnd(PointF raw)
        {
            if (activeChain == null || activeChain.Points.Count < 2)
                return raw;

            PointF anchor = activeChain.Points[activeChain.Points.Count - 2];

            if (snapEnabled)
            {
                PointF candidate;
                if (TryFindGeometrySnap(raw, out candidate))
                    return candidate;
            }

            return ApplySoftAngleInference(anchor, raw);
        }

        private bool TryFindGeometrySnap(PointF raw, out PointF snapped)
        {
            return TryFindGeometrySnap(raw, null, out snapped);
        }

        // During node dragging, ignore the node being moved; otherwise the
        // cursor would keep snapping back to its own previous position.
        private bool TryFindGeometrySnap(PointF raw, PointF? excludedNode, out PointF snapped)
        {
            // Half the previous capture strength. The effective radius changes
            // with zoom while its screen-space size remains stable.
            double currentScale = Math.Max(1e-6, viewport.PixelsPerMillimetre);
            double scaleRatio = Math.Max(1e-6, initialPixelsPerMillimetre) / currentScale;
            double nodeRadiusMm = 0.35 * scaleRatio;
            double midpointRadiusMm = 0.35 * scaleRatio;
            double lineRadiusMm = 0.25 * scaleRatio;

            snapped = raw;
            PointF bestNode = raw;
            double bestNodeDistance = nodeRadiusMm;
            PointF bestMidpoint = raw;
            double bestMidpointDistance = midpointRadiusMm;
            PointF bestLine = raw;
            double bestLineDistance = lineRadiusMm;

            // Origin is a node candidate for the second and following points.
            ConsiderSnapCandidateUnlessExcluded(raw, PointF.Empty, excludedNode, ref bestNode, ref bestNodeDistance);

            for (int entityIndex = 0; entityIndex < entities.Count; entityIndex++)
            {
                Sketch2DEntity entity = entities[entityIndex];
                if (entity == null || entity.Points == null || entity.Points.Count == 0)
                    continue;

                // The active contour is included, but its final point is only a
                // live cursor preview and must never become a snap target.
                bool isActiveContour = entity == activeChain;
                int usablePointCount = isActiveContour
                    ? Math.Max(1, entity.Points.Count - 1)
                    : entity.Points.Count;

                for (int i = 0; i < usablePointCount; i++)
                    ConsiderSnapCandidateUnlessExcluded(raw, entity.Points[i], excludedNode, ref bestNode, ref bestNodeDistance);

                if (!isActiveContour &&
                    (entity.Kind == "circle" || entity.Kind == "ellipse") && usablePointCount > 0)
                {
                    ConsiderSnapCandidateUnlessExcluded(raw, entity.Points[0], excludedNode, ref bestNode, ref bestNodeDistance);
                }

                if ((entity.Kind == "line" || entity.Kind == "chain" ||
                     entity.Kind == "poly" || entity.Kind == "polygon") &&
                    usablePointCount >= 2)
                {
                    int segmentCount = usablePointCount - 1;
                    if (!isActiveContour &&
                        (entity.Kind == "poly" || entity.Kind == "polygon") &&
                        usablePointCount > 2)
                        segmentCount = usablePointCount;

                    for (int i = 0; i < segmentCount; i++)
                    {
                        PointF a = entity.Points[i];
                        PointF b = entity.Points[(i + 1) % usablePointCount];
                        // Do not snap a dragged node to an edge incident to itself.
                        if (excludedNode.HasValue &&
                            (DistanceMm(a, excludedNode.Value) <= 0.0001 ||
                             DistanceMm(b, excludedNode.Value) <= 0.0001))
                            continue;

                        PointF midpoint = new PointF(
                            (a.X + b.X) * 0.5f,
                            (a.Y + b.Y) * 0.5f);
                        ConsiderSnapCandidateUnlessExcluded(raw, midpoint, excludedNode,
                            ref bestMidpoint, ref bestMidpointDistance);

                        PointF projection;
                        if (TryProjectToSegment(raw, a, b, out projection))
                            ConsiderSnapCandidateUnlessExcluded(raw, projection, excludedNode,
                                ref bestLine, ref bestLineDistance);
                    }
                }
                else if (!isActiveContour && usablePointCount >= 2 &&
                    (entity.Kind == "spline" || entity.Kind == "circle" || entity.Kind == "ellipse" ||
                     entity.Kind == "arc" || entity.Kind == "ellipseArc"))
                {
                    List<PointF> curveSamples = null;
                    if (entity.Kind == "spline") curveSamples = SampleSplineEntity(entity, 16);
                    else if (entity.Kind == "circle") curveSamples = SampleCirclePreview(entity.Points[0], entity.Points[1], 96);
                    else if (entity.Kind == "ellipse" && usablePointCount >= 3)
                        curveSamples = SampleEllipsePreview(entity.Points[0], entity.Points[1], entity.Points[2], 96);
                    else if (entity.Kind == "arc" && usablePointCount >= 3)
                        curveSamples = SampleCircularArcForTrim(entity.Points[0], entity.Points[1], entity.Points[2], 96);
                    else if (entity.Kind == "ellipseArc" && usablePointCount >= 5)
                        curveSamples = SampleEllipticalArcForTrim(entity.Points, 96);
                    if (curveSamples != null)
                    {
                        for (int si = 0; si + 1 < curveSamples.Count; si++)
                        {
                            PointF projection;
                            if (TryProjectToSegment(raw, curveSamples[si], curveSamples[si + 1], out projection))
                                ConsiderSnapCandidateUnlessExcluded(raw, projection, excludedNode,
                                    ref bestLine, ref bestLineDistance);
                        }
                    }
                }
            }

            // Vertices first, then midpoints, then arbitrary points on edges.
            if (bestNodeDistance < nodeRadiusMm)
            {
                snapped = bestNode;
                return true;
            }
            if (bestMidpointDistance < midpointRadiusMm)
            {
                snapped = bestMidpoint;
                return true;
            }
            if (bestLineDistance < lineRadiusMm)
            {
                snapped = bestLine;
                return true;
            }
            return false;
        }

        private static void ConsiderSnapCandidateUnlessExcluded(
            PointF raw, PointF candidate, PointF? excludedNode,
            ref PointF best, ref double bestDistance)
        {
            if (excludedNode.HasValue && DistanceMm(candidate, excludedNode.Value) <= 0.0001)
                return;
            ConsiderSnapCandidate(raw, candidate, ref best, ref bestDistance);
        }

        private static void ConsiderSnapCandidate(
            PointF raw, PointF candidate, ref PointF best, ref double bestDistance)
        {
            double dx = raw.X - candidate.X;
            double dy = raw.Y - candidate.Y;
            double distance = Math.Sqrt(dx * dx + dy * dy);
            if (distance < bestDistance)
            {
                bestDistance = distance;
                best = candidate;
            }
        }

        private static bool TryProjectToSegment(PointF point, PointF a, PointF b, out PointF projection)
        {
            projection = a;
            double dx = b.X - a.X;
            double dy = b.Y - a.Y;
            double lengthSquared = dx * dx + dy * dy;
            if (lengthSquared <= 1e-14) return false;

            double t = ((point.X - a.X) * dx + (point.Y - a.Y) * dy) / lengthSquared;
            t = Math.Max(0.0, Math.Min(1.0, t));
            projection = new PointF(
                (float)(a.X + t * dx),
                (float)(a.Y + t * dy));
            return true;
        }

        private static PointF ApplySoftAngleInference(PointF anchor, PointF raw)
        {
            return ApplySoftAngleInference(anchor, raw, 1.5);
        }

        private static PointF ApplySoftAngleInference(PointF anchor, PointF raw, double toleranceDegrees)
        {
            // Soft inference only: outside the angular window the raw cursor position is preserved.
            double angularToleranceRadians = toleranceDegrees * Math.PI / 180.0;
            double dx = raw.X - anchor.X;
            double dy = raw.Y - anchor.Y;
            double length = Math.Sqrt(dx * dx + dy * dy);
            if (length < 1e-6) return raw;

            double angle = Math.Atan2(dy, dx);
            double increment = Math.PI / 4.0;
            double targetAngle = Math.Round(angle / increment) * increment;
            double difference = angle - targetAngle;
            while (difference > Math.PI) difference -= 2.0 * Math.PI;
            while (difference < -Math.PI) difference += 2.0 * Math.PI;

            if (Math.Abs(difference) > angularToleranceRadians)
                return raw;

            return new PointF(
                (float)(anchor.X + Math.Cos(targetAngle) * length),
                (float)(anchor.Y + Math.Sin(targetAngle) * length));
        }

        private static bool SegmentBoundsOverlap(PointF a, PointF b, PointF c, PointF d, double padding)
        {
            double aminX = Math.Min(a.X, b.X) - padding;
            double amaxX = Math.Max(a.X, b.X) + padding;
            double aminY = Math.Min(a.Y, b.Y) - padding;
            double amaxY = Math.Max(a.Y, b.Y) + padding;
            double bminX = Math.Min(c.X, d.X);
            double bmaxX = Math.Max(c.X, d.X);
            double bminY = Math.Min(c.Y, d.Y);
            double bmaxY = Math.Max(c.Y, d.Y);
            return aminX <= bmaxX && amaxX >= bminX &&
                aminY <= bmaxY && amaxY >= bminY;
        }

        private static bool TrySegmentIntersection(PointF a, PointF b, PointF c, PointF d, out PointF intersection)
        {
            intersection = PointF.Empty;
            double rx = b.X - a.X, ry = b.Y - a.Y;
            double sx = d.X - c.X, sy = d.Y - c.Y;
            double rLength = Math.Sqrt(rx * rx + ry * ry);
            double sLength = Math.Sqrt(sx * sx + sy * sy);
            if (rLength <= 1e-12 || sLength <= 1e-12) return false;

            double denominator = rx * sy - ry * sx;
            double qpx = c.X - a.X, qpy = c.Y - a.Y;
            // Scale the parallel test by segment lengths. A fixed epsilon incorrectly
            // rejects shallow-angle intersections when the sampled curve segments are tiny.
            double parallelTolerance = 1e-12 * Math.Max(1.0, rLength * sLength);
            if (Math.Abs(denominator) <= parallelTolerance) return false;

            double t = (qpx * sy - qpy * sx) / denominator;
            double u = (qpx * ry - qpy * rx) / denominator;
            const double parameterTolerance = 1e-7;
            if (t < -parameterTolerance || t > 1.0 + parameterTolerance ||
                u < -parameterTolerance || u > 1.0 + parameterTolerance) return false;

            // Clamp endpoint-near solutions so adjacent tessellation segments report
            // the same geometric intersection instead of dropping it due to roundoff.
            t = Math.Max(0.0, Math.Min(1.0, t));
            intersection = new PointF((float)(a.X + t * rx), (float)(a.Y + t * ry));
            return true;
        }

        private bool TryHitEditableNode(Point screen, out PointF nodeWorld)
        {
            nodeWorld = PointF.Empty;
            if (canvas.NodeWorldPoints == null || canvas.NodeWorldPoints.Count == 0) return false;
            double best = 9.0 * 9.0;
            bool found = false;
            for (int i = 0; i < canvas.NodeWorldPoints.Count; i++)
            {
                PointF candidate = canvas.NodeWorldPoints[i];
                MyPatternMapper.Geometry.PmScreenPoint2 sp = viewport.WorldToScreen(
                    new MyPatternMapper.Geometry.PmPoint2(candidate.X, candidate.Y),
                    Math.Max(1, canvas.ClientSize.Width), Math.Max(1, canvas.ClientSize.Height));
                double dx = sp.X - screen.X;
                double dy = sp.Y - screen.Y;
                double d2 = dx * dx + dy * dy;
                if (d2 < best)
                {
                    best = d2;
                    nodeWorld = candidate;
                    found = true;
                }
            }
            return found;
        }

        private void MoveConnectedNode(PointF oldPosition, PointF newPosition)
        {
            // Every occurrence of the same topological vertex is updated,
            // including endpoints in neighbouring entities and vertices inside
            // a polyline/chain. This preserves connectivity while changing angle.
            const float equalityToleranceSquared = 1e-8f;
            for (int entityIndex = 0; entityIndex < entities.Count; entityIndex++)
            {
                Sketch2DEntity entity = entities[entityIndex];
                if (entity == null || entity.Points == null) continue;
                for (int pointIndex = 0; pointIndex < entity.Points.Count; pointIndex++)
                {
                    PointF p = entity.Points[pointIndex];
                    float dx = p.X - oldPosition.X;
                    float dy = p.Y - oldPosition.Y;
                    if (dx * dx + dy * dy <= equalityToleranceSquared)
                        entity.Points[pointIndex] = newPosition;
                }
            }
        }

        private void HandlePrimitiveClick(PointF raw, string tool)
        {
            PointF point;
            if (activePrimitivePoints.Count == 0)
                point = ResolveLineStart(raw);
            else if (tool == "ellipse" && activePrimitivePoints.Count == 1)
                point = ResolveEllipseAxisPoint(activePrimitivePoints[0], raw);
            else
                point = ResolveGeometryPoint(raw);
            if (activePrimitivePoints.Count == 0)
            {
                PushUndoSnapshot();
                activePrimitiveTool = tool;
                activePrimitivePoints.Add(point);
                UpdateStatus(tool == "circle" ? "Окружность: укажите точку на окружности." : "Овал: укажите конец первой полуоси.");
                UpdatePrimitivePreview(raw);
                return;
            }
            if (tool == "circle")
            {
                double radius = DistanceMm(activePrimitivePoints[0], point);
                if (radius <= 1e-5) { UpdateStatus("Радиус окружности должен быть больше нуля."); return; }
                Sketch2DEntity circle = new Sketch2DEntity { Kind = "circle", Construction = constructionMode };
                circle.Points.Add(activePrimitivePoints[0]); circle.Points.Add(point);
                entities.Add(circle);
                activePrimitivePoints.Clear(); activePrimitiveTool = String.Empty;
                SetTool("select"); RefreshEditorGeometry();
                UpdateStatus("Окружность создана.");
                return;
            }
            if (activePrimitivePoints.Count == 1)
            {
                if (DistanceMm(activePrimitivePoints[0], point) <= 1e-5) return;
                activePrimitivePoints.Add(point);
                UpdateStatus("Овал: укажите конец второй полуоси.");
                UpdatePrimitivePreview(raw);
                return;
            }
            PointF center = activePrimitivePoints[0];
            PointF axis = activePrimitivePoints[1];
            double ux = axis.X - center.X, uy = axis.Y - center.Y;
            double length = Math.Sqrt(ux * ux + uy * uy);
            if (length <= 1e-8) return;
            ux /= length; uy /= length;
            double vx = point.X - center.X, vy = point.Y - center.Y;
            double minor = -vx * uy + vy * ux;
            if (Math.Abs(minor) <= 1e-5) { UpdateStatus("Вторая полуось должна иметь ненулевую длину."); return; }
            PointF perpendicularEndpoint = new PointF(
                (float)(center.X - uy * minor), (float)(center.Y + ux * minor));
            Sketch2DEntity ellipse = new Sketch2DEntity { Kind = "ellipse", Construction = constructionMode };
            ellipse.Points.Add(center); ellipse.Points.Add(axis); ellipse.Points.Add(perpendicularEndpoint);
            entities.Add(ellipse);
            activePrimitivePoints.Clear(); activePrimitiveTool = String.Empty;
            SetTool("select"); RefreshEditorGeometry();
            UpdateStatus("Овал создан.");
        }

        private void HandleSplineClick(PointF raw, bool doubleClick)
        {
            PointF point = activeSpline == null && activeSplinePointsCount() == 0
                ? ResolveLineStart(raw) : ResolveGeometryPoint(raw);
            if (activeSpline == null)
            {
                PushUndoSnapshot();
                activeSpline = new Sketch2DEntity { Kind = "spline", Construction = constructionMode };
                activeSpline.Points.Add(point);
                entities.Add(activeSpline);
            }
            else if (activeSpline.Points.Count == 1 || DistanceMm(activeSpline.Points[activeSpline.Points.Count - 1], point) > 1e-5)
                activeSpline.Points.Add(point);

            if (doubleClick)
            {
                // WinForms emits the second click of a double-click; remove the
                // duplicate endpoint if it was added twice by the event sequence.
                if (activeSpline.Points.Count >= 2 &&
                    DistanceMm(activeSpline.Points[activeSpline.Points.Count - 1], activeSpline.Points[activeSpline.Points.Count - 2]) < 1e-5)
                    activeSpline.Points.RemoveAt(activeSpline.Points.Count - 1);
                FinishActiveSpline(); SetTool("select"); return;
            }
            UpdatePrimitivePreview(raw);
        }

        private int activeSplinePointsCount() { return activeSpline == null ? 0 : activeSpline.Points.Count; }

        private void FinishActiveSpline()
        {
            if (activeSpline == null) return;
            if (activeSpline.Points.Count >= 2)
            {
                activeSpline = null;
                RefreshEditorGeometry();
                UpdateStatus("Сплайн завершён.");
            }
            else CancelActiveSpline();
        }

        private void CancelActiveSpline()
        {
            if (activeSpline != null) entities.Remove(activeSpline);
            activeSpline = null;
            canvas.PreviewPolylineWorldPoints = null;
            canvas.PreviewWorldPoint = null;
            RefreshEditorGeometry();
            UpdateStatus("Построение сплайна отменено.");
        }

        private void CancelActivePrimitive()
        {
            activePrimitivePoints.Clear(); activePrimitiveTool = String.Empty;
            canvas.PreviewPolylineWorldPoints = null; canvas.PreviewWorldPoint = null;
            UpdateStatus("Построение примитива отменено.");
            RefreshEditorGeometry();
        }

        private void UpdatePrimitivePreview(PointF raw)
        {
            List<PointF> preview = new List<PointF>();
            if (activeTool == "spline" && activeSpline != null)
            {
                foreach (PointF p in activeSpline.Points) preview.Add(p);
                PointF end = ResolveGeometryPoint(raw);
                preview.Add(end);
                canvas.PreviewPolylineWorldPoints = SampleCatmullRom(preview, 12);
                canvas.PreviewWorldPoint = end;
            }
            else if (activePrimitivePoints.Count > 0)
            {
                PointF center = activePrimitivePoints[0];
                PointF target = activeTool == "ellipse" && activePrimitivePoints.Count == 1
                    ? ResolveEllipseAxisPoint(center, raw)
                    : ResolveGeometryPoint(raw);
                if (activeTool == "circle")
                    canvas.PreviewPolylineWorldPoints = SampleCirclePreview(center, target, 64);
                else if (activeTool == "ellipse" && activePrimitivePoints.Count == 1)
                    canvas.PreviewPolylineWorldPoints = SampleEllipsePreview(center, target, null, 72);
                else if (activeTool == "ellipse" && activePrimitivePoints.Count >= 2)
                    canvas.PreviewPolylineWorldPoints = SampleEllipsePreview(center, activePrimitivePoints[1], target, 72);
                canvas.PreviewWorldPoint = target;
            }
            else
            {
                canvas.PreviewWorldPoint = ResolveLineStart(raw);
                canvas.PreviewIsFirstPoint = true;
            }
            canvas.Invalidate();
        }

        private static List<PointF> SampleCirclePreview(PointF center, PointF edge, int count)
        {
            double r = DistanceMm(center, edge); List<PointF> pts = new List<PointF>();
            for (int i = 0; i <= count; i++) { double a = 2 * Math.PI * i / count; pts.Add(new PointF((float)(center.X + r * Math.Cos(a)), (float)(center.Y + r * Math.Sin(a)))); }
            return pts;
        }

        private static List<PointF> SampleEllipsePreview(PointF center, PointF axisA, PointF? axisB, int count)
        {
            List<PointF> pts = new List<PointF>();
            if (count < 3) return pts;

            // Use the full defining vectors. Do not project axisB onto a perpendicular
            // direction here: EvaluateTrimCurve uses the original vector as-is. The
            // broad-phase samples and parametric refinement must describe one identical
            // conic, including legacy/mirrored/skewed definitions.
            double ux = axisA.X - center.X;
            double uy = axisA.Y - center.Y;
            double vx, vy;
            if (axisB.HasValue)
            {
                vx = axisB.Value.X - center.X;
                vy = axisB.Value.Y - center.Y;
            }
            else
            {
                // Preserve the historical fallback for preview-only calls without axisB.
                double radius = Math.Sqrt(ux * ux + uy * uy) * 0.5;
                double length = Math.Sqrt(ux * ux + uy * uy);
                if (length <= 1e-12) return pts;
                vx = -uy / length * radius;
                vy = ux / length * radius;
            }

            if (ux * ux + uy * uy <= 1e-18 || vx * vx + vy * vy <= 1e-18)
                return pts;

            for (int i = 0; i <= count; i++)
            {
                double t = 2.0 * Math.PI * i / count;
                double c = Math.Cos(t), sn = Math.Sin(t);
                pts.Add(new PointF(
                    (float)(center.X + ux * c + vx * sn),
                    (float)(center.Y + uy * c + vy * sn)));
            }
            return pts;
        }

        private static List<PointF> SampleCatmullRom(IList<PointF> control, int stepsPerSpan)
        {
            List<PointF> result = new List<PointF>();
            if (control == null || control.Count == 0) return result;
            if (control.Count == 1) { result.Add(control[0]); return result; }
            for (int i = 0; i < control.Count - 1; i++)
            {
                PointF p0 = control[Math.Max(0, i - 1)], p1 = control[i], p2 = control[i + 1], p3 = control[Math.Min(control.Count - 1, i + 2)];
                for (int j = 0; j < stepsPerSpan; j++)
                {
                    double t = (double)j / stepsPerSpan, t2 = t * t, t3 = t2 * t;
                    double x = 0.5 * ((2 * p1.X) + (-p0.X + p2.X) * t + (2 * p0.X - 5 * p1.X + 4 * p2.X - p3.X) * t2 + (-p0.X + 3 * p1.X - 3 * p2.X + p3.X) * t3);
                    double y = 0.5 * ((2 * p1.Y) + (-p0.Y + p2.Y) * t + (2 * p0.Y - 5 * p1.Y + 4 * p2.Y - p3.Y) * t2 + (-p0.Y + 3 * p1.Y - 3 * p2.Y + p3.Y) * t3);
                    result.Add(new PointF((float)x, (float)y));
                }
            }
            result.Add(control[control.Count - 1]); return result;
        }

        // A trimmed spline keeps the original Catmull-Rom control points and stores
        // only its visible parameter interval in Text. No sampled points are ever
        // promoted to control points, so trimming does not alter the curve shape.
        private const string SplineTrimTag = "@TRIM_SPLINE@";

        private static bool TryGetSplineRange(Sketch2DEntity entity, out double start, out double end)
        {
            start = 0.0;
            end = entity == null || entity.Points == null ? 0.0 : Math.Max(0, entity.Points.Count - 1);
            if (entity == null || String.IsNullOrEmpty(entity.Text) ||
                !entity.Text.StartsWith(SplineTrimTag + "|", StringComparison.Ordinal))
                return false;
            string[] fields = entity.Text.Split('|');
            double a, b;
            if (fields.Length != 3 ||
                !Double.TryParse(fields[1], NumberStyles.Float, CultureInfo.InvariantCulture, out a) ||
                !Double.TryParse(fields[2], NumberStyles.Float, CultureInfo.InvariantCulture, out b) ||
                b - a <= 1e-9)
                return false;
            start = Math.Max(0.0, Math.Min(end, a));
            end = Math.Max(start, Math.Min(Math.Max(0, entity.Points.Count - 1), b));
            return end - start > 1e-9;
        }

        private static string EncodeSplineRange(double start, double end)
        {
            return SplineTrimTag + "|" + start.ToString("R", CultureInfo.InvariantCulture) +
                "|" + end.ToString("R", CultureInfo.InvariantCulture);
        }

        private static PointF EvaluateCatmullRom(IList<PointF> control, double parameter)
        {
            if (control == null || control.Count == 0) return PointF.Empty;
            if (control.Count == 1) return control[0];
            double max = control.Count - 1.0;
            parameter = Math.Max(0.0, Math.Min(max, parameter));
            int span = Math.Min(control.Count - 2, (int)Math.Floor(parameter));
            double t = parameter - span, t2 = t * t, t3 = t2 * t;
            PointF p0 = control[Math.Max(0, span - 1)];
            PointF p1 = control[span];
            PointF p2 = control[span + 1];
            PointF p3 = control[Math.Min(control.Count - 1, span + 2)];
            double x = 0.5 * ((2 * p1.X) + (-p0.X + p2.X) * t +
                (2 * p0.X - 5 * p1.X + 4 * p2.X - p3.X) * t2 +
                (-p0.X + 3 * p1.X - 3 * p2.X + p3.X) * t3);
            double y = 0.5 * ((2 * p1.Y) + (-p0.Y + p2.Y) * t +
                (2 * p0.Y - 5 * p1.Y + 4 * p2.Y - p3.Y) * t2 +
                (-p0.Y + 3 * p1.Y - 3 * p2.Y + p3.Y) * t3);
            return new PointF((float)x, (float)y);
        }

        private static List<PointF> SampleCatmullRomRange(IList<PointF> control,
            double start, double end, int stepsPerSpan)
        {
            List<PointF> result = new List<PointF>();
            if (control == null || control.Count < 2 || end - start <= 1e-9) return result;
            start = Math.Max(0.0, Math.Min(control.Count - 1.0, start));
            end = Math.Max(start, Math.Min(control.Count - 1.0, end));
            int steps = Math.Max(2, (int)Math.Ceiling((end - start) * Math.Max(4, stepsPerSpan)));
            for (int i = 0; i <= steps; i++)
                result.Add(EvaluateCatmullRom(control, start + (end - start) * i / steps));
            return result;
        }

        private static List<PointF> SampleSplineEntity(Sketch2DEntity entity, int stepsPerSpan)
        {
            double start, end;
            if (TryGetSplineRange(entity, out start, out end))
                return SampleCatmullRomRange(entity.Points, start, end, stepsPerSpan);
            return SampleCatmullRom(entity.Points, stepsPerSpan);
        }

        private sealed class TrimIntersection
        {
            public double TargetT;
            public PointF Point;
            public int OtherEntityIndex;
            public int OtherSegmentIndex;
            public double OtherT;
        }

        private static List<PointF> GetTrimPolyline(Sketch2DEntity entity)
        {
            if (entity == null || entity.Points == null) return new List<PointF>();
            // Trim intersection sampling is deliberately much denser than display sampling.
            // A coarse polyline can miss a shallow spline/arc crossing and incorrectly
            // conclude that the spline has no intersections.
            // These polylines are broad-phase seeds only. Final coordinates are
            // refined on the original parametric curves by TryRefineTrimIntersection.
            // Avoid hundreds/thousands of samples per curve: that caused quadratic
            // segment-pair work and made ellipse trimming freeze the editor.
            if (entity.Kind == "spline") return SampleSplineEntity(entity, 40);
            if (entity.Kind == "circle" && entity.Points.Count >= 2)
                return SampleCirclePreview(entity.Points[0], entity.Points[1], 256);
            if (entity.Kind == "ellipse" && entity.Points.Count >= 3)
                return SampleEllipsePreview(entity.Points[0], entity.Points[1], entity.Points[2], 256);
            if (entity.Kind == "arc" && entity.Points.Count >= 3)
                return SampleCircularArcForTrim(entity.Points[0], entity.Points[1], entity.Points[2], 256);
            if (entity.Kind == "ellipseArc" && entity.Points.Count >= 5)
                return SampleEllipticalArcForTrim(entity.Points, 256);
            return new List<PointF>(entity.Points);
        }

        private static bool TryGetTrimSplineRange(Sketch2DEntity entity, out double start, out double end)
        {
            start = 0.0;
            end = entity == null || entity.Points == null ? 0.0 : Math.Max(0, entity.Points.Count - 1);
            if (entity == null || entity.Kind != "spline") return false;
            return TryGetSplineRange(entity, out start, out end);
        }

        // Evaluates the actual model curve at normalized parameter t in [0,1].
        // Unlike the tessellated polyline, this is the geometry used to refine
        // intersection locations and therefore preserves analytic conics/splines.
        private static PointF EvaluateTrimCurve(Sketch2DEntity entity, double t)
        {
            t = Math.Max(0.0, Math.Min(1.0, t));
            if (entity == null || entity.Points == null || entity.Points.Count == 0) return PointF.Empty;

            // Iteration 99: intersection refinement now evaluates supported editor
            // curves through the shared analytic geometry kernel. The coarse
            // polyline is used only to find candidate parameter seeds; the final
            // crossing is refined on IPmCurve2, not on display tessellation.
            // Legacy splines remain on their exact existing parameter-range path
            // until their full NURBS payload is available in editor storage.
            if (entity.Kind == "line" || entity.Kind == "circle" || entity.Kind == "arc" ||
                entity.Kind == "ellipse" || entity.Kind == "ellipseArc")
            {
                MyPatternMapper.Geometry.PmLegacyEntityAdapterResult analytic =
                    MyPatternMapper.Geometry.PmLegacyEntityBridge.Import(entity);
                if (analytic.Success && analytic.Curve != null && !analytic.IsOpaque)
                {
                    MyPatternMapper.Geometry.PmPoint2 p = analytic.Curve.PointAt(t);
                    return new PointF((float)p.X, (float)p.Y);
                }
            }

            if (entity.Kind == "spline" && entity.Points.Count >= 2)
            {
                double a, b;
                if (!TryGetTrimSplineRange(entity, out a, out b))
                { a = 0.0; b = entity.Points.Count - 1.0; }
                return EvaluateCatmullRom(entity.Points, a + (b - a) * t);
            }
            if (entity.Kind == "circle" && entity.Points.Count >= 2)
            {
                PointF c = entity.Points[0];
                double r = DistanceMm(c, entity.Points[1]), a = 2.0 * Math.PI * t;
                return new PointF((float)(c.X + r * Math.Cos(a)), (float)(c.Y + r * Math.Sin(a)));
            }
            if (entity.Kind == "ellipse" && entity.Points.Count >= 3)
            {
                PointF c = entity.Points[0], u = entity.Points[1], v = entity.Points[2];
                double a = 2.0 * Math.PI * t;
                return new PointF((float)(c.X + (u.X - c.X) * Math.Cos(a) + (v.X - c.X) * Math.Sin(a)),
                    (float)(c.Y + (u.Y - c.Y) * Math.Cos(a) + (v.Y - c.Y) * Math.Sin(a)));
            }
            if (entity.Kind == "arc" && entity.Points.Count >= 3)
            {
                PointF c = entity.Points[0], a0p = entity.Points[1], a1p = entity.Points[2];
                double r = DistanceMm(c, a0p);
                double a0 = Math.Atan2(a0p.Y - c.Y, a0p.X - c.X);
                double a1 = Math.Atan2(a1p.Y - c.Y, a1p.X - c.X);
                double sweep = a1 - a0; while (sweep < 0.0) sweep += Math.PI * 2.0;
                double a = a0 + sweep * t;
                return new PointF((float)(c.X + r * Math.Cos(a)), (float)(c.Y + r * Math.Sin(a)));
            }
            if (entity.Kind == "ellipseArc" && entity.Points.Count >= 5)
            {
                PointF c = entity.Points[0], up = entity.Points[1], vp = entity.Points[2];
                double ux = up.X - c.X, uy = up.Y - c.Y, vx = vp.X - c.X, vy = vp.Y - c.Y;
                double det = ux * vy - uy * vx;
                if (Math.Abs(det) > 1e-12)
                {
                    Func<PointF, double> param = delegate (PointF q)
                    {
                        double qx = q.X - c.X, qy = q.Y - c.Y;
                        double co = (qx * vy - qy * vx) / det, si = (ux * qy - uy * qx) / det;
                        return Math.Atan2(si, co);
                    };
                    double a0 = param(entity.Points[3]), a1 = param(entity.Points[4]), sweep = a1 - a0;
                    if (det >= 0) { while (sweep < 0) sweep += Math.PI * 2.0; }
                    else { while (sweep > 0) sweep -= Math.PI * 2.0; }
                    double a = a0 + sweep * t;
                    return new PointF((float)(c.X + ux * Math.Cos(a) + vx * Math.Sin(a)),
                        (float)(c.Y + uy * Math.Cos(a) + vy * Math.Sin(a)));
                }
            }

            List<PointF> samples = GetTrimPolyline(entity);
            if (samples == null || samples.Count < 2) return entity.Points[0];
            double f = t * (samples.Count - 1);
            int i = Math.Min(samples.Count - 2, (int)Math.Floor(f));
            return LerpPoint(samples[i], samples[i + 1], f - i);
        }

        private static MyPatternMapper.Geometry.IPmCurve2 GetAnalyticTrimCurve(Sketch2DEntity entity)
        {
            if (entity == null) return null;
            if (entity.Kind != "line" && entity.Kind != "circle" && entity.Kind != "arc" &&
                entity.Kind != "ellipse" && entity.Kind != "ellipseArc") return null;
            MyPatternMapper.Geometry.PmLegacyEntityAdapterResult imported =
                MyPatternMapper.Geometry.PmLegacyEntityBridge.Import(entity);
            return imported.Success && !imported.IsOpaque ? imported.Curve : null;
        }

        private static PointF EvaluateTrimCurve(Sketch2DEntity entity, double t,
            MyPatternMapper.Geometry.IPmCurve2 cachedAnalyticCurve)
        {
            if (cachedAnalyticCurve == null) return EvaluateTrimCurve(entity, t);
            t = Math.Max(0.0, Math.Min(1.0, t));
            MyPatternMapper.Geometry.PmPoint2 p = cachedAnalyticCurve.PointAt(t);
            return new PointF((float)p.X, (float)p.Y);
        }

        private static bool TryRefineTrimIntersection(Sketch2DEntity a, Sketch2DEntity b,
            double ta, double tb, out double refinedA, out double refinedB, out PointF point)
        {
            // Seeds come from a segment/segment crossing. Refine them against the
            // original parametric entities, with a damped least-squares solver.
            // Unlike the previous undamped Newton step this remains stable for
            // shallow-angle line/conic and spline/conic intersections.
            refinedA = Math.Max(0.0, Math.Min(1.0, ta));
            refinedB = Math.Max(0.0, Math.Min(1.0, tb));
            point = PointF.Empty;

            const double parameterStep = 1e-5;
            const double acceptResidual = 0.003;
            double bestResidual = Double.MaxValue;
            double bestA = refinedA, bestB = refinedB;
            // Import once per candidate pair. Rebuilding the analytic wrapper in
            // every solver evaluation would add avoidable allocation overhead.
            MyPatternMapper.Geometry.IPmCurve2 analyticA = GetAnalyticTrimCurve(a);
            MyPatternMapper.Geometry.IPmCurve2 analyticB = GetAnalyticTrimCurve(b);

            for (int iteration = 0; iteration < 80; iteration++)
            {
                PointF pa = EvaluateTrimCurve(a, refinedA, analyticA);
                PointF pb = EvaluateTrimCurve(b, refinedB, analyticB);
                double fx = pa.X - pb.X, fy = pa.Y - pb.Y;
                double residual2 = fx * fx + fy * fy;
                if (residual2 < bestResidual)
                {
                    bestResidual = residual2;
                    bestA = refinedA;
                    bestB = refinedB;
                }
                if (residual2 <= acceptResidual * acceptResidual)
                {
                    point = new PointF((pa.X + pb.X) * 0.5f, (pa.Y + pb.Y) * 0.5f);
                    return true;
                }

                double a0 = Math.Max(0.0, refinedA - parameterStep);
                double a1 = Math.Min(1.0, refinedA + parameterStep);
                double b0 = Math.Max(0.0, refinedB - parameterStep);
                double b1 = Math.Min(1.0, refinedB + parameterStep);
                if (a1 - a0 < 1e-12 || b1 - b0 < 1e-12) break;

                PointF ap0 = EvaluateTrimCurve(a, a0, analyticA), ap1 = EvaluateTrimCurve(a, a1, analyticA);
                PointF bp0 = EvaluateTrimCurve(b, b0, analyticB), bp1 = EvaluateTrimCurve(b, b1, analyticB);
                double ax = (ap1.X - ap0.X) / (a1 - a0);
                double ay = (ap1.Y - ap0.Y) / (a1 - a0);
                double bx = (bp1.X - bp0.X) / (b1 - b0);
                double by = (bp1.Y - bp0.Y) / (b1 - b0);

                // Minimize |A(t)-B(u)|². Small diagonal damping handles near-parallel
                // tangents where the exact 2x2 Newton matrix becomes ill-conditioned.
                double j00 = ax, j01 = -bx, j10 = ay, j11 = -by;
                double g0 = j00 * fx + j10 * fy;
                double g1 = j01 * fx + j11 * fy;
                double h00 = j00 * j00 + j10 * j10;
                double h01 = j00 * j01 + j10 * j11;
                double h11 = j01 * j01 + j11 * j11;
                double damping = Math.Max(1e-12, (h00 + h11) * 1e-10);
                h00 += damping;
                h11 += damping;
                double det = h00 * h11 - h01 * h01;
                if (Math.Abs(det) < 1e-20) break;

                double da = (-g0 * h11 + g1 * h01) / det;
                double db = (-g1 * h00 + g0 * h01) / det;
                if (Double.IsNaN(da) || Double.IsInfinity(da) ||
                    Double.IsNaN(db) || Double.IsInfinity(db)) break;

                bool improved = false;
                double scale = 1.0;
                for (int lineSearch = 0; lineSearch < 16; lineSearch++)
                {
                    double na = Math.Max(0.0, Math.Min(1.0, refinedA + da * scale));
                    double nb = Math.Max(0.0, Math.Min(1.0, refinedB + db * scale));
                    PointF qa = EvaluateTrimCurve(a, na, analyticA);
                    PointF qb = EvaluateTrimCurve(b, nb, analyticB);
                    double nx = qa.X - qb.X, ny = qa.Y - qb.Y;
                    double nr2 = nx * nx + ny * ny;
                    if (nr2 < residual2 - 1e-16)
                    {
                        refinedA = na;
                        refinedB = nb;
                        improved = true;
                        break;
                    }
                    scale *= 0.5;
                }
                if (!improved) break;
            }

            // Accept the best refined pair only when it is genuinely coincident.
            refinedA = bestA;
            refinedB = bestB;
            PointF qaBest = EvaluateTrimCurve(a, refinedA, analyticA);
            PointF qbBest = EvaluateTrimCurve(b, refinedB, analyticB);
            if (DistanceMm(qaBest, qbBest) <= acceptResidual)
            {
                point = new PointF((qaBest.X + qbBest.X) * 0.5f,
                    (qaBest.Y + qbBest.Y) * 0.5f);
                return true;
            }
            return false;
        }

        private static List<PointF> SampleCircularArcForTrim(PointF center, PointF start, PointF end, int count)
        {
            List<PointF> points = new List<PointF>();
            double radius = DistanceMm(center, start);
            if (radius <= 1e-9) return points;
            double a0 = Math.Atan2(start.Y - center.Y, start.X - center.X);
            double a1 = Math.Atan2(end.Y - center.Y, end.X - center.X);
            double sweep = a1 - a0;
            while (sweep < 0.0) sweep += Math.PI * 2.0;
            if (sweep <= 1e-10) return points;
            for (int i = 0; i <= count; i++)
            {
                double a = a0 + sweep * i / count;
                points.Add(new PointF((float)(center.X + radius * Math.Cos(a)),
                    (float)(center.Y + radius * Math.Sin(a))));
            }
            return points;
        }

        private static List<PointF> SampleEllipticalArcForTrim(IList<PointF> data, int count)
        {
            List<PointF> points = new List<PointF>();
            if (data == null || data.Count < 5) return points;
            PointF center = data[0], axisU = data[1], axisV = data[2];
            double ux = axisU.X - center.X, uy = axisU.Y - center.Y;
            double vx = axisV.X - center.X, vy = axisV.Y - center.Y;
            double det = ux * vy - uy * vx;
            if (Math.Abs(det) <= 1e-12) return points;

            Func<PointF, double> parameter = delegate (PointF point)
            {
                double qx = point.X - center.X, qy = point.Y - center.Y;
                double cosine = (qx * vy - qy * vx) / det;
                double sine = (ux * qy - uy * qx) / det;
                return Math.Atan2(sine, cosine);
            };

            double start = parameter(data[3]);
            double end = parameter(data[4]);
            double sweep = end - start;
            if (det >= 0.0) { while (sweep < 0.0) sweep += Math.PI * 2.0; }
            else { while (sweep > 0.0) sweep -= Math.PI * 2.0; }
            if (Math.Abs(sweep) <= 1e-10) return points;
            for (int i = 0; i <= count; i++)
            {
                double a = start + sweep * i / count;
                points.Add(new PointF((float)(center.X + ux * Math.Cos(a) + vx * Math.Sin(a)),
                    (float)(center.Y + uy * Math.Cos(a) + vy * Math.Sin(a))));
            }
            return points;
        }

        private static double SegmentParameter(PointF a, PointF b, PointF pnt)
        {
            double dx = b.X - a.X, dy = b.Y - a.Y;
            double den = dx * dx + dy * dy;
            if (den <= 1e-16) return 0.0;
            return Math.Max(0.0, Math.Min(1.0, ((pnt.X - a.X) * dx + (pnt.Y - a.Y) * dy) / den));
        }

        private static double DistanceToSegmentMm(PointF pnt, PointF a, PointF b)
        {
            PointF projection;
            TryProjectToSegment(pnt, a, b, out projection);
            return DistanceMm(pnt, projection);
        }

        private static bool IsTrimCandidate(Sketch2DEntity entity)
        {
            if (entity == null || entity.Points == null) return false;
            return entity.Kind == "line" || entity.Kind == "chain" || entity.Kind == "poly" ||
                   entity.Kind == "polygon" || entity.Kind == "spline" || entity.Kind == "circle" ||
                   entity.Kind == "ellipse" || entity.Kind == "arc" || entity.Kind == "ellipseArc";
        }

        private static bool IsCurvedTrimEntity(Sketch2DEntity entity)
        {
            return entity != null && (entity.Kind == "spline" || entity.Kind == "circle" ||
                entity.Kind == "ellipse" || entity.Kind == "arc" || entity.Kind == "ellipseArc");
        }

        private static List<PointF> BuildTrimFragment(List<PointF> source, int firstSegment, double firstT,
            int lastSegment, double lastT, bool wrap)
        {
            List<PointF> result = new List<PointF>();
            if (source == null || source.Count < 2) return result;

            // Segment indices are meaningful only for the sampled polyline passed
            // into this method. Do not let a parameter from another representation
            // (for example, a 0..256 sample index) index a short native point list.
            // Returning an empty fragment is safer than corrupting geometry or
            // crashing SOLIDWORKS; the caller keeps the original entity on failure.
            int maxSegment = source.Count - 2;
            if (firstSegment < 0 || firstSegment > maxSegment ||
                lastSegment < 0 || lastSegment > maxSegment)
                return result;
            if (Double.IsNaN(firstT) || Double.IsInfinity(firstT) ||
                Double.IsNaN(lastT) || Double.IsInfinity(lastT))
                return result;

            firstT = Math.Max(0.0, Math.Min(1.0, firstT));
            lastT = Math.Max(0.0, Math.Min(1.0, lastT));
            PointF first = LerpPoint(source[firstSegment], source[firstSegment + 1], firstT);
            PointF last = LerpPoint(source[lastSegment], source[lastSegment + 1], lastT);
            result.Add(first);
            int i = firstSegment + 1;
            int guard = 0;
            while (guard++ < source.Count + 2)
            {
                if (i >= source.Count - 1)
                {
                    if (!wrap) break;
                    i = 0;
                }
                if (i == lastSegment) break;
                PointF p = source[i];
                if (DistanceMm(result[result.Count - 1], p) > 1e-5) result.Add(p);
                i++;
            }
            if (DistanceMm(result[result.Count - 1], last) > 1e-5) result.Add(last);
            return result;
        }

        private static PointF LerpPoint(PointF a, PointF b, double t)
        {
            return new PointF((float)(a.X + (b.X - a.X) * t), (float)(a.Y + (b.Y - a.Y) * t));
        }

        private static PointF EvaluateTrimPointOnEntity(Sketch2DEntity entity, double normalized)
        {
            return EvaluateTrimCurve(entity, normalized);
        }

        // Split every entity crossing the target at the exact same refined
        // intersection parameters. Each fragment keeps its native geometry.
        // Endpoint coordinates are identical to the target cut points; the
        // topology synchronizer assigns shared persistent node IDs on save.
        private void SplitCrossingEntitiesAtHits(Sketch2DEntity target,
            List<TrimIntersection> hits)
        {
            Dictionary<int, List<TrimIntersection>> byEntity =
                new Dictionary<int, List<TrimIntersection>>();
            for (int i = 0; i < hits.Count; i++)
            {
                TrimIntersection h = hits[i];
                if (h.OtherEntityIndex < 0 || h.OtherEntityIndex >= entities.Count) continue;
                List<TrimIntersection> list;
                if (!byEntity.TryGetValue(h.OtherEntityIndex, out list))
                {
                    list = new List<TrimIntersection>();
                    byEntity[h.OtherEntityIndex] = list;
                }
                list.Add(h);
            }

            List<int> indices = new List<int>(byEntity.Keys);
            indices.Sort();
            indices.Reverse(); // preserve remaining source indices while replacing entities

            foreach (int index in indices)
            {
                if (index < 0 || index >= entities.Count) continue;
                Sketch2DEntity source = entities[index];
                if (source == null || Object.ReferenceEquals(source, target)) continue;

                List<TrimIntersection> cuts = byEntity[index];
                cuts.Sort(delegate (TrimIntersection a, TrimIntersection b)
                { return a.OtherT.CompareTo(b.OtherT); });

                List<double> parameters = new List<double>();
                List<PointF> points = new List<PointF>();
                for (int i = 0; i < cuts.Count; i++)
                {
                    double t = Math.Max(0.0, Math.Min(1.0, cuts[i].OtherT));
                    if (parameters.Count == 0 || Math.Abs(t - parameters[parameters.Count - 1]) > 1e-6)
                    {
                        parameters.Add(t);
                        points.Add(cuts[i].Point);
                    }
                }
                if (parameters.Count == 0) continue;

                List<Sketch2DEntity> fragments = new List<Sketch2DEntity>();
                bool closed = source.Kind == "circle" || source.Kind == "ellipse" ||
                    source.Kind == "poly" || source.Kind == "polygon";

                if (source.Kind == "spline" || source.Kind == "circle" || source.Kind == "ellipse" ||
                    source.Kind == "arc" || source.Kind == "ellipseArc")
                {
                    // All curved geometry is split by the dedicated analytic kernel.
                    // Splines retain their original control polygon/parameter range;
                    // circles and ellipses remain circular/elliptical arcs.
                    fragments = AnalyticTrimKernel.SplitAtParameters(source, parameters);
                }
                else
                {
                    // Linear entities are split at the actual intersection points.
                    // Preserve every original vertex and insert the refined crossing point.
                    List<PointF> poly = new List<PointF>(source.Points);
                    List<Tuple<double, PointF>> inserts = new List<Tuple<double, PointF>>();
                    for (int i = 0; i < parameters.Count; i++)
                    {
                        double f = parameters[i] * Math.Max(1, poly.Count - 1);
                        int seg = Math.Min(poly.Count - 2, (int)Math.Floor(f));
                        double local = f - seg;
                        inserts.Add(Tuple.Create((double)seg + local, points[i]));
                    }
                    List<PointF> expanded = new List<PointF>();
                    for (int seg = 0; seg + 1 < poly.Count; seg++)
                    {
                        if (seg == 0) expanded.Add(poly[seg]);
                        for (int k = 0; k < inserts.Count; k++)
                        {
                            if (Math.Floor(inserts[k].Item1) == seg)
                            {
                                PointF q = inserts[k].Item2;
                                if (DistanceMm(expanded[expanded.Count - 1], q) > 1e-5) expanded.Add(q);
                            }
                        }
                        expanded.Add(poly[seg + 1]);
                    }
                    int last = 0;
                    for (int k = 0; k < expanded.Count; k++)
                    {
                        if (k == 0) { last = 0; continue; }
                        // Split at every inserted crossing coordinate.
                        bool isCut = false;
                        for (int q = 0; q < points.Count; q++)
                            if (DistanceMm(expanded[k], points[q]) < 0.002) { isCut = true; break; }
                        if (isCut)
                        {
                            List<PointF> partPoints = expanded.GetRange(last, k - last + 1);
                            if (partPoints.Count >= 2)
                                fragments.Add(new Sketch2DEntity
                                {
                                    Kind = source.Kind == "line" ? "line" : "chain",
                                    Points = partPoints,
                                    Construction = source.Construction
                                });
                            last = k;
                        }
                    }
                    if (expanded.Count - last >= 2)
                        fragments.Add(new Sketch2DEntity
                        {
                            Kind = source.Kind == "line" ? "line" : "chain",
                            Points = expanded.GetRange(last, expanded.Count - last),
                            Construction = source.Construction
                        });
                }

                if (fragments.Count > 0)
                {
                    entities.RemoveAt(index);
                    entities.InsertRange(index, fragments);
                }
            }
        }

        private void TrimGeometryAt(PointF pick)
        {
            TraceEditor("TRIM_CLICK", "pick=" + TracePoint(pick) + "; " + TraceGeometryState());
            try
            {
                TrimGeometryAtCore(pick);
                TraceEditor("TRIM_RETURN", TraceGeometryState());
            }
            catch (Exception ex)
            {
                // A malformed/degenerate intersection must not terminate the editor.
                TraceEditor("TRIM_EXCEPTION", ex.ToString() + "; " + TraceGeometryState());
                UpdateStatus("Не удалось выполнить отсечение: " + ex.Message +
                    ". Геометрия оставлена без изменений; инструмент остаётся активным.");
                try { canvas.Focus(); } catch { }
            }
        }

        private void TrimGeometryAtCore(PointF pick)
        {
            int targetIndex = -1, targetSegment = -1;
            double targetT = 0.0;
            double bestDistance = Math.Max(0.35, 8.0 / Math.Max(1e-6, viewport.PixelsPerMillimetre));
            List<PointF> targetSamples = null;
            bool targetClosed = false;

            // Pick the actual entity (including spline/circle/ellipse), using its displayed curve.
            for (int ei = 0; ei < entities.Count; ei++)
            {
                Sketch2DEntity entity = entities[ei];
                if (!IsTrimCandidate(entity)) continue;
                List<PointF> samples = GetTrimPolyline(entity);
                if (samples == null || samples.Count < 2) continue;
                bool closed = entity.Kind == "circle" || entity.Kind == "ellipse" ||
                    entity.Kind == "poly" || entity.Kind == "polygon";
                if (closed && DistanceMm(samples[0], samples[samples.Count - 1]) > 1e-5)
                    samples.Add(samples[0]);
                for (int si = 0; si + 1 < samples.Count; si++)
                {
                    double d = DistanceToSegmentMm(pick, samples[si], samples[si + 1]);
                    // Choose the geometrically closest curve under the cursor.
                    // The previous tie-breaker preferred later entities, which could
                    // select a crossing spline instead of the analytic arc being clicked.
                    if (d < bestDistance)
                    {
                        bestDistance = d; targetIndex = ei; targetSegment = si;
                        targetT = SegmentParameter(samples[si], samples[si + 1], pick);
                        targetSamples = samples; targetClosed = closed;
                    }
                }
            }
            if (targetIndex < 0 || targetSamples == null)
            {
                TraceEditor("TRIM_NO_TARGET", "pick=" + TracePoint(pick) + "; toleranceMm=" + bestDistance.ToString("R", CultureInfo.InvariantCulture));
                UpdateStatus("Не найдена геометрия для отсечения. Щёлкните ближе к линии или кривой.");
                return;
            }

            Sketch2DEntity target = entities[targetIndex];
            TraceEditor("TRIM_TARGET", "index=" + targetIndex + "; kind=" + target.Kind + "; segment=" + targetSegment + "; targetT=" + targetT.ToString("R", CultureInfo.InvariantCulture) + "; distanceMm=" + bestDistance.ToString("R", CultureInfo.InvariantCulture) + "; samples=" + (targetSamples == null ? 0 : targetSamples.Count) + "; points=" + target.Points.Count);
            double splineRangeStart = 0.0, splineRangeEnd = Math.Max(0, target.Points.Count - 1);
            bool targetIsSpline = target.Kind == "spline";
            if (targetIsSpline)
            {
                double storedStart, storedEnd;
                if (TryGetSplineRange(target, out storedStart, out storedEnd))
                { splineRangeStart = storedStart; splineRangeEnd = storedEnd; }
            }
            List<TrimIntersection> intersections = new List<TrimIntersection>();
            TraceEditor("TRIM_SEARCH_BEGIN", "targetIndex=" + targetIndex + "; targetKind=" + target.Kind + "; entityCount=" + entities.Count + "; targetSamples=" + targetSamples.Count);
            for (int oi = 0; oi < entities.Count; oi++)
            {
                if (oi == targetIndex) continue;
                Sketch2DEntity otherEntity = entities[oi];
                if (!IsTrimCandidate(otherEntity)) continue;
                List<PointF> other = GetTrimPolyline(otherEntity);
                if (other == null || other.Count < 2) continue;
                if ((otherEntity.Kind == "circle" || otherEntity.Kind == "ellipse" ||
                     otherEntity.Kind == "poly" || otherEntity.Kind == "polygon") &&
                    DistanceMm(other[0], other[other.Count - 1]) > 1e-5) other.Add(other[0]);
                for (int ti = 0; ti + 1 < targetSamples.Count; ti++)
                {
                    for (int sj = 0; sj + 1 < other.Count; sj++)
                    {
                        PointF cross;
                        if (!SegmentBoundsOverlap(targetSamples[ti], targetSamples[ti + 1],
                            other[sj], other[sj + 1], 0.0005)) continue;
                        if (!TrySegmentIntersection(targetSamples[ti], targetSamples[ti + 1],
                            other[sj], other[sj + 1], out cross)) continue;
                        double localT = SegmentParameter(targetSamples[ti], targetSamples[ti + 1], cross);
                        double seedTarget = (ti + localT) / Math.Max(1.0, targetSamples.Count - 1.0);
                        double seedOther = (sj + SegmentParameter(other[sj], other[sj + 1], cross)) /
                            Math.Max(1.0, other.Count - 1.0);
                        double refinedTarget, refinedOther;
                        PointF refinedPoint;
                        if (!TryRefineTrimIntersection(target, otherEntity, seedTarget, seedOther,
                            out refinedTarget, out refinedOther, out refinedPoint)) continue;

                        double globalT = targetIsSpline
                            ? splineRangeStart + (splineRangeEnd - splineRangeStart) * refinedTarget
                            : refinedTarget * (targetSamples.Count - 1.0);
                        double pickSamplePosition = targetSegment + targetT;
                        if (Math.Abs(globalT - pickSamplePosition) < 1e-4) continue;
                        cross = refinedPoint;
                        bool duplicate = false;
                        for (int k = 0; k < intersections.Count; k++)
                        {
                            if (intersections[k].OtherEntityIndex == oi &&
                                Math.Abs(intersections[k].TargetT - globalT) < 1e-5 &&
                                DistanceMm(intersections[k].Point, cross) < 0.002)
                            { duplicate = true; break; }
                        }
                        if (!duplicate)
                            intersections.Add(new TrimIntersection
                            {
                                TargetT = globalT,
                                Point = cross,
                                OtherEntityIndex = oi,
                                OtherSegmentIndex = sj,
                                OtherT = (otherEntity.Kind == "line" || otherEntity.Kind == "chain" ||
                                    otherEntity.Kind == "poly" || otherEntity.Kind == "polygon")
                                    ? (sj + SegmentParameter(other[sj], other[sj + 1], cross)) /
                                        Math.Max(1.0, other.Count - 1.0)
                                    : refinedOther
                            });
                    }
                }
            }

            intersections.Sort(delegate (TrimIntersection x, TrimIntersection y) { return x.TargetT.CompareTo(y.TargetT); });
            MyPatternMapperAddin.WriteDiagnosticLog("TRIM: phase=intersection-search; kind=" + target.Kind +
                "; closed=" + targetClosed + "; intersections=" + intersections.Count +
                "; targetSamples=" + (targetSamples == null ? 0 : targetSamples.Count) +
                "; targetPoints=" + (target.Points == null ? 0 : target.Points.Count));
            for (int logHit = 0; logHit < intersections.Count; logHit++)
            {
                TrimIntersection hit = intersections[logHit];
                string otherKind = hit.OtherEntityIndex >= 0 && hit.OtherEntityIndex < entities.Count && entities[hit.OtherEntityIndex] != null ? entities[hit.OtherEntityIndex].Kind : "<missing>";
                MyPatternMapperAddin.WriteDiagnosticLog("EDITOR TRACE: session=" + editorTraceSessionId + "; action=TRIM_HIT; ordinal=" + logHit + "; targetT=" + hit.TargetT.ToString("R", CultureInfo.InvariantCulture) + "; otherIndex=" + hit.OtherEntityIndex + "; otherKind=" + otherKind + "; otherT=" + hit.OtherT.ToString("R", CultureInfo.InvariantCulture) + "; point=" + TracePoint(hit.Point));
            }
            if (intersections.Count == 0)
            {
                TraceEditor("TRIM_NO_INTERSECTIONS", "targetIndex=" + targetIndex + "; kind=" + target.Kind + "; " + TraceGeometryState());
                // Do not delete a spline when the sampled intersection search returns
                // zero hits. Shallow/tangent spline-conic crossings can be missed by
                // tessellation; deleting here would destroy valid geometry.
                if (targetIsSpline)
                {
                    UpdateStatus("Пересечения сплайна не удалось подтвердить. Сплайн оставлен без изменений; попробуйте щёлкнуть дальше от узла пересечения.");
                    canvas.Focus();
                    return;
                }

                if (target.Kind == "circle" || target.Kind == "ellipse" ||
                    target.Kind == "arc" || target.Kind == "ellipseArc")
                {
                    UpdateStatus("Пересечение аналитической кривой не подтверждено. Геометрия сохранена; она не будет удалена из-за возможного пропуска пересечения.");
                    canvas.Focus();
                    return;
                }

                PushUndoSnapshot();
                entities.RemoveAt(targetIndex);
                ClearSelection(); RefreshEditorGeometry();
                UpdateStatus("Пересечений не найдено: выбранная геометрия удалена. Инструмент «Отсечь» остаётся активным.");
                canvas.Focus();
                return;
            }

            double pickPosition = targetSegment + targetT;
            if (targetIsSpline && targetSamples.Count > 1)
                pickPosition = splineRangeStart + (splineRangeEnd - splineRangeStart) *
                    (pickPosition / (targetSamples.Count - 1.0));
            TrimIntersection before = null, after = null;
            for (int i = 0; i < intersections.Count; i++)
            {
                if (intersections[i].TargetT < pickPosition && (before == null || intersections[i].TargetT > before.TargetT)) before = intersections[i];
                if (intersections[i].TargetT > pickPosition && (after == null || intersections[i].TargetT < after.TargetT)) after = intersections[i];
            }

            // A closed curve needs two distinct crossings to define a removable interval.
            if (targetClosed && intersections.Count < 2)
            {
                UpdateStatus("Найдено меньше двух пересечений замкнутой кривой. Для отсечения участка нужны две границы.");
                canvas.Focus();
                return;
            }

            // Closed curves wrap around their parameter seam. For an open curve, the nearest
            // missing boundary is the corresponding endpoint of the curve.
            List<PointF> firstFragment = null, secondFragment = null;
            if (targetClosed && intersections.Count >= 2)
            {
                if (before == null) before = intersections[intersections.Count - 1];
                if (after == null) after = intersections[0];
                int beforeSeg = Math.Max(0, Math.Min(targetSamples.Count - 2, (int)Math.Floor(before.TargetT)));
                int afterSeg = Math.Max(0, Math.Min(targetSamples.Count - 2, (int)Math.Floor(after.TargetT)));
                double beforeLocal = before.TargetT - beforeSeg, afterLocal = after.TargetT - afterSeg;
                // Keep the complementary arc (after -> before) around the closed curve.
                firstFragment = BuildTrimFragment(targetSamples, afterSeg, afterLocal, beforeSeg, beforeLocal, true);
            }
            else
            {
                double left = before == null ? 0.0 : before.TargetT;
                double right = after == null ? targetSamples.Count - 1.0 : after.TargetT;
                if (!targetIsSpline)
                {
                    if (before != null)
                    {
                        int seg = (int)Math.Floor(left); double t = left - seg;
                        firstFragment = BuildTrimFragment(targetSamples, 0, 0.0, seg, t, false);
                    }
                    if (after != null)
                    {
                        int seg = (int)Math.Floor(right); double t = right - seg;
                        secondFragment = BuildTrimFragment(targetSamples, seg, t, targetSamples.Count - 2, 1.0, false);
                    }
                }
            }

            // Preserve exact conic geometry when trimming a complete circle or ellipse,
            // and when trimming an already-created arc. A second trim must not turn
            // the remaining circular/elliptical arcs into sampled splines.
            Sketch2DEntity analyticRemainder = null;
            List<Sketch2DEntity> analyticFragments = new List<Sketch2DEntity>();
            if (!targetClosed && target.Kind == "arc" && target.Points.Count >= 3)
            {
                if (before != null && DistanceMm(target.Points[1], before.Point) > 1e-5)
                    analyticFragments.Add(new Sketch2DEntity
                    {
                        Kind = "arc",
                        Construction = target.Construction,
                        Points = new List<PointF> { target.Points[0], target.Points[1], before.Point }
                    });
                if (after != null && DistanceMm(after.Point, target.Points[2]) > 1e-5)
                    analyticFragments.Add(new Sketch2DEntity
                    {
                        Kind = "arc",
                        Construction = target.Construction,
                        Points = new List<PointF> { target.Points[0], after.Point, target.Points[2] }
                    });
            }
            else if (!targetClosed && target.Kind == "ellipseArc" && target.Points.Count >= 5)
            {
                if (before != null && DistanceMm(target.Points[3], before.Point) > 1e-5)
                    analyticFragments.Add(new Sketch2DEntity
                    {
                        Kind = "ellipseArc",
                        Construction = target.Construction,
                        Points = new List<PointF> { target.Points[0], target.Points[1], target.Points[2], target.Points[3], before.Point }
                    });
                if (after != null && DistanceMm(after.Point, target.Points[4]) > 1e-5)
                    analyticFragments.Add(new Sketch2DEntity
                    {
                        Kind = "ellipseArc",
                        Construction = target.Construction,
                        Points = new List<PointF> { target.Points[0], target.Points[1], target.Points[2], after.Point, target.Points[4] }
                    });
            }
            if (targetClosed && target.Kind == "circle" && target.Points.Count >= 2 &&
                before != null && after != null &&
                DistanceMm(after.Point, before.Point) > 1e-5)
            {
                analyticRemainder = new Sketch2DEntity
                {
                    Kind = "arc",
                    Construction = target.Construction,
                    Points = new List<PointF> { target.Points[0], after.Point, before.Point }
                };
            }
            else if (targetClosed && target.Kind == "ellipse" && target.Points.Count >= 3 &&
                before != null && after != null &&
                DistanceMm(after.Point, before.Point) > 1e-5)
            {
                analyticRemainder = new Sketch2DEntity
                {
                    Kind = "ellipseArc",
                    Construction = target.Construction,
                    Points = new List<PointF>
                    {
                        target.Points[0], target.Points[1], target.Points[2], after.Point, before.Point
                    }
                };
            }

            // Never allow an analytic conic to fall through to the polyline
            // fragment path. That fallback used to label sampled ellipse points
            // as a spline, which is exactly how an oval turned into hundreds of
            // editable-looking points after trimming.
            bool targetIsConic = target.Kind == "circle" || target.Kind == "ellipse" ||
                target.Kind == "arc" || target.Kind == "ellipseArc";
            string trimBranch = analyticRemainder != null ? "analyticRemainder" :
                (analyticFragments.Count > 0 ? "analyticFragments" :
                (targetIsSpline ? "splineRange" : (targetIsConic ? "CONIC-NO-ANALYTIC-RESULT" : "linearPolyline")));
            MyPatternMapperAddin.WriteDiagnosticLog("TRIM: phase=fragment-build; kind=" + target.Kind +
                "; closed=" + targetClosed + "; branch=" + trimBranch +
                "; intersections=" + intersections.Count +
                "; before=" + (before == null ? "null" : before.TargetT.ToString("R", CultureInfo.InvariantCulture)) +
                "; after=" + (after == null ? "null" : after.TargetT.ToString("R", CultureInfo.InvariantCulture)));
            if (targetIsConic && analyticRemainder == null && analyticFragments.Count == 0)
            {
                if ((target.Kind == "arc" || target.Kind == "ellipseArc") && !targetClosed &&
                    before != null && after != null)
                {
                    // The click selected the only remaining interval: both retained
                    // tails are degenerate because the cuts coincide with its ends.
                    PushUndoSnapshot();
                    entities.Remove(target);
                    ContourNodeModel.Synchronize(entities, 0.015f);
                    ClearSelection();
                    RefreshEditorGeometry();
                    UpdateStatus("Участок отсечён: элемент удалён целиком. Инструмент «Отсечь» остаётся активным; Esc — выход.");
                    canvas.Focus();
                    return;
                }
                UpdateStatus("Отсечение отменено: не удалось построить аналитическую дугу. Исходная геометрия сохранена.");
                canvas.Focus();
                return;
            }
            // Capture the complete pre-trim state before splitting either side,
            // so Ctrl+Z restores both the target and every crossing entity.
            PushUndoSnapshot();

            // Split every intersecting entity at the same refined locations before
            // replacing the target. This creates matching endpoints on both sides
            // of each crossing, instead of leaving decorative orphan nodes.
            SplitCrossingEntitiesAtHits(target, intersections);
            targetIndex = entities.IndexOf(target);
            if (targetIndex < 0)
            {
                UpdateStatus("Не удалось восстановить целевой объект после разделения пересечений.");
                return;
            }


            // Preserve native geometry. Only a genuine spline may use the spline
            // parameter-range representation. Conics must be emitted above as
            // arc/ellipseArc entities; lines remain line/chain entities.
            string fragmentKind = targetIsSpline ? "spline" :
                (target.Kind == "line" ? "line" : "chain");
            entities.RemoveAt(targetIndex);
            int insertAt = Math.Min(targetIndex, entities.Count);
            if (analyticRemainder != null)
            {
                entities.Insert(insertAt, analyticRemainder);
            }
            else if (analyticFragments.Count > 0)
            {
                for (int i = 0; i < analyticFragments.Count; i++)
                    entities.Insert(insertAt + i, analyticFragments[i]);
            }
            else if (targetIsSpline)
            {
                if (before != null && before.TargetT - splineRangeStart > 1e-8)
                {
                    Sketch2DEntity leftSpline = target.Clone();
                    leftSpline.Text = EncodeSplineRange(splineRangeStart, before.TargetT);
                    leftSpline.StartNodeId = 0; leftSpline.EndNodeId = 0;
                    entities.Insert(insertAt++, leftSpline);
                }
                if (after != null && splineRangeEnd - after.TargetT > 1e-8)
                {
                    Sketch2DEntity rightSpline = target.Clone();
                    rightSpline.Text = EncodeSplineRange(after.TargetT, splineRangeEnd);
                    rightSpline.StartNodeId = 0; rightSpline.EndNodeId = 0;
                    entities.Insert(insertAt, rightSpline);
                }
            }
            else
            {
                if (firstFragment != null && firstFragment.Count >= 2)
                    entities.Insert(insertAt++, new Sketch2DEntity { Kind = fragmentKind, Points = firstFragment, Construction = target.Construction });
                if (secondFragment != null && secondFragment.Count >= 2)
                    entities.Insert(insertAt, new Sketch2DEntity { Kind = fragmentKind, Points = secondFragment, Construction = target.Construction });
            }

            // Assign persistent shared endpoint IDs to matching cut locations.
            // Both the target arc and the newly split crossing fragments now
            // participate in the same topology graph.
            ContourNodeModel.Synchronize(entities, 0.015f);
            ClearSelection();
            RefreshEditorGeometry();
            UpdateStatus("Участок отсечён; пересекающие элементы разделены, общие узлы связаны. Инструмент «Отсечь» остаётся активным; Esc — выход.");
            TraceEditor("TRIM_COMPLETE", TraceGeometryState());
            canvas.Focus();
        }

        private void OnCanvasPointerPressed(Point screen, bool ctrl, bool doubleClick)
        {
            PointF world = ScreenToWorldPoint(screen);
            TraceEditor("POINTER_DOWN", "screen=(" + screen.X + "," + screen.Y + "); world=" + TracePoint(world) + "; ctrl=" + ctrl + "; doubleClick=" + doubleClick + "; " + TraceGeometryState());
            if (mirrorAxisPicking)
            {
                if (!mirrorAxisStart.HasValue) { mirrorAxisStart = world; UpdateStatus("Укажите вторую точку оси зеркала."); }
                else { PointF axisEnd = world; mirrorAxisPicking = false; mirrorButton.BackColor = Color.FromArgb(58, 62, 70); MirrorSelection(mirrorAxisStart.Value, axisEnd); mirrorAxisStart = null; }
                return;
            }
            if (activeTool == "trim")
            {
                TrimGeometryAt(world);
                return;
            }
            if (activeTool == "circle" || activeTool == "ellipse")
            {
                TraceEditor("PRIMITIVE_CLICK", "kind=" + activeTool + "; raw=" + TracePoint(world) + "; stagePoints=" + activePrimitivePoints.Count);
                HandlePrimitiveClick(world, activeTool);
                return;
            }
            if (activeTool == "spline")
            {
                TraceEditor("SPLINE_CLICK", "raw=" + TracePoint(world) + "; doubleClick=" + doubleClick + "; existingPoints=" + (activeSpline == null ? 0 : activeSpline.Points.Count));
                HandleSplineClick(world, doubleClick);
                return;
            }
            if (activeTool == "line")
            {
                if (doubleClick && activeChain != null)
                {
                    // A double-click ends the chain without accepting the live preview.
                    CancelPreviewSegmentAndFinish();
                    SetTool("select");
                    return;
                }

                if (activeChain == null)
                {
                    PushUndoSnapshot();
                    ClearSelection();
                    activeChain = new Sketch2DEntity();
                    activeChain.Kind = "chain";
                    activeChain.Construction = constructionMode;

                    PointF first = ResolveLineStart(world);
                    TraceEditor("LINE_START_RESOLVED", "raw=" + TracePoint(world) + "; resolved=" + TracePoint(first) + "; construction=" + constructionMode);
                    activeChain.Points.Add(first); // last committed vertex
                    activeChain.Points.Add(first); // live preview endpoint
                    entities.Add(activeChain);
                }
                else
                {
                    PointF next = ResolveLineEnd(world);
                    TraceEditor("LINE_POINT_RESOLVED", "raw=" + TracePoint(world) + "; resolved=" + TracePoint(next) + "; chainPoints=" + activeChain.Points.Count);
                    PointF first = activeChain.Points[0];
                    double closeDistance = DistanceMm(next, first);

                    // Close only when the cursor has actually reached the first node.
                    if (activeChain.Points.Count >= 3 && closeDistance <= 0.7)
                    {
                        activeChain.Points[activeChain.Points.Count - 1] = first;
                        FinishActiveChain();
                        SetTool("select");
                        return;
                    }

                    // Commit the preview endpoint and create a fresh live endpoint.
                    activeChain.Points[activeChain.Points.Count - 1] = next;
                    activeChain.Points.Add(next);
                }

                RefreshEditorGeometry();
                return;
            }

            // Blue vertex markers are directly editable. Node dragging takes
            // precedence over whole-entity dragging so connected segments rotate
            // around their other endpoints instead of tearing apart.
            if ((activeTool == "select" || activeTool == "move") &&
                TryHitEditableNode(screen, out draggedNodePosition))
            {
                PushUndoSnapshot();
                isDraggingNode = true;
                UpdateStatus("Перемещение узла: связи с соседними линиями сохраняются.");
                return;
            }

            int hit = canvas.HitTestPublic(screen);

            // Ctrl is the only modifier for additive/toggle selection. Shift is
            // deliberately ignored by the editor selection model.
            if (ctrl && hit >= 0)
            {
                if (selectedEntityIndices.Contains(hit)) selectedEntityIndices.Remove(hit);
                else selectedEntityIndices.Add(hit);
                selectedEntityIndex = selectedEntityIndices.Count > 0 ? FirstSelectedIndex() : -1;
                canvas.SelectedEntityIndices = selectedEntityIndices;
                canvas.SelectedEntityIndex = selectedEntityIndex;
                UpdateSelectionLabel();
                canvas.Invalidate();
                return;
            }

            if (hit >= 0 && (activeTool == "move" ||
                (activeTool == "select" && selectedEntityIndices.Contains(hit))))
            {
                if (!selectedEntityIndices.Contains(hit))
                {
                    ClearSelection();
                    selectedEntityIndices.Add(hit);
                    canvas.SelectedEntityIndices = selectedEntityIndices;
                    canvas.SelectedEntityIndex = hit;
                    UpdateSelectionLabel();
                }
                if (selectedEntityIndices.Count > 0)
                {
                    PushUndoSnapshot();
                    isDraggingSelection = true;
                    dragStartWorld = world;
                    lastDragWorld = world;
                }
            }
            else if (hit >= 0)
            {
                ClearSelection();
                selectedEntityIndices.Add(hit);
                selectedEntityIndex = hit;
                canvas.SelectedEntityIndices = selectedEntityIndices;
                canvas.SelectedEntityIndex = selectedEntityIndex;
                UpdateSelectionLabel();
                canvas.Invalidate();
            }
            else
            {
                if (!ctrl) ClearSelection();
                isMarqueeSelecting = true;
                marqueeStart = screen;
                marqueeCurrent = screen;
                canvas.SetMarquee(marqueeStart, marqueeCurrent, true);
            }
        }

        private void OnCanvasPointerMoved(Point screen)
        {
            PointF world = ScreenToWorldPoint(screen);
            if (activeTool != "select" || isDraggingNode || isDraggingSelection || isMarqueeSelecting)
            {
                bool shouldTrace = !lastTraceWorldPoint.HasValue || DistanceMm(lastTraceWorldPoint.Value, world) >= 0.5;
                if (shouldTrace)
                {
                    TraceEditor("POINTER_MOVE", "screen=(" + screen.X + "," + screen.Y + "); world=" + TracePoint(world) +
                        "; draggingNode=" + isDraggingNode + "; draggingSelection=" + isDraggingSelection +
                        "; marquee=" + isMarqueeSelecting);
                    lastTraceWorldPoint = world;
                }
            }
            if (activeTool == "circle" || activeTool == "ellipse" || activeTool == "spline")
            {
                UpdatePrimitivePreview(world);
                return;
            }
            if (activeTool == "line")
            {
                PointF preview = activeChain == null
                    ? ResolveLineStart(world)
                    : ResolveLineEnd(world);

                canvas.PreviewWorldPoint = preview;
                canvas.PreviewIsFirstPoint = activeChain == null;
                if (activeChain != null && activeChain.Points.Count >= 2)
                {
                    canvas.PreviewAnchorWorldPoint =
                        activeChain.Points[activeChain.Points.Count - 2];
                    activeChain.Points[activeChain.Points.Count - 1] = preview;
                    RefreshEditorGeometry();
                }
                else
                {
                    canvas.PreviewAnchorWorldPoint = null;
                    canvas.Invalidate();
                }
            }
            if (isDraggingNode)
            {
                PointF target = world;
                PointF snapped;
                if (snapEnabled && TryFindGeometrySnap(world, draggedNodePosition, out snapped))
                    target = snapped;
                MoveConnectedNode(draggedNodePosition, target);
                draggedNodePosition = target;
                RefreshEditorGeometry();
                return;
            }
            if (isDraggingSelection)
            {
                float dx = world.X - lastDragWorld.X, dy = world.Y - lastDragWorld.Y;
                // Move selected geometry and every coincident vertex in neighbouring
                // entities. This preserves shared topological nodes instead of tearing
                // connected contours apart when one segment is dragged.
                List<PointF> movedNodePositions = new List<PointF>();
                HashSet<int> validSelected = new HashSet<int>();
                foreach (int index in selectedEntityIndices)
                {
                    if (index < 0 || index >= entities.Count) continue;
                    validSelected.Add(index);
                    foreach (PointF p in entities[index].Points)
                        movedNodePositions.Add(p);
                }

                for (int entityIndex = 0; entityIndex < entities.Count; entityIndex++)
                {
                    Sketch2DEntity entity = entities[entityIndex];
                    if (entity == null || entity.Points == null) continue;
                    bool wholeEntitySelected = validSelected.Contains(entityIndex);
                    for (int j = 0; j < entity.Points.Count; j++)
                    {
                        PointF p = entity.Points[j];
                        bool sharedNode = wholeEntitySelected;
                        if (!sharedNode)
                        {
                            for (int k = 0; k < movedNodePositions.Count; k++)
                            {
                                float ndx = p.X - movedNodePositions[k].X;
                                float ndy = p.Y - movedNodePositions[k].Y;
                                if (ndx * ndx + ndy * ndy <= 1e-8f)
                                { sharedNode = true; break; }
                            }
                        }
                        if (sharedNode)
                            entity.Points[j] = new PointF(p.X + dx, p.Y + dy);
                    }
                }
                lastDragWorld = world;
                RefreshEditorGeometry();
            }
            if (isMarqueeSelecting)
            {
                marqueeCurrent = screen;
                canvas.SetMarquee(marqueeStart, marqueeCurrent, true);
            }
        }

        private void OnCanvasPointerReleased(Point screen)
        {
            PointF releaseWorld = ScreenToWorldPoint(screen);
            TraceEditor("POINTER_UP", "screen=(" + screen.X + "," + screen.Y + "); world=" + TracePoint(releaseWorld) + "; draggingNode=" + isDraggingNode + "; draggingSelection=" + isDraggingSelection + "; marquee=" + isMarqueeSelecting);
            if (isDraggingNode)
            {
                isDraggingNode = false;
                UpdateStatus("Перемещение узла завершено.");
                RefreshEditorGeometry();
            }
            if (isDraggingSelection) { isDraggingSelection = false; UpdateStatus("Перемещение завершено."); }
            if (isMarqueeSelecting)
            {
                Rectangle rect = Rectangle.FromLTRB(Math.Min(marqueeStart.X, screen.X), Math.Min(marqueeStart.Y, screen.Y),
                    Math.Max(marqueeStart.X, screen.X), Math.Max(marqueeStart.Y, screen.Y));
                // Left-to-right = window selection (entire entity must be inside).
                // Right-to-left = crossing selection (any part may touch/cross).
                bool windowSelection = screen.X >= marqueeStart.X;
                for (int i = 0; i < entities.Count; i++)
                {
                    bool matched = windowSelection
                        ? EntityFullyInsideScreenRect(entities[i], rect)
                        : EntityIntersectsScreenRect(entities[i], rect);
                    if (matched) selectedEntityIndices.Add(i);
                }
                isMarqueeSelecting = false;
                canvas.SetMarquee(Point.Empty, Point.Empty, false);
                selectedEntityIndex = selectedEntityIndices.Count > 0 ? FirstSelectedIndex() : -1;
                canvas.SelectedEntityIndices = selectedEntityIndices;
                canvas.SelectedEntityIndex = selectedEntityIndex;
                UpdateSelectionLabel();
                canvas.Invalidate();
            }
            TraceEditor("POINTER_UP_COMPLETE", TraceGeometryState());
        }

        private int FirstSelectedIndex()
        {
            int best = Int32.MaxValue;
            foreach (int index in selectedEntityIndices) if (index < best) best = index;
            return best == Int32.MaxValue ? -1 : best;
        }

        private List<Point> GetEntityScreenPoints(Sketch2DEntity entity)
        {
            List<Point> points = new List<Point>();
            if (entity == null || entity.Points == null) return points;
            for (int i = 0; i < entity.Points.Count; i++)
            {
                MyPatternMapper.Geometry.PmScreenPoint2 p = viewport.WorldToScreen(
                    new MyPatternMapper.Geometry.PmPoint2(entity.Points[i].X, entity.Points[i].Y),
                    canvas.ClientSize.Width, canvas.ClientSize.Height);
                points.Add(new Point((int)Math.Round(p.X), (int)Math.Round(p.Y)));
            }
            return points;
        }

        private bool EntityFullyInsideScreenRect(Sketch2DEntity entity, Rectangle rect)
        {
            List<Point> points = GetEntityScreenPoints(entity);
            if (points.Count == 0) return false;
            // A rectangle is convex, so if every defining point of a polyline is
            // inside, all straight segments between those points are inside too.
            for (int i = 0; i < points.Count; i++)
                if (!rect.Contains(points[i])) return false;
            return true;
        }

        private bool EntityIntersectsScreenRect(Sketch2DEntity entity, Rectangle rect)
        {
            List<Point> points = GetEntityScreenPoints(entity);
            if (points.Count == 0) return false;
            for (int i = 0; i < points.Count; i++)
                if (rect.Contains(points[i])) return true;

            // Also detect segments that pass through the crossing window while
            // both endpoints remain outside it.
            if (points.Count >= 2)
            {
                Point tl = new Point(rect.Left, rect.Top);
                Point tr = new Point(rect.Right, rect.Top);
                Point br = new Point(rect.Right, rect.Bottom);
                Point bl = new Point(rect.Left, rect.Bottom);
                for (int i = 0; i < points.Count - 1; i++)
                {
                    Point a = points[i], b = points[i + 1];
                    if (SegmentsIntersect2D(a, b, tl, tr) ||
                        SegmentsIntersect2D(a, b, tr, br) ||
                        SegmentsIntersect2D(a, b, br, bl) ||
                        SegmentsIntersect2D(a, b, bl, tl)) return true;
                }
                if (String.Equals(entity.Kind, "chain", StringComparison.OrdinalIgnoreCase) && points.Count > 2)
                {
                    if (SegmentsIntersect2D(points[points.Count - 1], points[0], tl, tr) ||
                        SegmentsIntersect2D(points[points.Count - 1], points[0], tr, br) ||
                        SegmentsIntersect2D(points[points.Count - 1], points[0], br, bl) ||
                        SegmentsIntersect2D(points[points.Count - 1], points[0], bl, tl)) return true;
                }
            }
            return false;
        }

        private static bool SegmentsIntersect2D(Point a, Point b, Point c, Point d)
        {
            long o1 = Orientation2D(a, b, c);
            long o2 = Orientation2D(a, b, d);
            long o3 = Orientation2D(c, d, a);
            long o4 = Orientation2D(c, d, b);
            if (o1 == 0 && PointOnSegment2D(a, b, c)) return true;
            if (o2 == 0 && PointOnSegment2D(a, b, d)) return true;
            if (o3 == 0 && PointOnSegment2D(c, d, a)) return true;
            if (o4 == 0 && PointOnSegment2D(c, d, b)) return true;
            return (o1 > 0) != (o2 > 0) && (o3 > 0) != (o4 > 0);
        }

        private static long Orientation2D(Point a, Point b, Point c)
        {
            return (long)(b.X - a.X) * (c.Y - a.Y) - (long)(b.Y - a.Y) * (c.X - a.X);
        }

        private static bool PointOnSegment2D(Point a, Point b, Point p)
        {
            return p.X >= Math.Min(a.X, b.X) && p.X <= Math.Max(a.X, b.X) &&
                p.Y >= Math.Min(a.Y, b.Y) && p.Y <= Math.Max(a.Y, b.Y);
        }

        private void CancelPreviewSegmentAndFinish()
        {
            if (activeChain == null) return;

            // The final point is the live cursor preview. Remove it rather than
            // accepting it as committed geometry.
            if (activeChain.Points.Count >= 2)
                activeChain.Points.RemoveAt(activeChain.Points.Count - 1);

            if (activeChain.Points.Count >= 2)
                FinishActiveChain();
            else
                CancelActiveChain();

            UpdateStatus("Текущий незавершённый отрезок отменён; инструмент «Выбор» активен.");
        }

        private void FinishActiveChain()
        {
            if (activeChain != null)
            {
                Sketch2DEntity chain = activeChain;
                if (chain.Points.Count >= 2)
                {
                    PointF a = chain.Points[chain.Points.Count - 2];
                    PointF b = chain.Points[chain.Points.Count - 1];
                    if (Math.Abs(a.X - b.X) < 0.0001 && Math.Abs(a.Y - b.Y) < 0.0001)
                        chain.Points.RemoveAt(chain.Points.Count - 1);
                }
                int insertAt = entities.IndexOf(chain);
                if (insertAt >= 0) entities.RemoveAt(insertAt);
                if (chain.Points.Count >= 2)
                {
                    for (int i = 0; i + 1 < chain.Points.Count; i++)
                    {
                        Sketch2DEntity segment = new Sketch2DEntity();
                        segment.Kind = "line"; segment.Construction = chain.Construction;
                        segment.Points.Add(chain.Points[i]); segment.Points.Add(chain.Points[i + 1]);
                        entities.Insert(Math.Max(0, insertAt + i), segment);
                    }
                }
                activeChain = null;
                selectedEntityIndices.Clear();
                selectedEntityIndex = -1;
                canvas.SelectedEntityIndices = selectedEntityIndices;
                canvas.SelectedEntityIndex = -1;
                canvas.PreviewWorldPoint = null;
                canvas.PreviewAnchorWorldPoint = null;
                canvas.PreviewIsFirstPoint = false;
                RefreshEditorGeometry();
                UpdateStatus("Построение линии завершено. Объект не выделен.");
            }
        }

        private void CancelActiveChain()
        {
            if (activeChain != null) entities.Remove(activeChain);
            activeChain = null;
            RefreshEditorGeometry();
            UpdateStatus("Построение текущей линии отменено.");
        }

        private void SetInitialView()
        {
            // Show approximately 15 mm across the canvas at startup. The origin is
            // centered; zoom remains continuous and is controlled by the mouse wheel.
            viewport.Reset();
            double width = Math.Max(1, canvas.ClientSize.Width);
            viewport.SetScale(width / 15.0);
            initialPixelsPerMillimetre = viewport.PixelsPerMillimetre;
            canvas.Invalidate();
        }

        private void FitGeometry()
        {
            if (renderItems.Count == 0)
            {
                viewport.Reset();
                canvas.Invalidate();
                return;
            }

            double minX = Double.PositiveInfinity, minY = Double.PositiveInfinity;
            double maxX = Double.NegativeInfinity, maxY = Double.NegativeInfinity;
            for (int i = 0; i < renderItems.Count; i++)
            {
                MyPatternMapper.Geometry.IPmCurve2 curve = renderItems[i].Curve;
                for (int sample = 0; sample <= 64; sample++)
                {
                    MyPatternMapper.Geometry.PmPoint2 point = curve.PointAt(sample / 64.0);
                    minX = Math.Min(minX, point.X); minY = Math.Min(minY, point.Y);
                    maxX = Math.Max(maxX, point.X); maxY = Math.Max(maxY, point.Y);
                }
            }

            if (Double.IsInfinity(minX) || Double.IsInfinity(minY))
            {
                viewport.Reset();
            }
            else
            {
                double padding = Math.Max(2.0, Math.Max(maxX - minX, maxY - minY) * 0.08);
                viewport.FitBounds(new MyPatternMapper.Geometry.PmWorldBounds2(
                    minX - padding, minY - padding, maxX + padding, maxY + padding),
                    Math.Max(1, canvas.ClientSize.Width), Math.Max(1, canvas.ClientSize.Height), 30.0f);
            }
            canvas.Invalidate();
        }

        private void OnCanvasCursorPositionChanged(PointF screenPoint)
        {
            MyPatternMapper.Geometry.PmPoint2 world = viewport.ScreenToWorld(
                screenPoint.X, screenPoint.Y, canvas.ClientSize.Width, canvas.ClientSize.Height);
            statusLabel.Text = "X: " + world.X.ToString("0.###", CultureInfo.InvariantCulture) +
                " мм    Y: " + world.Y.ToString("0.###", CultureInfo.InvariantCulture) +
                " мм    Масштаб: " + viewport.PixelsPerMillimetre.ToString("0.###", CultureInfo.InvariantCulture) +
                " px/мм";
        }

        private void OnCanvasEntitySelected(int entityIndex)
        {
            selectedEntityIndex = entityIndex;
            if (entityIndex < 0) selectedEntityIndices.Clear();
            else { selectedEntityIndices.Clear(); selectedEntityIndices.Add(entityIndex); }
            canvas.SelectedEntityIndices = selectedEntityIndices;
            canvas.SelectedEntityIndex = entityIndex;
            UpdateSelectionLabel();
            canvas.Invalidate();
            if (entityIndex >= 0)
                UpdateStatus("Выбран объект №" + (entityIndex + 1).ToString(CultureInfo.InvariantCulture) + ".");
            else
                UpdateStatus("Объект не выбран.");
        }

        private void UpdateSelectionLabel()
        {
            selectionLabel.Text = selectedEntityIndices.Count > 1
                ? "Выбрано: " + selectedEntityIndices.Count.ToString(CultureInfo.InvariantCulture) + " объектов"
                : selectedEntityIndex >= 0
                    ? "Выбрано: объект " + (selectedEntityIndex + 1).ToString(CultureInfo.InvariantCulture)
                    : "Выбрано: нет";
        }

        private void UpdateStatus(string message)
        {
            statusLabel.Text = message;
            TraceEditor("STATUS", message);
        }

        private sealed class SketchCanvasControl : Control
        {
            private readonly MyPatternMapper.Geometry.PmSketchRenderer2 renderer;
            private bool isPanning;
            private Point lastMousePosition;

            public IList<MyPatternMapper.Geometry.IPmCurve2> Curves { get; set; }
            public IList<Tuple<PointF, PointF>> ConstructionSegments { get; set; }
            public IList<TextAnnotation> Annotations { get; set; }
            public PointF? PreviewWorldPoint { get; set; }
            public PointF? PreviewAnchorWorldPoint { get; set; }
            public IList<PointF> PreviewPolylineWorldPoints { get; set; }
            public bool PreviewIsFirstPoint { get; set; }
            public IList<PointF> NodeWorldPoints { get; set; }
            public int SelectedEntityIndex { get; set; }
            public ISet<int> SelectedEntityIndices { get; set; }
            public Func<int, int> EntityIndexResolver { get; set; }
            private bool hasMarquee;
            private Point marqueeA, marqueeB;

            public event Action<PointF> CursorPositionChanged;
            public event Action<int> EntitySelected;
            public event Action<Point, bool, bool> PointerPressed; // point, Ctrl, double-click
            public event Action<Point> PointerMoved;
            public event Action<Point> PointerReleased;
            public event Action ViewChanged;

            public void SetMarquee(Point a, Point b, bool visible)
            {
                marqueeA = a; marqueeB = b; hasMarquee = visible; Invalidate();
            }

            public int HitTestPublic(Point point) { return HitTest(point); }

            public SketchCanvasControl(MyPatternMapper.Geometry.PmSketchRenderer2 renderer)
            {
                this.renderer = renderer;
                DoubleBuffered = true;
                BackColor = Color.FromArgb(30, 32, 36);
                SetStyle(ControlStyles.AllPaintingInWmPaint |
                    ControlStyles.UserPaint | ControlStyles.OptimizedDoubleBuffer |
                    ControlStyles.ResizeRedraw, true);
            }

            protected override void OnPaint(PaintEventArgs e)
            {
                base.OnPaint(e);
                if (Curves != null)
                    renderer.Render(e.Graphics, Curves, ClientRectangle);

                // Construction geometry is intentionally excluded from the solid
                // renderer pass and drawn here using a clearly dashed style.
                if (ConstructionSegments != null && ConstructionSegments.Count > 0)
                {
                    using (Pen constructionPen = new Pen(Color.FromArgb(220, 190, 195, 205), 1.4f))
                    {
                        constructionPen.DashStyle = DashStyle.Dash;
                        foreach (Tuple<PointF, PointF> segment in ConstructionSegments)
                        {
                            MyPatternMapper.Geometry.PmScreenPoint2 ca = renderer.Viewport.WorldToScreen(
                                new MyPatternMapper.Geometry.PmPoint2(segment.Item1.X, segment.Item1.Y),
                                ClientSize.Width, ClientSize.Height);
                            MyPatternMapper.Geometry.PmScreenPoint2 cb = renderer.Viewport.WorldToScreen(
                                new MyPatternMapper.Geometry.PmPoint2(segment.Item2.X, segment.Item2.Y),
                                ClientSize.Width, ClientSize.Height);
                            e.Graphics.DrawLine(constructionPen, (float)ca.X, (float)ca.Y, (float)cb.X, (float)cb.Y);
                        }
                    }
                }

                DrawSelection(e.Graphics);
                DrawNodeMarkers(e.Graphics);
                DrawAnnotations(e.Graphics);
                if (PreviewPolylineWorldPoints != null && PreviewPolylineWorldPoints.Count >= 2)
                {
                    List<PointF> previewScreen = new List<PointF>();
                    foreach (PointF wp in PreviewPolylineWorldPoints)
                    {
                        MyPatternMapper.Geometry.PmScreenPoint2 sp = renderer.Viewport.WorldToScreen(
                            new MyPatternMapper.Geometry.PmPoint2(wp.X, wp.Y), ClientSize.Width, ClientSize.Height);
                        previewScreen.Add(new PointF((float)sp.X, (float)sp.Y));
                    }
                    using (Pen primitivePen = new Pen(Color.FromArgb(90, 195, 255), 1.7f))
                    { primitivePen.DashStyle = DashStyle.Dash; primitivePen.LineJoin = LineJoin.Round; e.Graphics.DrawLines(primitivePen, previewScreen.ToArray()); }
                }
                if (PreviewWorldPoint.HasValue)
                {
                    MyPatternMapper.Geometry.PmScreenPoint2 b = renderer.Viewport.WorldToScreen(
                        new MyPatternMapper.Geometry.PmPoint2(PreviewWorldPoint.Value.X, PreviewWorldPoint.Value.Y),
                        ClientSize.Width, ClientSize.Height);
                    if (PreviewAnchorWorldPoint.HasValue)
                    {
                        MyPatternMapper.Geometry.PmScreenPoint2 a = renderer.Viewport.WorldToScreen(
                            new MyPatternMapper.Geometry.PmPoint2(PreviewAnchorWorldPoint.Value.X, PreviewAnchorWorldPoint.Value.Y),
                            ClientSize.Width, ClientSize.Height);
                        using (Pen previewPen = new Pen(Color.FromArgb(80, 190, 255), 1.6f))
                        { previewPen.DashStyle = DashStyle.Dash; e.Graphics.DrawLine(previewPen, (float)a.X, (float)a.Y, (float)b.X, (float)b.Y); }
                    }
                    using (Pen markerPen = new Pen(Color.FromArgb(80, 190, 255), 1.5f))
                    using (Pen ghostRingPen = new Pen(Color.FromArgb(220, 80, 190, 255), 1.2f))
                    using (Brush marker = new SolidBrush(Color.FromArgb(80, 190, 255)))
                    {
                        if (PreviewIsFirstPoint)
                        {
                            // First-point ghost: a clear hollow target with a
                            // crosshair, showing the exact point that a click commits.
                            ghostRingPen.DashStyle = DashStyle.Dash;
                            e.Graphics.DrawEllipse(ghostRingPen, (float)b.X - 7, (float)b.Y - 7, 14, 14);
                            e.Graphics.DrawLine(markerPen, (float)b.X - 10, (float)b.Y,
                                (float)b.X + 10, (float)b.Y);
                            e.Graphics.DrawLine(markerPen, (float)b.X, (float)b.Y - 10,
                                (float)b.X, (float)b.Y + 10);
                        }
                        else
                        {
                            e.Graphics.DrawEllipse(markerPen, (float)b.X - 5, (float)b.Y - 5, 10, 10);
                        }
                        e.Graphics.FillEllipse(marker, (float)b.X - 2, (float)b.Y - 2, 4, 4);
                    }
                }
                if (hasMarquee)
                {
                    Rectangle r = Rectangle.FromLTRB(Math.Min(marqueeA.X, marqueeB.X), Math.Min(marqueeA.Y, marqueeB.Y),
                        Math.Max(marqueeA.X, marqueeB.X), Math.Max(marqueeA.Y, marqueeB.Y));
                    using (Pen p = new Pen(Color.FromArgb(120, 110, 190, 255), 1.0f))
                    using (Brush b = new SolidBrush(Color.FromArgb(35, 90, 160, 240)))
                    { e.Graphics.FillRectangle(b, r); e.Graphics.DrawRectangle(p, r); }
                }
            }

            private void DrawNodeMarkers(Graphics graphics)
            {
                if (NodeWorldPoints == null || NodeWorldPoints.Count == 0) return;

                // Small blue markers make editable vertices visible without
                // obscuring the geometry or the cursor preview.
                using (Brush fill = new SolidBrush(Color.FromArgb(235, 45, 145, 255)))
                using (Pen outline = new Pen(Color.FromArgb(245, 12, 45, 85), 1.0f))
                {
                    foreach (PointF world in NodeWorldPoints)
                    {
                        MyPatternMapper.Geometry.PmScreenPoint2 screen = renderer.Viewport.WorldToScreen(
                            new MyPatternMapper.Geometry.PmPoint2(world.X, world.Y),
                            ClientSize.Width, ClientSize.Height);

                        const float radius = 3.2f;
                        RectangleF marker = new RectangleF(
                            (float)screen.X - radius, (float)screen.Y - radius,
                            radius * 2.0f, radius * 2.0f);
                        graphics.FillEllipse(fill, marker);
                        graphics.DrawEllipse(outline, marker);
                    }
                }
            }

            private void DrawSelection(Graphics graphics)
            {
                if (Curves == null || EntityIndexResolver == null) return;

                using (Pen halo = new Pen(Color.FromArgb(110, 75, 170, 255), 7.0f))
                using (Pen selectedPen = new Pen(Color.FromArgb(80, 175, 255), 2.4f))
                {
                    halo.LineJoin = LineJoin.Round;
                    selectedPen.LineJoin = LineJoin.Round;

                    for (int curveIndex = 0; curveIndex < Curves.Count; curveIndex++)
                    {
                        int mappedIndex = EntityIndexResolver(curveIndex);
                        bool isSelected = mappedIndex == SelectedEntityIndex ||
                            (SelectedEntityIndices != null && SelectedEntityIndices.Contains(mappedIndex));
                        if (!isSelected) continue;
                        MyPatternMapper.Geometry.IPmCurve2 selected = Curves[curveIndex];
                        if (selected == null) continue;

                        List<PointF> points = new List<PointF>();
                        const int samples = 256;
                        for (int i = 0; i <= samples; i++)
                        {
                            MyPatternMapper.Geometry.PmScreenPoint2 p = renderer.Viewport.WorldToScreen(
                                selected.PointAt(i / (double)samples), ClientSize.Width, ClientSize.Height);
                            points.Add(new PointF(p.X, p.Y));
                        }

                        if (points.Count >= 2)
                        {
                            graphics.DrawLines(halo, points.ToArray());
                            graphics.DrawLines(selectedPen, points.ToArray());
                        }
                    }
                }
            }

            private void DrawAnnotations(Graphics graphics)
            {
                if (Annotations == null || Annotations.Count == 0) return;
                using (Brush brush = new SolidBrush(Color.FromArgb(235, 235, 235)))
                using (Font font = new Font("Segoe UI", 10.0f, FontStyle.Regular))
                {
                    for (int i = 0; i < Annotations.Count; i++)
                    {
                        MyPatternMapper.Geometry.PmScreenPoint2 p = renderer.Viewport.WorldToScreen(
                            Annotations[i].Position, ClientSize.Width, ClientSize.Height);
                        graphics.DrawString(Annotations[i].Text, font, brush, p.X, p.Y);
                    }
                }
            }

            protected override void OnMouseWheel(MouseEventArgs e)
            {
                base.OnMouseWheel(e);
                double factor = e.Delta > 0 ? 1.15 : 1.0 / 1.15;
                renderer.Viewport.ZoomAt(e.X, e.Y, ClientSize.Width, ClientSize.Height, factor);
                Invalidate();
                if (ViewChanged != null) ViewChanged();
            }

            protected override void OnMouseDown(MouseEventArgs e)
            {
                base.OnMouseDown(e);
                Focus();
                if (e.Button == MouseButtons.Middle)
                {
                    isPanning = true;
                    lastMousePosition = e.Location;
                    Cursor = Cursors.Hand;
                    Capture = true;
                }
                else if (e.Button == MouseButtons.Left)
                {
                    if (PointerPressed != null)
                        PointerPressed(e.Location, (ModifierKeys & Keys.Control) == Keys.Control, e.Clicks > 1);
                    else
                    {
                        int selected = HitTest(e.Location);
                        if (EntitySelected != null) EntitySelected(selected);
                    }
                }
                else if (e.Button == MouseButtons.Right)
                {
                    if (EntitySelected != null) EntitySelected(-1);
                }
            }

            protected override void OnMouseMove(MouseEventArgs e)
            {
                base.OnMouseMove(e);
                if (isPanning)
                {
                    int dx = e.X - lastMousePosition.X;
                    int dy = e.Y - lastMousePosition.Y;
                    renderer.Viewport.PanByPixels(dx, dy);
                    lastMousePosition = e.Location;
                    Invalidate();
                }

                if (PointerMoved != null) PointerMoved(e.Location);
                if (CursorPositionChanged != null)
                    CursorPositionChanged(new PointF(e.X, e.Y));
            }

            protected override void OnMouseUp(MouseEventArgs e)
            {
                base.OnMouseUp(e);
                if (e.Button == MouseButtons.Left && PointerReleased != null) PointerReleased(e.Location);
                if (e.Button == MouseButtons.Middle && isPanning)
                {
                    isPanning = false;
                    Capture = false;
                    Cursor = Cursors.Default;
                }
            }

            protected override void OnMouseCaptureChanged(EventArgs e)
            {
                base.OnMouseCaptureChanged(e);
                if (!Capture)
                {
                    isPanning = false;
                    Cursor = Cursors.Default;
                }
            }

            private int HitTest(Point screenPoint)
            {
                if (Curves == null) return -1;
                const double hitTolerancePixels = 8.0;
                double bestDistance = hitTolerancePixels;
                int bestEntity = -1;

                // Sampled distances are used only for pointer hit-testing. The stored
                // curve definitions remain analytic and are never replaced by samples.
                for (int curveIndex = 0; curveIndex < Curves.Count; curveIndex++)
                {
                    MyPatternMapper.Geometry.IPmCurve2 curve = Curves[curveIndex];
                    int entityIndex = -1;
                    // Entity identity is resolved by the parent-provided curve ordering.
                    // Multiple segments belonging to one entity are all selectable.
                    if (curve == null) continue;

                    MyPatternMapper.Geometry.PmScreenPoint2 previous =
                        renderer.Viewport.WorldToScreen(curve.PointAt(0.0), ClientSize.Width, ClientSize.Height);
                    const int samples = 96;
                    for (int i = 1; i <= samples; i++)
                    {
                        MyPatternMapper.Geometry.PmScreenPoint2 current =
                            renderer.Viewport.WorldToScreen(curve.PointAt(i / (double)samples), ClientSize.Width, ClientSize.Height);
                        double distance = DistanceToSegment(screenPoint.X, screenPoint.Y,
                            previous.X, previous.Y, current.X, current.Y);
                        if (distance < bestDistance)
                        {
                            bestDistance = distance;
                            entityIndex = curveIndex;
                        }
                        previous = current;
                    }
                    if (entityIndex >= 0)
                    {
                        // The form's render-item list may contain multiple curves per entity.
                        // It supplies a stable entity index through the parallel mapping callback.
                        int mapped = EntityIndexResolver == null ? entityIndex : EntityIndexResolver(curveIndex);
                        if (mapped >= 0) bestEntity = mapped;
                    }
                }
                return bestEntity;
            }

            private static double DistanceToSegment(double px, double py,
                double ax, double ay, double bx, double by)
            {
                double dx = bx - ax, dy = by - ay;
                double lengthSquared = dx * dx + dy * dy;
                if (lengthSquared <= 1e-12)
                {
                    double ex = px - ax, ey = py - ay;
                    return Math.Sqrt(ex * ex + ey * ey);
                }
                double t = ((px - ax) * dx + (py - ay) * dy) / lengthSquared;
                if (t < 0.0) t = 0.0;
                if (t > 1.0) t = 1.0;
                double qx = ax + t * dx, qy = ay + t * dy;
                double rx = px - qx, ry = py - qy;
                return Math.Sqrt(rx * rx + ry * ry);
            }
        }
    }

    // ---------------------------------------------------------------------
    // Iteration 38: analytic 2D geometry kernel foundation.
    // This model stores curves by mathematical parameters, never by sampled
    // points. Legacy Sketch2DEntity data is converted through an adapter.
    // ---------------------------------------------------------------------
    internal struct AnalyticPoint2D
    {
        public readonly double X;
        public readonly double Y;
        public AnalyticPoint2D(double x, double y) { X = x; Y = y; }
        public double DistanceTo(AnalyticPoint2D other)
        {
            double dx = X - other.X, dy = Y - other.Y;
            return Math.Sqrt(dx * dx + dy * dy);
        }
    }

    // ---------------------------------------------------------------------
    // Iteration 47: unified analytic geometry data model.
    // Coordinates are exact doubles in SOLIDWORKS model metres. Curves are
    // represented by mathematical parameters/control data, never polylines.
    // ---------------------------------------------------------------------
    internal struct AnalyticVector3
    {
        public readonly double X, Y, Z;
        public AnalyticVector3(double x, double y, double z) { X = x; Y = y; Z = z; }
        public double Length { get { return Math.Sqrt(X * X + Y * Y + Z * Z); } }
        public bool IsFinite { get { return AnalyticFinite.IsFinite(X) && AnalyticFinite.IsFinite(Y) && AnalyticFinite.IsFinite(Z); } }
        public string ToLogString() { return "(" + X.ToString("R", CultureInfo.InvariantCulture) + "," + Y.ToString("R", CultureInfo.InvariantCulture) + "," + Z.ToString("R", CultureInfo.InvariantCulture) + ")"; }
        public static AnalyticVector3 operator -(AnalyticVector3 a, AnalyticVector3 b) { return new AnalyticVector3(a.X - b.X, a.Y - b.Y, a.Z - b.Z); }
        public static AnalyticVector3 operator +(AnalyticVector3 a, AnalyticVector3 b) { return new AnalyticVector3(a.X + b.X, a.Y + b.Y, a.Z + b.Z); }
        public static AnalyticVector3 operator *(AnalyticVector3 a, double k) { return new AnalyticVector3(a.X * k, a.Y * k, a.Z * k); }
        public static double Distance(AnalyticVector3 a, AnalyticVector3 b) { return (a - b).Length; }
        public static double CrossLength(AnalyticVector3 a, AnalyticVector3 b)
        { double x = a.Y * b.Z - a.Z * b.Y, y = a.Z * b.X - a.X * b.Z, z = a.X * b.Y - a.Y * b.X; return Math.Sqrt(x * x + y * y + z * z); }
    }

    internal static class AnalyticFinite
    {
        public static bool IsFinite(double x) { return !double.IsNaN(x) && !double.IsInfinity(x); }
    }

    internal sealed class UnifiedAnalyticNode
    {
        public int Id;
        public AnalyticVector3 Point;
        public readonly List<int> IncidentEntityOrdinals = new List<int>();
    }

    internal sealed class UnifiedNurbsData
    {
        public int Dimension, Order, Degree, ControlPointCount, Periodicity;
        public double[] Knots;
        public AnalyticVector3[] ControlPoints;
        public double[] Weights;
        public string ToLogString()
        {
            return "dim=" + Dimension + ";order=" + Order + ";degree=" + Degree + ";cp=" + ControlPointCount +
                ";periodicity=" + Periodicity + ";knots=" + (Knots == null ? 0 : Knots.Length) +
                ";weights=" + (Weights == null ? 0 : Weights.Length);
        }
    }

    internal sealed class UnifiedAnalyticEntity
    {
        public int Ordinal;
        public string NativeId;
        public string Kind;
        public bool IsClosed;
        public UnifiedAnalyticNode StartNode, EndNode;
        public AnalyticVector3 StartPoint, EndPoint, Center, AxisU, AxisV;
        public double Radius = double.NaN, StartParameter = double.NaN, Sweep = double.NaN;
        public UnifiedNurbsData Nurbs;
        public object NativeCurve;
    }

    internal sealed class UnifiedAnalyticContour
    {
        public int Ordinal;
        public bool IsClosed, TopologyValid;
        public string ValidationNote = "notValidated";
        public readonly List<int> EntityOrdinals = new List<int>();
    }

    internal sealed class UnifiedAnalyticRelation
    {
        public int Type;
        public string TypeName;
        public int UnresolvedEntityCount;
        public readonly List<int> EntityOrdinals = new List<int>();
        public readonly List<AnalyticVector3> Points = new List<AnalyticVector3>();
        // A relation point may coincide with a topological endpoint node. Zero means
        // that the relation point is not an endpoint node (for example, an arc centre).
        // This is a reference only; it never creates or implies a constraint.
        public readonly List<int> PointNodeIds = new List<int>();
    }

    internal sealed class UnifiedAnalyticSketchModel
    {
        public readonly List<UnifiedAnalyticEntity> Entities = new List<UnifiedAnalyticEntity>();
        public readonly List<UnifiedAnalyticContour> Contours = new List<UnifiedAnalyticContour>();
        public readonly List<UnifiedAnalyticNode> Nodes = new List<UnifiedAnalyticNode>();
        public readonly List<UnifiedAnalyticRelation> Relations = new List<UnifiedAnalyticRelation>();
        public readonly List<string> ValidationErrors = new List<string>();
        public readonly List<string> ValidationWarnings = new List<string>();
    }

    internal static class UnifiedAnalyticSketchAdapter
    {
        private static AnalyticVector3 V(NativeSketchPointRecord p)
        { return p == null ? new AnalyticVector3(double.NaN, double.NaN, double.NaN) : new AnalyticVector3(p.X, p.Y, p.Z); }

        public static UnifiedAnalyticSketchModel Build(NativeSketchImportSnapshot source, double nodeToleranceMeters)
        {
            UnifiedAnalyticSketchModel model = new UnifiedAnalyticSketchModel();
            if (source == null) return model;
            Dictionary<int, UnifiedAnalyticEntity> byOrdinal = new Dictionary<int, UnifiedAnalyticEntity>();
            foreach (NativeSketchEntityRecord r in source.Entities)
            {
                UnifiedAnalyticEntity e = new UnifiedAnalyticEntity();
                e.Ordinal = r.Ordinal; e.NativeId = r.NativeId; e.NativeCurve = r.NativeCurve;
                e.StartPoint = V(r.Start); e.EndPoint = V(r.End); e.Center = V(r.Center);
                e.AxisU = r.MajorPoint == null || r.Center == null ? new AnalyticVector3(double.NaN, double.NaN, double.NaN) : V(r.MajorPoint) - V(r.Center);
                e.AxisV = r.MinorPoint == null || r.Center == null ? new AnalyticVector3(double.NaN, double.NaN, double.NaN) : V(r.MinorPoint) - V(r.Center);
                e.Radius = r.Radius;
                if (r.SwType == 0) e.Kind = "Line";
                else if (r.SwType == 1) e.Kind = r.IsFullCircle ? "Circle" : "CircularArc";
                else if (r.SwType == 2) e.Kind = r.IsFullEllipse ? "Ellipse" : "EllipticalArc";
                else if (r.SwType == 3) e.Kind = "Nurbs";
                else e.Kind = "NativeCurve";
                e.IsClosed = r.IsFullCircle || r.IsFullEllipse;
                if (r.SwType == 2 && !r.IsFullEllipse)
                { e.StartParameter = r.EllipseStartParameter; e.Sweep = r.EllipseSweep; }
                if (r.SwType == 1 && !r.IsFullCircle && r.Center != null && r.Start != null && r.End != null)
                {
                    double a0 = Math.Atan2(r.Start.Y - r.Center.Y, r.Start.X - r.Center.X);
                    double a1 = Math.Atan2(r.End.Y - r.Center.Y, r.End.X - r.Center.X);
                    double d = a1 - a0; int dir = 1; int.TryParse(r.RotationDirection, NumberStyles.Integer, CultureInfo.InvariantCulture, out dir);
                    if (dir >= 0) { while (d < 0) d += 2 * Math.PI; } else { while (d > 0) d -= 2 * Math.PI; }
                    e.StartParameter = a0; e.Sweep = d;
                }
                if (r.SwType == 3 && r.SplineKnots != null && r.SplineControlPoints != null)
                {
                    e.Nurbs = BuildNurbs(r);
                    if (e.Nurbs != null && e.Nurbs.Periodicity == 1)
                        e.IsClosed = true;
                    else if (e.Nurbs != null)
                    {
                        AnalyticVector3 splineStart, splineEnd;
                        if (TryEvaluateNurbsEndpoint(e.Nurbs, false, out splineStart) &&
                            TryEvaluateNurbsEndpoint(e.Nurbs, true, out splineEnd))
                        {
                            e.StartPoint = splineStart;
                            e.EndPoint = splineEnd;
                        }
                    }
                }
                model.Entities.Add(e); byOrdinal[e.Ordinal] = e;
            }

            // Canonical endpoint nodes: nearby endpoints share one topology node.
            // This changes only the topological reference, not the source curve data.
            foreach (UnifiedAnalyticEntity e in model.Entities)
            {
                if (e.Kind == "Circle" || e.Kind == "Ellipse" || (e.Kind == "Nurbs" && e.IsClosed)) continue;
                if (e.StartPoint.IsFinite) e.StartNode = FindOrCreateNode(model, e.StartPoint, nodeToleranceMeters);
                if (e.EndPoint.IsFinite) e.EndNode = FindOrCreateNode(model, e.EndPoint, nodeToleranceMeters);
                if (e.StartNode != null && !e.StartNode.IncidentEntityOrdinals.Contains(e.Ordinal)) e.StartNode.IncidentEntityOrdinals.Add(e.Ordinal);
                if (e.EndNode != null && !e.EndNode.IncidentEntityOrdinals.Contains(e.Ordinal)) e.EndNode.IncidentEntityOrdinals.Add(e.Ordinal);
            }

            foreach (NativeSketchRelationRecord sourceRelation in source.Relations)
            {
                UnifiedAnalyticRelation relation = new UnifiedAnalyticRelation();
                relation.Type = sourceRelation.Type;
                relation.TypeName = sourceRelation.Name;
                relation.UnresolvedEntityCount = sourceRelation.UnresolvedEntityCount;
                relation.EntityOrdinals.AddRange(sourceRelation.EntityOrdinals);
                foreach (NativeSketchPointRecord point in sourceRelation.Points)
                {
                    AnalyticVector3 relationPoint = V(point);
                    relation.Points.Add(relationPoint);
                    relation.PointNodeIds.Add(FindMatchingNodeId(model, relationPoint, nodeToleranceMeters));
                }
                model.Relations.Add(relation);
            }

            foreach (NativeSketchContourRecord c in source.Contours)
            {
                UnifiedAnalyticContour target = new UnifiedAnalyticContour();
                target.Ordinal = c.Ordinal; target.IsClosed = c.IsClosed; target.EntityOrdinals.AddRange(c.EntityOrdinals);
                bool valid = c.EntityOrdinals.Count > 0; string note = "orderedNativeContour";
                if (c.IsClosed)
                {
                    if (c.EntityOrdinals.Count == 1)
                    {
                        UnifiedAnalyticEntity only;
                        valid = byOrdinal.TryGetValue(c.EntityOrdinals[0], out only) && only.IsClosed;
                        note = valid ? "singleClosedAnalyticCurve" : "singleEntityNotClosed";
                    }
                    else
                    {
                        for (int i = 0; i < c.EntityOrdinals.Count; i++)
                        {
                            UnifiedAnalyticEntity a;
                            UnifiedAnalyticEntity b;
                            if (!byOrdinal.TryGetValue(c.EntityOrdinals[i], out a) || !byOrdinal.TryGetValue(c.EntityOrdinals[(i + 1) % c.EntityOrdinals.Count], out b)) { valid = false; note = "missingEntity"; break; }
                            bool connected = (a.StartNode != null && (object.ReferenceEquals(a.StartNode, b.StartNode) || object.ReferenceEquals(a.StartNode, b.EndNode))) ||
                                (a.EndNode != null && (object.ReferenceEquals(a.EndNode, b.StartNode) || object.ReferenceEquals(a.EndNode, b.EndNode)));
                            if (!connected) { valid = false; note = "endpointNodeMismatch;nativeClosed=true"; break; }
                        }
                    }
                }
                else
                {
                    note = "openNativeContour";
                    // Native open contours can contain multiple joined segments.
                    // Validate only internal joins; the first and last endpoints are
                    // expected to remain free. No Coincident relation is synthesized.
                    if (c.EntityOrdinals.Count > 1)
                    {
                        for (int i = 0; i < c.EntityOrdinals.Count - 1; i++)
                        {
                            UnifiedAnalyticEntity a, b;
                            if (!byOrdinal.TryGetValue(c.EntityOrdinals[i], out a) ||
                                !byOrdinal.TryGetValue(c.EntityOrdinals[i + 1], out b))
                            { valid = false; note = "missingEntityInOpenChain"; break; }
                            if (!ShareEndpointNode(a, b))
                            { valid = false; note = "internalEndpointNodeMismatch;nativeOpen=true"; break; }
                        }
                        if (valid) note = "orderedOpenNativeChain";
                    }
                }
                target.TopologyValid = valid; target.ValidationNote = note; model.Contours.Add(target);
            }
            return model;
        }

        private static UnifiedNurbsData BuildNurbs(NativeSketchEntityRecord r)
        {
            UnifiedNurbsData n = new UnifiedNurbsData(); n.Dimension = r.SplineDimension; n.Order = r.SplineOrder;
            n.Degree = r.SplineOrder - 1; n.ControlPointCount = r.SplineControlPointCount; n.Periodicity = r.SplinePeriodicity;
            n.Knots = (double[])r.SplineKnots.Clone();
            n.ControlPoints = new AnalyticVector3[n.ControlPointCount];
            if (n.Dimension == 4) n.Weights = new double[n.ControlPointCount];
            for (int i = 0; i < n.ControlPointCount; i++)
            {
                int k = i * n.Dimension;
                double x = r.SplineControlPoints[k], y = r.SplineControlPoints[k + 1], z = r.SplineControlPoints[k + 2];
                if (n.Dimension == 4) { double w = r.SplineControlPoints[k + 3]; n.Weights[i] = w; if (Math.Abs(w) > 1e-15) { x /= w; y /= w; z /= w; } }
                n.ControlPoints[i] = new AnalyticVector3(x, y, z);
            }
            return n;
        }

        // Exact B-spline endpoint evaluation with de Boor's algorithm.
        // No point sampling or polyline approximation is involved.
        private static bool TryEvaluateNurbsEndpoint(UnifiedNurbsData n, bool atEnd, out AnalyticVector3 point)
        {
            point = new AnalyticVector3(double.NaN, double.NaN, double.NaN);
            if (n == null || n.Periodicity == 1 || n.ControlPoints == null ||
                n.Knots == null || n.Order < 2) return false;

            int degree = n.Order - 1;
            int lastControl = n.ControlPoints.Length - 1;
            if (lastControl < degree || n.Knots.Length <= lastControl + 1) return false;

            double u = atEnd ? n.Knots[lastControl + 1] : n.Knots[degree];
            if (!AnalyticFinite.IsFinite(u)) return false;

            int span;
            if (atEnd) span = lastControl;
            else span = degree;

            double[,] d = new double[degree + 1, 4];
            for (int j = 0; j <= degree; j++)
            {
                int cpIndex = span - degree + j;
                if (cpIndex < 0 || cpIndex > lastControl) return false;
                AnalyticVector3 cp = n.ControlPoints[cpIndex];
                double w = n.Weights != null && cpIndex < n.Weights.Length ? n.Weights[cpIndex] : 1.0;
                d[j, 0] = cp.X * w;
                d[j, 1] = cp.Y * w;
                d[j, 2] = cp.Z * w;
                d[j, 3] = w;
            }

            for (int r = 1; r <= degree; r++)
            {
                for (int j = degree; j >= r; j--)
                {
                    int i = span - degree + j;
                    int knotIndex = i + degree - r + 1;
                    double denominator = n.Knots[knotIndex] - n.Knots[i];
                    double alpha = Math.Abs(denominator) <= 1e-30 ? 0.0 :
                        (u - n.Knots[i]) / denominator;
                    for (int c = 0; c < 4; c++)
                        d[j, c] = (1.0 - alpha) * d[j - 1, c] + alpha * d[j, c];
                }
            }

            double weight = d[degree, 3];
            if (!AnalyticFinite.IsFinite(weight) || Math.Abs(weight) <= 1e-15) return false;
            point = new AnalyticVector3(d[degree, 0] / weight,
                d[degree, 1] / weight, d[degree, 2] / weight);
            return point.IsFinite;
        }

        private static UnifiedAnalyticNode FindOrCreateNode(UnifiedAnalyticSketchModel model, AnalyticVector3 p, double tolerance)
        {
            foreach (UnifiedAnalyticNode n in model.Nodes)
                if (AnalyticVector3.Distance(n.Point, p) <= tolerance) return n;
            UnifiedAnalyticNode created = new UnifiedAnalyticNode(); created.Id = model.Nodes.Count + 1; created.Point = p; model.Nodes.Add(created); return created;
        }

        private static int FindMatchingNodeId(UnifiedAnalyticSketchModel model, AnalyticVector3 p, double tolerance)
        {
            if (!p.IsFinite) return 0;
            foreach (UnifiedAnalyticNode node in model.Nodes)
                if (AnalyticVector3.Distance(node.Point, p) <= tolerance) return node.Id;
            return 0;
        }

        private static bool ShareEndpointNode(UnifiedAnalyticEntity a, UnifiedAnalyticEntity b)
        {
            return (a.StartNode != null && (object.ReferenceEquals(a.StartNode, b.StartNode) || object.ReferenceEquals(a.StartNode, b.EndNode))) ||
                   (a.EndNode != null && (object.ReferenceEquals(a.EndNode, b.StartNode) || object.ReferenceEquals(a.EndNode, b.EndNode)));
        }
    }

    internal static class UnifiedAnalyticSketchValidator
    {
        public static void Validate(UnifiedAnalyticSketchModel model)
        {
            if (model == null) return;

            Dictionary<int, UnifiedAnalyticEntity> entities = model.Entities.ToDictionary(e => e.Ordinal);
            Dictionary<int, UnifiedAnalyticNode> nodes = model.Nodes.ToDictionary(n => n.Id);

            foreach (UnifiedAnalyticEntity e in model.Entities)
            {
                bool hasEndpointTopology = e.Kind == "Line" || e.Kind == "CircularArc" ||
                    e.Kind == "EllipticalArc" || (e.Kind == "Nurbs" && !e.IsClosed);
                if (hasEndpointTopology)
                {
                    if (!e.StartPoint.IsFinite || !e.EndPoint.IsFinite)
                        model.ValidationErrors.Add("entity " + e.Ordinal + ": invalid endpoint");
                    if (e.StartNode == null || e.EndNode == null)
                        model.ValidationErrors.Add("entity " + e.Ordinal + ": missing endpoint topology node");
                    else
                    {
                        if (AnalyticVector3.Distance(e.StartNode.Point, e.StartPoint) > 1e-7)
                            model.ValidationErrors.Add("entity " + e.Ordinal + ": start node coordinate mismatch");
                        if (AnalyticVector3.Distance(e.EndNode.Point, e.EndPoint) > 1e-7)
                            model.ValidationErrors.Add("entity " + e.Ordinal + ": end node coordinate mismatch");
                    }
                }

                if (e.Kind == "Circle" || e.Kind == "CircularArc")
                    if (!AnalyticFinite.IsFinite(e.Radius) || e.Radius <= 0)
                        model.ValidationErrors.Add("entity " + e.Ordinal + ": invalid radius");
                if (e.Kind == "Ellipse" || e.Kind == "EllipticalArc")
                {
                    if (!e.Center.IsFinite || !e.AxisU.IsFinite || !e.AxisV.IsFinite || AnalyticVector3.CrossLength(e.AxisU, e.AxisV) <= 1e-18)
                        model.ValidationErrors.Add("entity " + e.Ordinal + ": invalid ellipse basis");
                    if (e.Kind == "EllipticalArc" && (!AnalyticFinite.IsFinite(e.StartParameter) || !AnalyticFinite.IsFinite(e.Sweep) || Math.Abs(e.Sweep) <= 1e-14))
                        model.ValidationErrors.Add("entity " + e.Ordinal + ": invalid ellipse arc interval");
                }
                if (e.Nurbs != null)
                {
                    UnifiedNurbsData n = e.Nurbs;
                    if (!e.IsClosed && (!e.StartPoint.IsFinite || !e.EndPoint.IsFinite))
                        model.ValidationErrors.Add("entity " + e.Ordinal + ": NURBS endpoint evaluation failed");
                    if (n.Dimension < 3 || n.Dimension > 4 || n.Order < 2 || n.Degree != n.Order - 1)
                        model.ValidationErrors.Add("entity " + e.Ordinal + ": invalid NURBS header");
                    if (n.ControlPointCount < n.Order || n.ControlPointCount <= 0)
                        model.ValidationErrors.Add("entity " + e.Ordinal + ": control point count is incompatible with NURBS order");
                    if (n.ControlPoints == null || n.ControlPoints.Length != n.ControlPointCount)
                        model.ValidationErrors.Add("entity " + e.Ordinal + ": control point count mismatch");
                    if (n.Knots == null || n.Knots.Length != (n.Periodicity == 1 ? n.ControlPointCount + 1 : n.ControlPointCount + n.Order))
                        model.ValidationErrors.Add("entity " + e.Ordinal + ": knot count mismatch");
                    if (n.Dimension == 4 && (n.Weights == null || n.Weights.Length != n.ControlPointCount || n.Weights.Any(w => !AnalyticFinite.IsFinite(w) || Math.Abs(w) <= 1e-15)))
                        model.ValidationErrors.Add("entity " + e.Ordinal + ": invalid NURBS weights");
                    if (n.Knots != null)
                        for (int i = 0; i < n.Knots.Length; i++)
                            if (!AnalyticFinite.IsFinite(n.Knots[i]) || (i > 0 && n.Knots[i] < n.Knots[i - 1]))
                            { model.ValidationErrors.Add("entity " + e.Ordinal + ": invalid knot vector"); break; }
                    if (n.ControlPoints != null)
                        for (int i = 0; i < n.ControlPoints.Length; i++)
                            if (!n.ControlPoints[i].IsFinite)
                            { model.ValidationErrors.Add("entity " + e.Ordinal + ": non-finite control point"); break; }
                }
            }

            // Validate both directions of the node/entity incidence graph.
            foreach (UnifiedAnalyticNode node in model.Nodes)
            {
                if (!node.Point.IsFinite)
                    model.ValidationErrors.Add("node " + node.Id + ": non-finite coordinate");
                foreach (int ordinal in node.IncidentEntityOrdinals)
                {
                    UnifiedAnalyticEntity e;
                    if (!entities.TryGetValue(ordinal, out e))
                        model.ValidationErrors.Add("node " + node.Id + ": missing incident entity " + ordinal);
                    else if (!object.ReferenceEquals(e.StartNode, node) && !object.ReferenceEquals(e.EndNode, node))
                        model.ValidationErrors.Add("node " + node.Id + ": incidence is not reciprocal for entity " + ordinal);
                }
            }
            foreach (UnifiedAnalyticEntity e in model.Entities)
            {
                if (e.StartNode != null && !e.StartNode.IncidentEntityOrdinals.Contains(e.Ordinal))
                    model.ValidationErrors.Add("entity " + e.Ordinal + ": start-node incidence missing");
                if (e.EndNode != null && !e.EndNode.IncidentEntityOrdinals.Contains(e.Ordinal))
                    model.ValidationErrors.Add("entity " + e.Ordinal + ": end-node incidence missing");
            }

            // Validate native contour membership independently from geometric constraints.
            // Contour membership is an ordered topology description, not a SOLIDWORKS relation.
            HashSet<int> contourOrdinals = new HashSet<int>();
            foreach (UnifiedAnalyticContour contour in model.Contours)
            {
                if (contour.EntityOrdinals.Count == 0)
                    model.ValidationWarnings.Add("contour " + contour.Ordinal + ": empty contour");
                HashSet<int> localOrdinals = new HashSet<int>();
                foreach (int ordinal in contour.EntityOrdinals)
                {
                    if (!entities.ContainsKey(ordinal))
                        model.ValidationErrors.Add("contour " + contour.Ordinal + ": missing entity " + ordinal);
                    if (!localOrdinals.Add(ordinal))
                        model.ValidationErrors.Add("contour " + contour.Ordinal + ": duplicate entity " + ordinal);
                }
                if (contour.IsClosed && contour.EntityOrdinals.Count == 0)
                    model.ValidationErrors.Add("contour " + contour.Ordinal + ": closed contour has no entities");
                if (!contour.TopologyValid)
                    model.ValidationWarnings.Add("contour " + contour.Ordinal + ": topology not validated; " + contour.ValidationNote);
                foreach (int ordinal in contour.EntityOrdinals) contourOrdinals.Add(ordinal);
            }

            // Constraints remain a separate graph. A shared node does not imply COINCIDENT.
            foreach (UnifiedAnalyticRelation relation in model.Relations)
            {
                if (relation.UnresolvedEntityCount > 0)
                    model.ValidationWarnings.Add("relation " + relation.TypeName + ": unresolved entity references=" + relation.UnresolvedEntityCount);
                foreach (int ordinal in relation.EntityOrdinals)
                    if (!entities.ContainsKey(ordinal))
                        model.ValidationErrors.Add("relation " + relation.TypeName + ": missing entity " + ordinal);
                if (relation.EntityOrdinals.Count == 0)
                    model.ValidationWarnings.Add("relation " + relation.TypeName + ": relation has no resolved entity references");
                if (relation.PointNodeIds.Count != relation.Points.Count)
                    model.ValidationErrors.Add("relation " + relation.TypeName + ": relation point/node mapping count mismatch");
                foreach (AnalyticVector3 point in relation.Points)
                    if (!point.IsFinite)
                        model.ValidationErrors.Add("relation " + relation.TypeName + ": non-finite relation point");
                foreach (int nodeId in relation.PointNodeIds)
                    if (nodeId != 0 && !nodes.ContainsKey(nodeId))
                        model.ValidationErrors.Add("relation " + relation.TypeName + ": missing referenced topology node " + nodeId);
            }

            foreach (UnifiedAnalyticContour c in model.Contours)
            {
                if (!c.TopologyValid)
                    model.ValidationWarnings.Add("contour " + c.Ordinal + ": native contour does not match canonical endpoint chain (" + c.ValidationNote + ")");
                foreach (int ordinal in c.EntityOrdinals)
                    if (!entities.ContainsKey(ordinal))
                        model.ValidationErrors.Add("contour " + c.Ordinal + ": missing entity " + ordinal);
            }
        }
    }

    internal sealed class NativeSketchImportSnapshot
    {
        public readonly List<NativeSketchEntityRecord> Entities = new List<NativeSketchEntityRecord>();
        public readonly List<NativeSketchContourRecord> Contours = new List<NativeSketchContourRecord>();
        public readonly List<NativeSketchRelationRecord> Relations = new List<NativeSketchRelationRecord>();
        public string RelationReadWarning;
    }

    internal sealed class NativeSketchRelationRecord
    {
        public int Type;
        public string Name;
        public int UnresolvedEntityCount;
        public readonly List<int> EntityOrdinals = new List<int>();
        public readonly List<NativeSketchPointRecord> Points = new List<NativeSketchPointRecord>();
    }

    internal sealed class NativeSketchEntityRecord
    {
        public int Ordinal;
        public string NativeId;
        public int SwType;
        public string TypeName;
        public bool IsConstruction;
        public object NativeCurve;
        public string CurveIdentity;
        public NativeSketchPointRecord Start, End, Center, MajorPoint, MinorPoint;
        public double Radius = double.NaN;
        public string RotationDirection;
        public bool IsFullCircle, IsFullEllipse, NativeSplineCurvePreserved;
        public double EllipseStartParameter = double.NaN;
        public double EllipseEndParameter = double.NaN;
        public double EllipseSweep = double.NaN;
        public string EllipseParameterStatus = "notApplicable";
        public int SplineDimension, SplineOrder, SplineControlPointCount, SplinePeriodicity;
        public double[] SplineKnots, SplineControlPoints;
        public string SplineParameterData = "notApplicable";
    }

    internal sealed class NativeSketchContourRecord
    {
        public int Ordinal;
        public bool IsClosed;
        public readonly List<int> EntityOrdinals = new List<int>();
    }

    internal sealed class NativeSketchPointRecord
    {
        public readonly double X, Y, Z;
        public readonly string NativeId;
        public NativeSketchPointRecord(double x, double y, double z, string nativeId)
        { X = x; Y = y; Z = z; NativeId = nativeId; }
        public string ToLogString()
        {
            return "id=" + NativeId + "; xyzMeters=(" +
                X.ToString("R", CultureInfo.InvariantCulture) + "," +
                Y.ToString("R", CultureInfo.InvariantCulture) + "," +
                Z.ToString("R", CultureInfo.InvariantCulture) + ")";
        }
    }

    // ---------------------------------------------------------------------
    // Iteration 39: analytic document storage and legacy migration bridge.
    // Stores defining parameters (vertices/control data), never curve samples.
    // ---------------------------------------------------------------------
    internal sealed class AnalyticSketchEntity
    {
        public string Kind;
        public readonly List<AnalyticPoint2D> DefinitionPoints = new List<AnalyticPoint2D>();
        public string Text = String.Empty;
        public bool Construction;
        public bool HasDrivingLength;
        public double DrivingLength;
        public int StartNodeId;
        public int EndNodeId;

        public AnalyticSketchEntity Clone()
        {
            AnalyticSketchEntity copy = new AnalyticSketchEntity();
            copy.Kind = Kind; copy.Text = Text; copy.Construction = Construction;
            copy.HasDrivingLength = HasDrivingLength; copy.DrivingLength = DrivingLength;
            copy.StartNodeId = StartNodeId; copy.EndNodeId = EndNodeId;
            for (int i = 0; i < DefinitionPoints.Count; i++)
                copy.DefinitionPoints.Add(DefinitionPoints[i]);
            return copy;
        }
    }

    internal sealed class AnalyticSketchDocument
    {
        private readonly List<AnalyticSketchEntity> entities = new List<AnalyticSketchEntity>();
        public IList<AnalyticSketchEntity> Entities { get { return entities.AsReadOnly(); } }
        public void Add(AnalyticSketchEntity entity)
        {
            if (entity == null) throw new ArgumentNullException("entity");
            entities.Add(entity);
        }
        public int Count { get { return entities.Count; } }
    }

    internal static class AnalyticSketchDocumentCodec
    {
        private const string Header = "MYPATTERNMAPPER_ANALYTIC_SKETCH_V1";

        // Import existing V1-V4 sketches. The legacy format is read-only here;
        // the returned document stores exact double-precision defining data.
        public static AnalyticSketchDocument Deserialize(string encoded)
        {
            AnalyticSketchDocument document = new AnalyticSketchDocument();
            if (String.IsNullOrEmpty(encoded)) return document;
            string raw;
            try { raw = Encoding.UTF8.GetString(Convert.FromBase64String(encoded)); }
            catch (Exception ex) { throw new FormatException("Не удалось декодировать файл эскиза.", ex); }

            string[] lines = raw.Replace("\r", String.Empty).Split('\n');
            if (lines.Length == 0 || lines[0] != Header)
            {
                List<Sketch2DEntity> legacy = SketchGeometryCodec.Deserialize(encoded);
                for (int i = 0; i < legacy.Count; i++) document.Add(FromLegacy(legacy[i]));
                return document;
            }

            for (int lineIndex = 1; lineIndex < lines.Length; lineIndex++)
            {
                string line = lines[lineIndex];
                if (String.IsNullOrWhiteSpace(line)) continue;
                string[] fields = line.Split('|');
                if (fields.Length != 9) throw new FormatException("Повреждена запись аналитического эскиза, строка " + (lineIndex + 1) + ".");
                AnalyticSketchEntity entity = new AnalyticSketchEntity();
                entity.Kind = DecodeText(fields[0]);
                entity.Construction = fields[1] == "1";
                entity.HasDrivingLength = fields[2] == "1";
                entity.DrivingLength = ParseDouble(fields[3]);
                entity.StartNodeId = Int32.Parse(fields[4], CultureInfo.InvariantCulture);
                entity.EndNodeId = Int32.Parse(fields[5], CultureInfo.InvariantCulture);
                entity.Text = DecodeText(fields[6]);
                if (!String.IsNullOrEmpty(fields[7]))
                {
                    string[] coordinates = fields[7].Split(';');
                    if (coordinates.Length % 2 != 0) throw new FormatException("Нечётное число координат в аналитической сущности.");
                    for (int i = 0; i < coordinates.Length; i += 2)
                        entity.DefinitionPoints.Add(new AnalyticPoint2D(ParseDouble(coordinates[i]), ParseDouble(coordinates[i + 1])));
                }
                // Field 8 is reserved for future exact constraint payloads.
                document.Add(entity);
            }
            return document;
        }

        public static string Serialize(AnalyticSketchDocument document)
        {
            if (document == null) document = new AnalyticSketchDocument();
            StringBuilder sb = new StringBuilder();
            sb.AppendLine(Header);
            for (int i = 0; i < document.Entities.Count; i++)
            {
                AnalyticSketchEntity entity = document.Entities[i];
                if (entity == null) continue;
                List<string> coordinates = new List<string>();
                for (int p = 0; p < entity.DefinitionPoints.Count; p++)
                {
                    coordinates.Add(entity.DefinitionPoints[p].X.ToString("R", CultureInfo.InvariantCulture));
                    coordinates.Add(entity.DefinitionPoints[p].Y.ToString("R", CultureInfo.InvariantCulture));
                }
                sb.Append(EncodeText(entity.Kind)).Append('|')
                    .Append(entity.Construction ? "1" : "0").Append('|')
                    .Append(entity.HasDrivingLength ? "1" : "0").Append('|')
                    .Append(entity.DrivingLength.ToString("R", CultureInfo.InvariantCulture)).Append('|')
                    .Append(entity.StartNodeId.ToString(CultureInfo.InvariantCulture)).Append('|')
                    .Append(entity.EndNodeId.ToString(CultureInfo.InvariantCulture)).Append('|')
                    .Append(EncodeText(entity.Text)).Append('|')
                    .Append(String.Join(";", coordinates.ToArray())).Append('|')
                    .Append(String.Empty).AppendLine();
            }
            return Convert.ToBase64String(Encoding.UTF8.GetBytes(sb.ToString()));
        }

        public static AnalyticSketchEntity FromLegacy(Sketch2DEntity legacy)
        {
            if (legacy == null) throw new ArgumentNullException("legacy");
            SketchGeometryCodec.NormalizeLegacyEllipse(legacy);
            AnalyticSketchEntity entity = new AnalyticSketchEntity();
            entity.Kind = legacy.Kind;
            entity.Text = legacy.Text ?? String.Empty;
            entity.Construction = legacy.Construction;
            entity.HasDrivingLength = legacy.HasDrivingLength;
            entity.DrivingLength = legacy.DrivingLength;
            entity.StartNodeId = legacy.StartNodeId;
            entity.EndNodeId = legacy.EndNodeId;
            if (legacy.Points != null)
            {
                for (int i = 0; i < legacy.Points.Count; i++)
                    entity.DefinitionPoints.Add(new AnalyticPoint2D(legacy.Points[i].X, legacy.Points[i].Y));
            }
            // Keep migration lossless, including annotations and future entity kinds.
            // Curve construction is requested explicitly by downstream geometry code.
            return entity;
        }

        private static string EncodeText(string value)
        {
            return Convert.ToBase64String(Encoding.UTF8.GetBytes(value ?? String.Empty));
        }
        private static string DecodeText(string value)
        {
            if (String.IsNullOrEmpty(value)) return String.Empty;
            return Encoding.UTF8.GetString(Convert.FromBase64String(value));
        }
        private static double ParseDouble(string value)
        {
            return Double.Parse(value, NumberStyles.Float, CultureInfo.InvariantCulture);
        }
    }

}


// ============================================================================
// Pattern Mapper — Iteration 52/53: independent analytic geometry + topology
// These types are intentionally isolated from the legacy SOLIDWORKS bridge.
// ============================================================================

namespace MyPatternMapper.Geometry
{
    /// <summary>2D point in millimetres. Independent of SOLIDWORKS and viewport units.</summary>
    public struct PmPoint2
    {
        public readonly double X;
        public readonly double Y;

        public PmPoint2(double x, double y)
        {
            PmNumeric.RequireFinite(x, "x");
            PmNumeric.RequireFinite(y, "y");
            X = x;
            Y = y;
        }

        public double DistanceTo(PmPoint2 other)
        {
            double dx = X - other.X;
            double dy = Y - other.Y;
            return Math.Sqrt(dx * dx + dy * dy);
        }

        public static PmVector2 operator -(PmPoint2 a, PmPoint2 b)
        {
            return new PmVector2(a.X - b.X, a.Y - b.Y);
        }

        public static PmPoint2 operator +(PmPoint2 p, PmVector2 v)
        {
            return new PmPoint2(p.X + v.X, p.Y + v.Y);
        }

        public override string ToString()
        {
            return "(" + X.ToString("R", System.Globalization.CultureInfo.InvariantCulture)
                + ", " + Y.ToString("R", System.Globalization.CultureInfo.InvariantCulture) + ") mm";
        }
    }

    public struct PmVector2
    {
        public readonly double X;
        public readonly double Y;

        public PmVector2(double x, double y)
        {
            PmNumeric.RequireFinite(x, "x");
            PmNumeric.RequireFinite(y, "y");
            X = x;
            Y = y;
        }

        public double Length { get { return Math.Sqrt(X * X + Y * Y); } }

        public PmVector2 Normalized()
        {
            double length = Length;
            if (length <= PmTolerance.Default.Linear)
                throw new InvalidOperationException("Нельзя нормализовать нулевой вектор.");
            return new PmVector2(X / length, Y / length);
        }

        public static double Dot(PmVector2 a, PmVector2 b) { return a.X * b.X + a.Y * b.Y; }
        public static double Cross(PmVector2 a, PmVector2 b) { return a.X * b.Y - a.Y * b.X; }
        public static PmVector2 operator +(PmVector2 a, PmVector2 b) { return new PmVector2(a.X + b.X, a.Y + b.Y); }
        public static PmVector2 operator -(PmVector2 a, PmVector2 b) { return new PmVector2(a.X - b.X, a.Y - b.Y); }
        public static PmVector2 operator *(PmVector2 v, double k) { return new PmVector2(v.X * k, v.Y * k); }
        public static PmVector2 operator /(PmVector2 v, double k)
        {
            if (Math.Abs(k) <= Double.Epsilon) throw new DivideByZeroException();
            return new PmVector2(v.X / k, v.Y / k);
        }
    }

    public sealed class PmTolerance
    {
        public static readonly PmTolerance Default = new PmTolerance(1e-7, 1e-10);

        public double Linear { get; private set; }
        public double AngularRadians { get; private set; }

        public PmTolerance(double linearMillimetres, double angularRadians)
        {
            if (linearMillimetres <= 0 || Double.IsNaN(linearMillimetres) || Double.IsInfinity(linearMillimetres))
                throw new ArgumentOutOfRangeException("linearMillimetres");
            if (angularRadians <= 0 || Double.IsNaN(angularRadians) || Double.IsInfinity(angularRadians))
                throw new ArgumentOutOfRangeException("angularRadians");
            Linear = linearMillimetres;
            AngularRadians = angularRadians;
        }
    }

    internal static class PmNumeric
    {
        public static void RequireFinite(double value, string parameterName)
        {
            if (Double.IsNaN(value) || Double.IsInfinity(value))
                throw new ArgumentOutOfRangeException(parameterName, "Значение должно быть конечным числом.");
        }

        public static double Clamp01(double value)
        {
            if (value < 0.0) return 0.0;
            if (value > 1.0) return 1.0;
            return value;
        }
    }

    /// <summary>
    /// Analytic planar curve. Parameter passed to PointAt is normalized to [0,1].
    /// Geometry is stored in millimetres; rendering tessellation is deliberately outside this API.
    /// </summary>
    public interface IPmCurve2
    {
        bool IsClosed { get; }
        PmPoint2 PointAt(double normalizedParameter);
        PmPoint2 StartPoint { get; }
        PmPoint2 EndPoint { get; }
    }

    public sealed class PmLine2 : IPmCurve2
    {
        public PmPoint2 StartPoint { get; private set; }
        public PmPoint2 EndPoint { get; private set; }
        public bool IsClosed { get { return false; } }

        public PmLine2(PmPoint2 start, PmPoint2 end)
        {
            if (start.DistanceTo(end) <= PmTolerance.Default.Linear)
                throw new ArgumentException("Линия не может иметь нулевую длину.");
            StartPoint = start;
            EndPoint = end;
        }

        public PmPoint2 PointAt(double t)
        {
            t = PmNumeric.Clamp01(t);
            return new PmPoint2(StartPoint.X + (EndPoint.X - StartPoint.X) * t,
                                StartPoint.Y + (EndPoint.Y - StartPoint.Y) * t);
        }
    }

    public sealed class PmCircle2 : IPmCurve2
    {
        public PmPoint2 Center { get; private set; }
        public double Radius { get; private set; }
        public bool IsClosed { get { return true; } }
        public PmPoint2 StartPoint { get { return PointAt(0.0); } }
        public PmPoint2 EndPoint { get { return StartPoint; } }

        public PmCircle2(PmPoint2 center, double radius)
        {
            PmNumeric.RequireFinite(radius, "radius");
            if (radius <= PmTolerance.Default.Linear) throw new ArgumentOutOfRangeException("radius");
            Center = center;
            Radius = radius;
        }

        public PmPoint2 PointAt(double t)
        {
            double angle = 2.0 * Math.PI * PmNumeric.Clamp01(t);
            return new PmPoint2(Center.X + Radius * Math.Cos(angle), Center.Y + Radius * Math.Sin(angle));
        }
    }

    public sealed class PmCircularArc2 : IPmCurve2
    {
        public PmPoint2 Center { get; private set; }
        public double Radius { get; private set; }
        public double StartAngleRadians { get; private set; }
        public double SweepRadians { get; private set; }
        public bool IsClosed { get { return Math.Abs(Math.Abs(SweepRadians) - 2.0 * Math.PI) <= PmTolerance.Default.AngularRadians; } }
        public PmPoint2 StartPoint { get { return PointAt(0.0); } }
        public PmPoint2 EndPoint { get { return PointAt(1.0); } }

        public PmCircularArc2(PmPoint2 center, double radius, double startAngleRadians, double sweepRadians)
        {
            PmNumeric.RequireFinite(radius, "radius");
            PmNumeric.RequireFinite(startAngleRadians, "startAngleRadians");
            PmNumeric.RequireFinite(sweepRadians, "sweepRadians");
            if (radius <= PmTolerance.Default.Linear) throw new ArgumentOutOfRangeException("radius");
            if (Math.Abs(sweepRadians) <= PmTolerance.Default.AngularRadians ||
                Math.Abs(sweepRadians) > 2.0 * Math.PI + PmTolerance.Default.AngularRadians)
                throw new ArgumentOutOfRangeException("sweepRadians");
            Center = center;
            Radius = radius;
            StartAngleRadians = startAngleRadians;
            SweepRadians = sweepRadians;
        }

        public PmPoint2 PointAt(double t)
        {
            double a = StartAngleRadians + SweepRadians * PmNumeric.Clamp01(t);
            return new PmPoint2(Center.X + Radius * Math.Cos(a), Center.Y + Radius * Math.Sin(a));
        }
    }

    public sealed class PmEllipse2 : IPmCurve2
    {
        public PmPoint2 Center { get; private set; }
        public double SemiMajor { get; private set; }
        public double SemiMinor { get; private set; }
        public double RotationRadians { get; private set; }
        public bool IsClosed { get { return true; } }
        public PmPoint2 StartPoint { get { return PointAt(0.0); } }
        public PmPoint2 EndPoint { get { return StartPoint; } }

        public PmEllipse2(PmPoint2 center, double semiMajor, double semiMinor, double rotationRadians)
        {
            PmNumeric.RequireFinite(semiMajor, "semiMajor");
            PmNumeric.RequireFinite(semiMinor, "semiMinor");
            PmNumeric.RequireFinite(rotationRadians, "rotationRadians");
            if (semiMajor <= PmTolerance.Default.Linear) throw new ArgumentOutOfRangeException("semiMajor");
            if (semiMinor <= PmTolerance.Default.Linear) throw new ArgumentOutOfRangeException("semiMinor");
            Center = center;
            SemiMajor = semiMajor;
            SemiMinor = semiMinor;
            RotationRadians = rotationRadians;
        }

        public PmPoint2 PointAt(double t)
        {
            double a = 2.0 * Math.PI * PmNumeric.Clamp01(t);
            return EvaluateLocal(a);
        }

        internal PmPoint2 EvaluateLocal(double parameter)
        {
            double x = SemiMajor * Math.Cos(parameter);
            double y = SemiMinor * Math.Sin(parameter);
            double c = Math.Cos(RotationRadians), s = Math.Sin(RotationRadians);
            return new PmPoint2(Center.X + x * c - y * s, Center.Y + x * s + y * c);
        }
    }

    public sealed class PmEllipticalArc2 : IPmCurve2
    {
        public PmPoint2 Center { get; private set; }
        public double SemiMajor { get; private set; }
        public double SemiMinor { get; private set; }
        public double RotationRadians { get; private set; }
        public double StartParameterRadians { get; private set; }
        public double SweepRadians { get; private set; }
        public bool IsClosed { get { return Math.Abs(Math.Abs(SweepRadians) - 2.0 * Math.PI) <= PmTolerance.Default.AngularRadians; } }
        public PmPoint2 StartPoint { get { return PointAt(0.0); } }
        public PmPoint2 EndPoint { get { return PointAt(1.0); } }

        public PmEllipticalArc2(PmPoint2 center, double semiMajor, double semiMinor,
            double rotationRadians, double startParameterRadians, double sweepRadians)
        {
            PmNumeric.RequireFinite(semiMajor, "semiMajor");
            PmNumeric.RequireFinite(semiMinor, "semiMinor");
            PmNumeric.RequireFinite(rotationRadians, "rotationRadians");
            PmNumeric.RequireFinite(startParameterRadians, "startParameterRadians");
            PmNumeric.RequireFinite(sweepRadians, "sweepRadians");
            if (semiMajor <= PmTolerance.Default.Linear) throw new ArgumentOutOfRangeException("semiMajor");
            if (semiMinor <= PmTolerance.Default.Linear) throw new ArgumentOutOfRangeException("semiMinor");
            if (Math.Abs(sweepRadians) <= PmTolerance.Default.AngularRadians ||
                Math.Abs(sweepRadians) > 2.0 * Math.PI + PmTolerance.Default.AngularRadians)
                throw new ArgumentOutOfRangeException("sweepRadians");
            Center = center;
            SemiMajor = semiMajor;
            SemiMinor = semiMinor;
            RotationRadians = rotationRadians;
            StartParameterRadians = startParameterRadians;
            SweepRadians = sweepRadians;
        }

        public PmPoint2 PointAt(double t)
        {
            double a = StartParameterRadians + SweepRadians * PmNumeric.Clamp01(t);
            double x = SemiMajor * Math.Cos(a), y = SemiMinor * Math.Sin(a);
            double c = Math.Cos(RotationRadians), s = Math.Sin(RotationRadians);
            return new PmPoint2(Center.X + x * c - y * s, Center.Y + x * s + y * c);
        }
    }

    /// <summary>Rational B-spline curve. Control points and knots are retained exactly as supplied.</summary>
    public sealed class PmNurbs2 : IPmCurve2
    {
        private readonly PmPoint2[] controlPoints;
        private readonly double[] knots;
        private readonly double[] weights;

        public int Degree { get; private set; }
        public int ControlPointCount { get { return controlPoints.Length; } }
        public int KnotCount { get { return knots.Length; } }
        public bool IsClosed { get; private set; }
        public PmPoint2 StartPoint { get { return EvaluateParameter(DomainStart); } }
        public PmPoint2 EndPoint { get { return EvaluateParameter(DomainEnd); } }
        public double DomainStart { get { return knots[Degree]; } }
        public double DomainEnd { get { return knots[controlPoints.Length]; } }

        public PmNurbs2(int degree, PmPoint2[] points, double[] knotVector, double[] rationalWeights, bool isClosed)
        {
            if (points == null) throw new ArgumentNullException("points");
            if (knotVector == null) throw new ArgumentNullException("knotVector");
            if (degree < 1 || points.Length <= degree) throw new ArgumentOutOfRangeException("degree");
            if (knotVector.Length != points.Length + degree + 1)
                throw new ArgumentException("Размер вектора узлов должен быть равен числу контрольных точек + степень + 1.");
            if (rationalWeights != null && rationalWeights.Length != points.Length)
                throw new ArgumentException("Количество весов должно совпадать с количеством контрольных точек.");

            controlPoints = (PmPoint2[])points.Clone();
            knots = (double[])knotVector.Clone();
            weights = rationalWeights == null ? null : (double[])rationalWeights.Clone();
            Degree = degree;
            IsClosed = isClosed;

            for (int i = 0; i < knots.Length; i++)
            {
                PmNumeric.RequireFinite(knots[i], "knotVector");
                if (i > 0 && knots[i] < knots[i - 1])
                    throw new ArgumentException("Вектор узлов NURBS должен быть неубывающим.");
            }
            if (DomainEnd <= DomainStart) throw new ArgumentException("Параметрический диапазон NURBS пуст.");
            if (weights != null)
                for (int i = 0; i < weights.Length; i++)
                {
                    PmNumeric.RequireFinite(weights[i], "rationalWeights");
                    if (weights[i] <= 0.0) throw new ArgumentException("Веса NURBS должны быть положительными.");
                }
        }

        public PmPoint2 PointAt(double t)
        {
            t = PmNumeric.Clamp01(t);
            return EvaluateParameter(DomainStart + (DomainEnd - DomainStart) * t);
        }

        public PmPoint2 EvaluateParameter(double u)
        {
            if (u < DomainStart) u = DomainStart;
            if (u > DomainEnd) u = DomainEnd;

            int span = FindSpan(u);
            double[] basis = BasisFunctions(span, u);
            double x = 0.0, y = 0.0, denominator = 0.0;
            for (int j = 0; j <= Degree; j++)
            {
                int index = span - Degree + j;
                double w = weights == null ? 1.0 : weights[index];
                double factor = basis[j] * w;
                x += factor * controlPoints[index].X;
                y += factor * controlPoints[index].Y;
                denominator += factor;
            }
            if (Math.Abs(denominator) <= 1e-14)
                throw new InvalidOperationException("Не удалось вычислить рациональную точку NURBS: нулевой знаменатель.");
            return new PmPoint2(x / denominator, y / denominator);
        }

        private int FindSpan(double u)
        {
            int n = controlPoints.Length - 1;
            if (u >= knots[n + 1]) return n;
            if (u <= knots[Degree]) return Degree;
            int low = Degree, high = n + 1;
            int mid = (low + high) / 2;
            while (u < knots[mid] || u >= knots[mid + 1])
            {
                if (u < knots[mid]) high = mid;
                else low = mid;
                mid = (low + high) / 2;
            }
            return mid;
        }

        private double[] BasisFunctions(int span, double u)
        {
            double[] values = new double[Degree + 1];
            double[] left = new double[Degree + 1];
            double[] right = new double[Degree + 1];
            values[0] = 1.0;
            for (int j = 1; j <= Degree; j++)
            {
                left[j] = u - knots[span + 1 - j];
                right[j] = knots[span + j] - u;
                double saved = 0.0;
                for (int r = 0; r < j; r++)
                {
                    double denominator = right[r + 1] + left[j - r];
                    double temp = Math.Abs(denominator) <= 1e-15 ? 0.0 : values[r] / denominator;
                    values[r] = saved + right[r + 1] * temp;
                    saved = left[j - r] * temp;
                }
                values[j] = saved;
            }
            return values;
        }
    }

    /// <summary>A topological vertex. Curve geometry is not modified when vertices are linked.</summary>
    public sealed class PmVertex2
    {
        public int Id { get; private set; }
        public PmPoint2 Position { get; private set; }

        internal PmVertex2(int id, PmPoint2 position)
        {
            Id = id;
            Position = position;
        }
    }

    /// <summary>An edge references an analytic curve and optional endpoint vertices.</summary>
    public sealed class PmEdge2
    {
        public int Id { get; private set; }
        public IPmCurve2 Curve { get; private set; }
        public PmVertex2 StartVertex { get; private set; }
        public PmVertex2 EndVertex { get; private set; }

        internal PmEdge2(int id, IPmCurve2 curve, PmVertex2 start, PmVertex2 end)
        {
            Id = id;
            Curve = curve;
            StartVertex = start;
            EndVertex = end;
        }
    }

    public sealed class PmLoop2
    {
        private readonly List<PmEdge2> edges = new List<PmEdge2>();
        public int Id { get; private set; }
        public IList<PmEdge2> Edges { get { return edges.AsReadOnly(); } }
        public bool IsClosed { get; private set; }
        public string ValidationMessage { get; private set; }

        internal PmLoop2(int id, IList<PmEdge2> source, bool closed, string message)
        {
            Id = id;
            for (int i = 0; i < source.Count; i++) edges.Add(source[i]);
            IsClosed = closed;
            ValidationMessage = message;
        }
    }

    /// <summary>
    /// Topology container. Endpoint merging is explicit and tolerance-based; it never
    /// alters the underlying analytic curve definitions or SOLIDWORKS source entities.
    /// </summary>
    public sealed class PmSketchTopology2
    {
        private readonly List<PmVertex2> vertices = new List<PmVertex2>();
        private readonly List<PmEdge2> edges = new List<PmEdge2>();
        private readonly List<PmLoop2> loops = new List<PmLoop2>();
        private int nextVertexId = 1, nextEdgeId = 1, nextLoopId = 1;

        public IList<PmVertex2> Vertices { get { return vertices.AsReadOnly(); } }
        public IList<PmEdge2> Edges { get { return edges.AsReadOnly(); } }
        public IList<PmLoop2> Loops { get { return loops.AsReadOnly(); } }

        public PmEdge2 AddCurve(IPmCurve2 curve, bool mergeEndpoints, double mergeToleranceMm)
        {
            if (curve == null) throw new ArgumentNullException("curve");
            if (mergeToleranceMm < 0.0 || Double.IsNaN(mergeToleranceMm) || Double.IsInfinity(mergeToleranceMm))
                throw new ArgumentOutOfRangeException("mergeToleranceMm");

            PmVertex2 start = null, end = null;
            if (!curve.IsClosed)
            {
                start = mergeEndpoints ? FindVertex(curve.StartPoint, mergeToleranceMm) : null;
                end = mergeEndpoints ? FindVertex(curve.EndPoint, mergeToleranceMm) : null;
                if (start == null) start = CreateVertex(curve.StartPoint);
                if (end == null) end = CreateVertex(curve.EndPoint);
            }

            PmEdge2 edge = new PmEdge2(nextEdgeId++, curve, start, end);
            edges.Add(edge);
            return edge;
        }

        public PmLoop2 CreateLoop(IList<PmEdge2> orderedEdges, double closureToleranceMm)
        {
            if (orderedEdges == null) throw new ArgumentNullException("orderedEdges");
            if (orderedEdges.Count == 0) throw new ArgumentException("Контур должен содержать хотя бы одно ребро.");

            string message = null;
            bool closed = true;
            for (int i = 0; i < orderedEdges.Count; i++)
            {
                PmEdge2 current = orderedEdges[i];
                PmEdge2 next = orderedEdges[(i + 1) % orderedEdges.Count];
                if (current == null || next == null)
                    throw new ArgumentException("Список рёбер содержит null.");
                if (current.EndVertex == null || next.StartVertex == null)
                {
                    if (current.Curve.EndPoint.DistanceTo(next.Curve.StartPoint) > closureToleranceMm)
                    {
                        closed = false;
                        message = "Несовпадение концов соседних кривых.";
                        break;
                    }
                }
                else if (current.EndVertex.Id != next.StartVertex.Id)
                {
                    if (current.EndVertex.Position.DistanceTo(next.StartVertex.Position) > closureToleranceMm)
                    {
                        closed = false;
                        message = "Соседние рёбра не соединены общей топологической вершиной.";
                        break;
                    }
                }
            }

            PmLoop2 loop = new PmLoop2(nextLoopId++, orderedEdges, closed, message ?? "Проверка замыкания пройдена.");
            loops.Add(loop);
            return loop;
        }

        private PmVertex2 FindVertex(PmPoint2 point, double tolerance)
        {
            for (int i = 0; i < vertices.Count; i++)
                if (vertices[i].Position.DistanceTo(point) <= tolerance)
                    return vertices[i];
            return null;
        }

        private PmVertex2 CreateVertex(PmPoint2 point)
        {
            PmVertex2 vertex = new PmVertex2(nextVertexId++, point);
            vertices.Add(vertex);
            return vertex;
        }
    }

    /// <summary>Identifies one end of an analytic edge. Closed curves have no endpoint refs.</summary>
    public enum PmEndpointSide
    {
        Start = 0,
        End = 1
    }

    public struct PmEndpointRef : IEquatable<PmEndpointRef>
    {
        public readonly int EdgeId;
        public readonly PmEndpointSide Side;

        public PmEndpointRef(int edgeId, PmEndpointSide side)
        {
            if (edgeId <= 0) throw new ArgumentOutOfRangeException("edgeId");
            if (side != PmEndpointSide.Start && side != PmEndpointSide.End)
                throw new ArgumentOutOfRangeException("side");
            EdgeId = edgeId;
            Side = side;
        }

        public bool Equals(PmEndpointRef other)
        {
            return EdgeId == other.EdgeId && Side == other.Side;
        }

        public override bool Equals(object obj)
        {
            return obj is PmEndpointRef && Equals((PmEndpointRef)obj);
        }

        public override int GetHashCode()
        {
            return (EdgeId * 397) ^ (int)Side;
        }

        public override string ToString()
        {
            return EdgeId + ":" + Side;
        }
    }

    /// <summary>
    /// Explicit topological Coincident relation. It connects endpoint identities;
    /// it does not move or deform the source analytic curves.
    /// </summary>
    public sealed class PmCoincidentConstraint
    {
        public PmEndpointRef First { get; private set; }
        public PmEndpointRef Second { get; private set; }
        public string SourceTag { get; private set; }

        public PmCoincidentConstraint(PmEndpointRef first, PmEndpointRef second, string sourceTag)
        {
            if (first.Equals(second)) throw new ArgumentException("Coincident relation cannot reference the same endpoint twice.");
            First = first;
            Second = second;
            SourceTag = sourceTag ?? String.Empty;
        }
    }

    public enum PmWireKind
    {
        ClosedLoop,
        OpenChain,
        BranchedNetwork,
        Degenerate
    }

    public sealed class PmTopoVertex2
    {
        private readonly List<PmEndpointRef> members;
        public int Id { get; private set; }
        public PmPoint2 RepresentativePosition { get; private set; }
        public IList<PmEndpointRef> Members { get { return members.AsReadOnly(); } }
        public double MaximumEndpointDeviationMm { get; private set; }

        internal PmTopoVertex2(int id, List<PmEndpointRef> endpointMembers,
            IDictionary<PmEndpointRef, PmPoint2> endpointPositions)
        {
            Id = id;
            members = new List<PmEndpointRef>(endpointMembers);
            RepresentativePosition = endpointPositions[members[0]];

            double max = 0.0;
            for (int i = 0; i < members.Count; i++)
            {
                double d = RepresentativePosition.DistanceTo(endpointPositions[members[i]]);
                if (d > max) max = d;
            }
            MaximumEndpointDeviationMm = max;
        }
    }

    public sealed class PmTopoEdge2
    {
        public int Id { get; private set; }
        public IPmCurve2 Curve { get; private set; }
        public int? StartVertexId { get; private set; }
        public int? EndVertexId { get; private set; }

        internal PmTopoEdge2(int id, IPmCurve2 curve, int? startVertexId, int? endVertexId)
        {
            Id = id;
            Curve = curve;
            StartVertexId = startVertexId;
            EndVertexId = endVertexId;
        }
    }

    /// <summary>One edge occurrence in a wire; IsReversed specifies traversal direction.</summary>
    public sealed class PmWireEdge2
    {
        public PmTopoEdge2 Edge { get; private set; }
        public bool IsReversed { get; private set; }

        internal PmWireEdge2(PmTopoEdge2 edge, bool reversed)
        {
            Edge = edge;
            IsReversed = reversed;
        }
    }

    public sealed class PmWire2
    {
        private readonly List<PmWireEdge2> orderedEdges;
        private readonly List<string> diagnostics;

        public int Id { get; private set; }
        public PmWireKind Kind { get; private set; }
        public IList<PmWireEdge2> OrderedEdges { get { return orderedEdges.AsReadOnly(); } }
        public IList<string> Diagnostics { get { return diagnostics.AsReadOnly(); } }

        internal PmWire2(int id, PmWireKind kind, List<PmWireEdge2> edgeOrder, List<string> notes)
        {
            Id = id;
            Kind = kind;
            orderedEdges = new List<PmWireEdge2>(edgeOrder);
            diagnostics = new List<string>(notes);
        }
    }

    public sealed class PmTopologyBuildResult2
    {
        private readonly List<PmTopoVertex2> vertices;
        private readonly List<PmTopoEdge2> edges;
        private readonly List<PmWire2> wires;
        private readonly List<string> diagnostics;

        public IList<PmTopoVertex2> Vertices { get { return vertices.AsReadOnly(); } }
        public IList<PmTopoEdge2> Edges { get { return edges.AsReadOnly(); } }
        public IList<PmWire2> Wires { get { return wires.AsReadOnly(); } }
        public IList<string> Diagnostics { get { return diagnostics.AsReadOnly(); } }

        internal PmTopologyBuildResult2(List<PmTopoVertex2> v, List<PmTopoEdge2> e,
            List<PmWire2> w, List<string> d)
        {
            vertices = v; edges = e; wires = w; diagnostics = d;
        }
    }

    /// <summary>
    /// Builds topology from analytic curves plus explicit endpoint Coincident relations.
    /// Proximity alone NEVER joins endpoints. A relation may join endpoints whose current
    /// coordinates differ; the mismatch is reported rather than silently snapping geometry.
    /// </summary>
    public sealed class PmTopologyBuilder2
    {
        private sealed class EdgeInput
        {
            public int Id;
            public IPmCurve2 Curve;
        }

        private readonly List<EdgeInput> inputs = new List<EdgeInput>();
        private readonly List<PmCoincidentConstraint> coincident = new List<PmCoincidentConstraint>();
        private int nextEdgeId = 1;

        public int AddCurve(IPmCurve2 curve)
        {
            if (curve == null) throw new ArgumentNullException("curve");
            int id = nextEdgeId++;
            inputs.Add(new EdgeInput { Id = id, Curve = curve });
            return id;
        }

        public void AddCoincident(PmEndpointRef first, PmEndpointRef second, string sourceTag)
        {
            coincident.Add(new PmCoincidentConstraint(first, second, sourceTag));
        }

        public void Clear()
        {
            inputs.Clear();
            coincident.Clear();
            nextEdgeId = 1;
        }

        public PmTopologyBuildResult2 Build(double coordinateWarningToleranceMm)
        {
            if (coordinateWarningToleranceMm < 0.0 ||
                Double.IsNaN(coordinateWarningToleranceMm) ||
                Double.IsInfinity(coordinateWarningToleranceMm))
                throw new ArgumentOutOfRangeException("coordinateWarningToleranceMm");

            List<string> globalDiagnostics = new List<string>();
            Dictionary<int, EdgeInput> inputById = inputs.ToDictionary(x => x.Id, x => x);
            Dictionary<PmEndpointRef, PmPoint2> endpointPositions = new Dictionary<PmEndpointRef, PmPoint2>();
            Dictionary<PmEndpointRef, PmEndpointRef> parent = new Dictionary<PmEndpointRef, PmEndpointRef>();

            for (int i = 0; i < inputs.Count; i++)
            {
                EdgeInput input = inputs[i];
                if (!input.Curve.IsClosed)
                {
                    PmEndpointRef start = new PmEndpointRef(input.Id, PmEndpointSide.Start);
                    PmEndpointRef end = new PmEndpointRef(input.Id, PmEndpointSide.End);
                    endpointPositions.Add(start, input.Curve.StartPoint);
                    endpointPositions.Add(end, input.Curve.EndPoint);
                    parent.Add(start, start);
                    parent.Add(end, end);
                }
            }

            for (int i = 0; i < coincident.Count; i++)
            {
                PmCoincidentConstraint relation = coincident[i];
                if (!endpointPositions.ContainsKey(relation.First) || !endpointPositions.ContainsKey(relation.Second))
                    throw new InvalidOperationException("Coincident relation references a missing edge or an endpoint of a closed curve: "
                        + relation.First + " <-> " + relation.Second);
                Union(parent, relation.First, relation.Second);
            }

            Dictionary<PmEndpointRef, List<PmEndpointRef>> groups =
                new Dictionary<PmEndpointRef, List<PmEndpointRef>>();
            foreach (PmEndpointRef endpoint in parent.Keys)
            {
                PmEndpointRef root = Find(parent, endpoint);
                if (!groups.ContainsKey(root)) groups.Add(root, new List<PmEndpointRef>());
                groups[root].Add(endpoint);
            }

            List<PmTopoVertex2> vertices = new List<PmTopoVertex2>();
            Dictionary<PmEndpointRef, int> vertexIdByEndpoint = new Dictionary<PmEndpointRef, int>();
            int nextVertexId = 1;
            foreach (KeyValuePair<PmEndpointRef, List<PmEndpointRef>> group in groups)
            {
                group.Value.Sort(CompareEndpoint);
                PmTopoVertex2 vertex = new PmTopoVertex2(nextVertexId, group.Value, endpointPositions);
                vertices.Add(vertex);
                for (int j = 0; j < group.Value.Count; j++)
                    vertexIdByEndpoint.Add(group.Value[j], nextVertexId);

                if (vertex.MaximumEndpointDeviationMm > coordinateWarningToleranceMm)
                    globalDiagnostics.Add("Топологическая вершина " + nextVertexId
                        + " связана Coincident, но геометрический разброс концов составляет "
                        + vertex.MaximumEndpointDeviationMm.ToString("R", System.Globalization.CultureInfo.InvariantCulture)
                        + " мм. Геометрия не была автоматически перемещена.");
                nextVertexId++;
            }

            List<PmTopoEdge2> edges = new List<PmTopoEdge2>();
            Dictionary<int, PmTopoEdge2> edgeById = new Dictionary<int, PmTopoEdge2>();
            for (int i = 0; i < inputs.Count; i++)
            {
                EdgeInput input = inputs[i];
                int? startId = null, endId = null;
                if (!input.Curve.IsClosed)
                {
                    startId = vertexIdByEndpoint[new PmEndpointRef(input.Id, PmEndpointSide.Start)];
                    endId = vertexIdByEndpoint[new PmEndpointRef(input.Id, PmEndpointSide.End)];
                }
                PmTopoEdge2 edge = new PmTopoEdge2(input.Id, input.Curve, startId, endId);
                edges.Add(edge);
                edgeById.Add(edge.Id, edge);
            }

            List<PmWire2> wires = BuildWires(edges, globalDiagnostics);
            return new PmTopologyBuildResult2(vertices, edges, wires, globalDiagnostics);
        }

        private static List<PmWire2> BuildWires(List<PmTopoEdge2> edges, List<string> globalDiagnostics)
        {
            List<PmWire2> wires = new List<PmWire2>();
            Dictionary<int, List<PmTopoEdge2>> adjacency = new Dictionary<int, List<PmTopoEdge2>>();
            List<PmTopoEdge2> closedCurves = new List<PmTopoEdge2>();

            for (int i = 0; i < edges.Count; i++)
            {
                PmTopoEdge2 edge = edges[i];
                if (!edge.StartVertexId.HasValue || !edge.EndVertexId.HasValue)
                {
                    closedCurves.Add(edge);
                    continue;
                }
                AddAdjacency(adjacency, edge.StartVertexId.Value, edge);
                AddAdjacency(adjacency, edge.EndVertexId.Value, edge);
            }

            int wireId = 1;
            for (int i = 0; i < closedCurves.Count; i++)
            {
                wires.Add(new PmWire2(wireId++, PmWireKind.ClosedLoop,
                    new List<PmWireEdge2> { new PmWireEdge2(closedCurves[i], false) },
                    new List<string> { "Самозамкнутая аналитическая кривая." }));
            }

            HashSet<int> visitedEdges = new HashSet<int>();
            for (int i = 0; i < edges.Count; i++)
            {
                PmTopoEdge2 seed = edges[i];
                if (!seed.StartVertexId.HasValue || visitedEdges.Contains(seed.Id)) continue;

                HashSet<int> componentVertices = new HashSet<int>();
                HashSet<int> componentEdges = new HashSet<int>();
                Queue<int> queue = new Queue<int>();
                queue.Enqueue(seed.StartVertexId.Value);
                componentVertices.Add(seed.StartVertexId.Value);

                while (queue.Count > 0)
                {
                    int vertexId = queue.Dequeue();
                    List<PmTopoEdge2> incident = adjacency[vertexId];
                    for (int j = 0; j < incident.Count; j++)
                    {
                        PmTopoEdge2 e = incident[j];
                        componentEdges.Add(e.Id);
                        int other = e.StartVertexId.Value == vertexId
                            ? e.EndVertexId.Value : e.StartVertexId.Value;
                        if (componentVertices.Add(other)) queue.Enqueue(other);
                    }
                }

                bool hasBranch = false;
                int degreeOneCount = 0;
                foreach (int vertexId in componentVertices)
                {
                    int degree = adjacency[vertexId].Count;
                    if (degree > 2) hasBranch = true;
                    if (degree == 1) degreeOneCount++;
                }

                PmWireKind kind;
                if (hasBranch) kind = PmWireKind.BranchedNetwork;
                else if (degreeOneCount == 2) kind = PmWireKind.OpenChain;
                else if (degreeOneCount == 0) kind = PmWireKind.ClosedLoop;
                else kind = PmWireKind.Degenerate;

                List<PmWireEdge2> order = OrderComponent(componentEdges, componentVertices, adjacency, kind, visitedEdges);
                List<string> notes = new List<string>();
                if (kind == PmWireKind.BranchedNetwork)
                    notes.Add("В компоненте есть вершина степени больше двух; это сеть ветвления, а не простой контур.");
                else if (kind == PmWireKind.Degenerate)
                    notes.Add("Компонент не соответствует простой открытой цепи или замкнутому циклу.");
                else if (kind == PmWireKind.OpenChain)
                    notes.Add("Открытая цепь: ровно две вершины степени 1.");
                else
                    notes.Add("Замкнутый цикл: все вершины компонента имеют степень 2.");

                wires.Add(new PmWire2(wireId++, kind, order, notes));
            }

            return wires;
        }

        private static List<PmWireEdge2> OrderComponent(HashSet<int> componentEdges,
            HashSet<int> componentVertices, Dictionary<int, List<PmTopoEdge2>> adjacency,
            PmWireKind kind, HashSet<int> visitedEdges)
        {
            List<PmWireEdge2> result = new List<PmWireEdge2>();
            int startVertex = Int32.MaxValue;

            if (kind == PmWireKind.OpenChain)
            {
                foreach (int v in componentVertices)
                    if (adjacency[v].Count == 1 && v < startVertex) startVertex = v;
            }
            else
            {
                foreach (int v in componentVertices)
                    if (v < startVertex) startVertex = v;
            }

            int currentVertex = startVertex;
            int previousEdgeId = -1;
            while (true)
            {
                PmTopoEdge2 next = null;
                List<PmTopoEdge2> incident = adjacency[currentVertex];
                for (int i = 0; i < incident.Count; i++)
                {
                    PmTopoEdge2 candidate = incident[i];
                    if (candidate.Id == previousEdgeId || visitedEdges.Contains(candidate.Id)) continue;
                    if (next == null || candidate.Id < next.Id) next = candidate;
                }
                if (next == null) break;

                bool reversed = next.EndVertexId.Value == currentVertex;
                result.Add(new PmWireEdge2(next, reversed));
                visitedEdges.Add(next.Id);
                int nextVertex = reversed ? next.StartVertexId.Value : next.EndVertexId.Value;
                previousEdgeId = next.Id;
                currentVertex = nextVertex;

                if (kind == PmWireKind.ClosedLoop && currentVertex == startVertex) break;
            }

            // In a branched network or degenerate component, retain any edges not reached
            // by the deterministic walk rather than silently dropping them.
            foreach (int edgeId in componentEdges.OrderBy(x => x))
            {
                if (visitedEdges.Contains(edgeId)) continue;
                PmTopoEdge2 edge = null;
                foreach (List<PmTopoEdge2> list in adjacency.Values)
                {
                    edge = list.FirstOrDefault(x => x.Id == edgeId);
                    if (edge != null) break;
                }
                if (edge != null)
                {
                    result.Add(new PmWireEdge2(edge, false));
                    visitedEdges.Add(edgeId);
                }
            }
            return result;
        }

        private static void AddAdjacency(Dictionary<int, List<PmTopoEdge2>> adjacency, int vertexId, PmTopoEdge2 edge)
        {
            if (!adjacency.ContainsKey(vertexId)) adjacency.Add(vertexId, new List<PmTopoEdge2>());
            adjacency[vertexId].Add(edge);
        }

        private static PmEndpointRef Find(Dictionary<PmEndpointRef, PmEndpointRef> parent, PmEndpointRef item)
        {
            PmEndpointRef p = parent[item];
            if (!p.Equals(item)) parent[item] = Find(parent, p);
            return parent[item];
        }

        private static void Union(Dictionary<PmEndpointRef, PmEndpointRef> parent,
            PmEndpointRef a, PmEndpointRef b)
        {
            PmEndpointRef rootA = Find(parent, a);
            PmEndpointRef rootB = Find(parent, b);
            if (!rootA.Equals(rootB))
            {
                // Deterministic representative independent of relation import order.
                if (CompareEndpoint(rootA, rootB) <= 0) parent[rootB] = rootA;
                else parent[rootA] = rootB;
            }
        }

        private static int CompareEndpoint(PmEndpointRef a, PmEndpointRef b)
        {
            int byEdge = a.EdgeId.CompareTo(b.EdgeId);
            return byEdge != 0 ? byEdge : a.Side.CompareTo(b.Side);
        }
    }
}


// ============================================================================
// Pattern Mapper — Iteration 54: Parametric Constraint Solver
// Independent numerical solver. Does not mutate the legacy SOLIDWORKS bridge.
// ============================================================================
namespace MyPatternMapper.Geometry
{
    using System;
    using System.Collections.Generic;

    public enum PmConstraintKind2
    {
        Coincident,
        Horizontal,
        Vertical,
        Parallel,
        Perpendicular,
        FixedPoint,
        Distance,
        LineLength,
        Angle,
        Radius,
        TangentLineCircle
    }

    public sealed class PmSolverPoint2
    {
        public int Id { get; private set; }
        public double X { get; internal set; }
        public double Y { get; internal set; }

        internal PmSolverPoint2(int id, double x, double y)
        {
            PmNumeric.RequireFinite(x, "x");
            PmNumeric.RequireFinite(y, "y");
            Id = id; X = x; Y = y;
        }

        public PmPoint2 ToPoint()
        {
            return new PmPoint2(X, Y);
        }
    }

    public sealed class PmSolverLine2
    {
        public int Id { get; private set; }
        public PmSolverPoint2 Start { get; private set; }
        public PmSolverPoint2 End { get; private set; }

        internal PmSolverLine2(int id, PmSolverPoint2 start, PmSolverPoint2 end)
        {
            Id = id; Start = start; End = end;
        }

        public double Length
        {
            get
            {
                double dx = End.X - Start.X, dy = End.Y - Start.Y;
                return Math.Sqrt(dx * dx + dy * dy);
            }
        }
    }

    public sealed class PmSolverCircle2
    {
        public int Id { get; private set; }
        public PmSolverPoint2 Center { get; private set; }
        public double Radius { get; internal set; }

        internal PmSolverCircle2(int id, PmSolverPoint2 center, double radius)
        {
            if (radius <= PmTolerance.Default.Linear)
                throw new ArgumentOutOfRangeException("radius");
            PmNumeric.RequireFinite(radius, "radius");
            Id = id; Center = center; Radius = radius;
        }
    }

    /// <summary>
    /// A constraint record. Use the factory methods to create valid constraints.
    /// Distances and radii are in millimetres; angles are in radians.
    /// </summary>
    public sealed class PmConstraint2
    {
        public int Id { get; internal set; }
        public PmConstraintKind2 Kind { get; private set; }
        public int A { get; private set; }
        public int B { get; private set; }
        public double Target { get; private set; }
        public double TargetX { get; private set; }
        public double TargetY { get; private set; }
        public double Weight { get; private set; }
        public string SourceTag { get; private set; }

        private PmConstraint2(PmConstraintKind2 kind, int a, int b,
            double target, double targetX, double targetY, double weight, string sourceTag)
        {
            if (a <= 0) throw new ArgumentOutOfRangeException("a");
            if (b < 0) throw new ArgumentOutOfRangeException("b");
            if (weight <= 0.0 || Double.IsNaN(weight) || Double.IsInfinity(weight))
                throw new ArgumentOutOfRangeException("weight");
            PmNumeric.RequireFinite(target, "target");
            PmNumeric.RequireFinite(targetX, "targetX");
            PmNumeric.RequireFinite(targetY, "targetY");
            Kind = kind; A = a; B = b; Target = target;
            TargetX = targetX; TargetY = targetY; Weight = weight;
            SourceTag = sourceTag ?? String.Empty;
        }

        private static PmConstraint2 Make(PmConstraintKind2 kind, int a, int b,
            double target, double tx, double ty, double weight, string tag)
        {
            return new PmConstraint2(kind, a, b, target, tx, ty, weight, tag);
        }

        public static PmConstraint2 Coincident(int pointA, int pointB, double weight, string tag)
        { return Make(PmConstraintKind2.Coincident, pointA, pointB, 0, 0, 0, weight, tag); }

        public static PmConstraint2 Horizontal(int lineId, double weight, string tag)
        { return Make(PmConstraintKind2.Horizontal, lineId, 0, 0, 0, 0, weight, tag); }

        public static PmConstraint2 Vertical(int lineId, double weight, string tag)
        { return Make(PmConstraintKind2.Vertical, lineId, 0, 0, 0, 0, weight, tag); }

        public static PmConstraint2 Parallel(int lineA, int lineB, double weight, string tag)
        { return Make(PmConstraintKind2.Parallel, lineA, lineB, 0, 0, 0, weight, tag); }

        public static PmConstraint2 Perpendicular(int lineA, int lineB, double weight, string tag)
        { return Make(PmConstraintKind2.Perpendicular, lineA, lineB, 0, 0, 0, weight, tag); }

        public static PmConstraint2 FixedPoint(int pointId, double x, double y, double weight, string tag)
        { return Make(PmConstraintKind2.FixedPoint, pointId, 0, 0, x, y, weight, tag); }

        public static PmConstraint2 Distance(int pointA, int pointB, double distanceMm, double weight, string tag)
        { return Make(PmConstraintKind2.Distance, pointA, pointB, distanceMm, 0, 0, weight, tag); }

        public static PmConstraint2 LineLength(int lineId, double lengthMm, double weight, string tag)
        { return Make(PmConstraintKind2.LineLength, lineId, 0, lengthMm, 0, 0, weight, tag); }

        public static PmConstraint2 Angle(int lineA, int lineB, double angleRadians, double weight, string tag)
        { return Make(PmConstraintKind2.Angle, lineA, lineB, angleRadians, 0, 0, weight, tag); }

        public static PmConstraint2 Radius(int circleId, double radiusMm, double weight, string tag)
        { return Make(PmConstraintKind2.Radius, circleId, 0, radiusMm, 0, 0, weight, tag); }

        public static PmConstraint2 TangentLineCircle(int lineId, int circleId, double weight, string tag)
        { return Make(PmConstraintKind2.TangentLineCircle, lineId, circleId, 0, 0, 0, weight, tag); }
    }

    public sealed class PmConstraintModel2
    {
        private readonly List<PmSolverPoint2> points = new List<PmSolverPoint2>();
        private readonly List<PmSolverLine2> lines = new List<PmSolverLine2>();
        private readonly List<PmSolverCircle2> circles = new List<PmSolverCircle2>();
        private readonly List<PmConstraint2> constraints = new List<PmConstraint2>();
        private int nextPointId = 1, nextLineId = 1, nextCircleId = 1, nextConstraintId = 1;

        public IList<PmSolverPoint2> Points { get { return points.AsReadOnly(); } }
        public IList<PmSolverLine2> Lines { get { return lines.AsReadOnly(); } }
        public IList<PmSolverCircle2> Circles { get { return circles.AsReadOnly(); } }
        public IList<PmConstraint2> Constraints { get { return constraints.AsReadOnly(); } }

        public PmSolverPoint2 AddPoint(double x, double y)
        {
            PmSolverPoint2 p = new PmSolverPoint2(nextPointId++, x, y);
            points.Add(p); return p;
        }

        public PmSolverLine2 AddLine(PmSolverPoint2 start, PmSolverPoint2 end)
        {
            RequirePoint(start); RequirePoint(end);
            if (start.Id == end.Id) throw new ArgumentException("Линия требует две разные точки.");
            PmSolverLine2 line = new PmSolverLine2(nextLineId++, start, end);
            lines.Add(line); return line;
        }

        public PmSolverCircle2 AddCircle(PmSolverPoint2 center, double radius)
        {
            RequirePoint(center);
            PmSolverCircle2 circle = new PmSolverCircle2(nextCircleId++, center, radius);
            circles.Add(circle); return circle;
        }

        public void AddConstraint(PmConstraint2 constraint)
        {
            if (constraint == null) throw new ArgumentNullException("constraint");
            ValidateConstraintReferences(constraint);
            constraint.Id = nextConstraintId++;
            constraints.Add(constraint);
        }

        public PmSolverPoint2 GetPoint(int id) { return FindById(points, id, "point"); }
        public PmSolverLine2 GetLine(int id) { return FindById(lines, id, "line"); }
        public PmSolverCircle2 GetCircle(int id) { return FindById(circles, id, "circle"); }

        private void RequirePoint(PmSolverPoint2 point)
        {
            if (point == null || !points.Contains(point))
                throw new ArgumentException("Точка не принадлежит этой модели.");
        }

        private T FindById<T>(List<T> items, int id, string kind) where T : class
        {
            for (int i = 0; i < items.Count; i++)
            {
                object obj = items[i];
                int itemId = (int)obj.GetType().GetProperty("Id").GetValue(obj, null);
                if (itemId == id) return items[i];
            }
            throw new ArgumentException("Не найдена сущность " + kind + " с ID " + id + ".");
        }

        private void ValidateConstraintReferences(PmConstraint2 c)
        {
            switch (c.Kind)
            {
                case PmConstraintKind2.Coincident:
                case PmConstraintKind2.Distance:
                    GetPoint(c.A); GetPoint(c.B); break;
                case PmConstraintKind2.FixedPoint:
                    GetPoint(c.A); break;
                case PmConstraintKind2.Horizontal:
                case PmConstraintKind2.Vertical:
                case PmConstraintKind2.LineLength:
                    GetLine(c.A); break;
                case PmConstraintKind2.Parallel:
                case PmConstraintKind2.Perpendicular:
                case PmConstraintKind2.Angle:
                    GetLine(c.A); GetLine(c.B); break;
                case PmConstraintKind2.Radius:
                    GetCircle(c.A); break;
                case PmConstraintKind2.TangentLineCircle:
                    GetLine(c.A); GetCircle(c.B); break;
                default:
                    throw new ArgumentOutOfRangeException("constraint.Kind");
            }

            if ((c.Kind == PmConstraintKind2.Distance || c.Kind == PmConstraintKind2.LineLength ||
                 c.Kind == PmConstraintKind2.Radius) && c.Target < 0.0)
                throw new ArgumentOutOfRangeException("constraint.Target");
        }
    }

    public enum PmSolveStatus2
    {
        Converged,
        MaxIterations,
        SingularOrUnderconstrained,
        InvalidModel
    }

    public sealed class PmSolveResult2
    {
        public PmSolveStatus2 Status { get; internal set; }
        public int Iterations { get; internal set; }
        public double InitialResidualNorm { get; internal set; }
        public double FinalResidualNorm { get; internal set; }
        public string Message { get; internal set; }
        public bool Converged { get { return Status == PmSolveStatus2.Converged; } }
    }

    /// <summary>
    /// Damped least-squares (Levenberg-Marquardt) solver with finite-difference Jacobian.
    /// The solver updates only point coordinates and circle radii in PmConstraintModel2.
    /// </summary>
    public sealed class PmConstraintSolver2
    {
        public int MaximumIterations { get; set; }
        public double ResidualTolerance { get; set; }
        public double VariableStep { get; set; }
        public double InitialDamping { get; set; }

        public PmConstraintSolver2()
        {
            MaximumIterations = 100;
            ResidualTolerance = 1e-8;
            VariableStep = 1e-6;
            InitialDamping = 1e-3;
        }

        private sealed class VariableRef
        {
            public PmSolverPoint2 Point;
            public PmSolverCircle2 Circle;
            public bool IsY;
        }

        public PmSolveResult2 Solve(PmConstraintModel2 model)
        {
            if (model == null) throw new ArgumentNullException("model");
            if (MaximumIterations < 1) throw new InvalidOperationException("MaximumIterations должен быть больше нуля.");

            List<VariableRef> variables = BuildVariables(model);
            double[] x = ReadVariables(variables);
            double[] residual = EvaluateResiduals(model);
            double initialNorm = Norm(residual);
            double currentNorm = initialNorm;
            double lambda = InitialDamping;

            PmSolveResult2 result = new PmSolveResult2();
            result.InitialResidualNorm = initialNorm;

            if (residual.Length == 0 || currentNorm <= ResidualTolerance)
            {
                result.Status = PmSolveStatus2.Converged;
                result.FinalResidualNorm = currentNorm;
                result.Message = "Нет невыполненных ограничений.";
                return result;
            }

            for (int iteration = 0; iteration < MaximumIterations; iteration++)
            {
                double[,] jacobian = BuildJacobian(model, variables, x, residual);
                double[,] normal = new double[variables.Count, variables.Count];
                double[] gradient = new double[variables.Count];

                for (int r = 0; r < residual.Length; r++)
                    for (int i = 0; i < variables.Count; i++)
                    {
                        double ji = jacobian[r, i];
                        gradient[i] += ji * residual[r];
                        for (int j = 0; j < variables.Count; j++)
                            normal[i, j] += ji * jacobian[r, j];
                    }

                for (int i = 0; i < variables.Count; i++)
                    normal[i, i] += lambda * (normal[i, i] + 1.0);

                double[] delta;
                if (!SolveLinearSystem(normal, Negate(gradient), out delta))
                {
                    result.Status = PmSolveStatus2.SingularOrUnderconstrained;
                    result.Iterations = iteration;
                    result.FinalResidualNorm = currentNorm;
                    result.Message = "Система вырождена или недостаточно ограничена. Добавьте фиксацию или дополнительные ограничения.";
                    WriteVariables(variables, x);
                    return result;
                }

                double[] candidate = Add(x, delta);
                WriteVariables(variables, candidate);
                double[] candidateResidual = EvaluateResiduals(model);
                double candidateNorm = Norm(candidateResidual);

                if (candidateNorm < currentNorm)
                {
                    x = candidate;
                    residual = candidateResidual;
                    currentNorm = candidateNorm;
                    lambda = Math.Max(lambda / 3.0, 1e-12);

                    if (currentNorm <= ResidualTolerance)
                    {
                        result.Status = PmSolveStatus2.Converged;
                        result.Iterations = iteration + 1;
                        result.FinalResidualNorm = currentNorm;
                        result.Message = "Ограничения решены с заданной точностью.";
                        return result;
                    }
                }
                else
                {
                    WriteVariables(variables, x);
                    lambda = Math.Min(lambda * 10.0, 1e12);
                    if (lambda >= 1e12) break;
                }
            }

            WriteVariables(variables, x);
            result.Status = currentNorm <= ResidualTolerance
                ? PmSolveStatus2.Converged : PmSolveStatus2.MaxIterations;
            result.Iterations = MaximumIterations;
            result.FinalResidualNorm = currentNorm;
            result.Message = result.Converged
                ? "Ограничения решены."
                : "Достигнут предел итераций. Геометрия сохранена в последнем найденном состоянии.";
            return result;
        }

        private List<VariableRef> BuildVariables(PmConstraintModel2 model)
        {
            List<VariableRef> vars = new List<VariableRef>();
            for (int i = 0; i < model.Points.Count; i++)
            {
                vars.Add(new VariableRef { Point = model.Points[i], IsY = false });
                vars.Add(new VariableRef { Point = model.Points[i], IsY = true });
            }
            for (int i = 0; i < model.Circles.Count; i++)
                vars.Add(new VariableRef { Circle = model.Circles[i] });
            return vars;
        }

        private double[] ReadVariables(List<VariableRef> vars)
        {
            double[] values = new double[vars.Count];
            for (int i = 0; i < vars.Count; i++)
                values[i] = vars[i].Point != null
                    ? (vars[i].IsY ? vars[i].Point.Y : vars[i].Point.X)
                    : vars[i].Circle.Radius;
            return values;
        }

        private void WriteVariables(List<VariableRef> vars, double[] values)
        {
            for (int i = 0; i < vars.Count; i++)
            {
                if (vars[i].Point != null)
                {
                    if (vars[i].IsY) vars[i].Point.Y = values[i];
                    else vars[i].Point.X = values[i];
                }
                else
                {
                    // A radius is constrained to remain positive.
                    vars[i].Circle.Radius = Math.Max(PmTolerance.Default.Linear, values[i]);
                }
            }
        }

        private double[] EvaluateResiduals(PmConstraintModel2 model)
        {
            List<double> r = new List<double>();
            for (int i = 0; i < model.Constraints.Count; i++)
            {
                PmConstraint2 c = model.Constraints[i];
                double w = Math.Sqrt(c.Weight);
                PmSolverPoint2 p1, p2;
                PmSolverLine2 l1, l2;
                PmSolverCircle2 circle;
                switch (c.Kind)
                {
                    case PmConstraintKind2.Coincident:
                        p1 = model.GetPoint(c.A); p2 = model.GetPoint(c.B);
                        r.Add((p1.X - p2.X) * w); r.Add((p1.Y - p2.Y) * w);
                        break;
                    case PmConstraintKind2.Horizontal:
                        l1 = model.GetLine(c.A); r.Add((l1.End.Y - l1.Start.Y) * w); break;
                    case PmConstraintKind2.Vertical:
                        l1 = model.GetLine(c.A); r.Add((l1.End.X - l1.Start.X) * w); break;
                    case PmConstraintKind2.Parallel:
                        l1 = model.GetLine(c.A); l2 = model.GetLine(c.B);
                        r.Add(CrossNormalized(Direction(l1), Direction(l2)) * w); break;
                    case PmConstraintKind2.Perpendicular:
                        l1 = model.GetLine(c.A); l2 = model.GetLine(c.B);
                        r.Add(DotNormalized(Direction(l1), Direction(l2)) * w); break;
                    case PmConstraintKind2.FixedPoint:
                        p1 = model.GetPoint(c.A);
                        r.Add((p1.X - c.TargetX) * w); r.Add((p1.Y - c.TargetY) * w);
                        break;
                    case PmConstraintKind2.Distance:
                        p1 = model.GetPoint(c.A); p2 = model.GetPoint(c.B);
                        r.Add((Distance(p1, p2) - c.Target) * w); break;
                    case PmConstraintKind2.LineLength:
                        l1 = model.GetLine(c.A); r.Add((l1.Length - c.Target) * w); break;
                    case PmConstraintKind2.Angle:
                        l1 = model.GetLine(c.A); l2 = model.GetLine(c.B);
                        r.Add(WrapAngle(SignedAngle(Direction(l1), Direction(l2)) - c.Target) * w); break;
                    case PmConstraintKind2.Radius:
                        circle = model.GetCircle(c.A); r.Add((circle.Radius - c.Target) * w); break;
                    case PmConstraintKind2.TangentLineCircle:
                        l1 = model.GetLine(c.A); circle = model.GetCircle(c.B);
                        r.Add((DistancePointToLine(circle.Center, l1) - circle.Radius) * w); break;
                }
            }
            return r.ToArray();
        }

        private double[,] BuildJacobian(PmConstraintModel2 model, List<VariableRef> vars,
            double[] x, double[] baseResidual)
        {
            double[,] j = new double[baseResidual.Length, vars.Count];
            for (int col = 0; col < vars.Count; col++)
            {
                double h = VariableStep * Math.Max(1.0, Math.Abs(x[col]));
                double[] shifted = (double[])x.Clone();
                shifted[col] += h;
                WriteVariables(vars, shifted);
                double[] shiftedResidual = EvaluateResiduals(model);
                WriteVariables(vars, x);
                for (int row = 0; row < baseResidual.Length; row++)
                    j[row, col] = (shiftedResidual[row] - baseResidual[row]) / h;
            }
            return j;
        }

        private static PmVector2 Direction(PmSolverLine2 line)
        {
            return new PmVector2(line.End.X - line.Start.X, line.End.Y - line.Start.Y);
        }

        private static double CrossNormalized(PmVector2 a, PmVector2 b)
        {
            double denom = a.Length * b.Length;
            if (denom <= 1e-14) return 0.0;
            return PmVector2.Cross(a, b) / denom;
        }

        private static double DotNormalized(PmVector2 a, PmVector2 b)
        {
            double denom = a.Length * b.Length;
            if (denom <= 1e-14) return 0.0;
            return PmVector2.Dot(a, b) / denom;
        }

        private static double SignedAngle(PmVector2 a, PmVector2 b)
        {
            return Math.Atan2(PmVector2.Cross(a, b), PmVector2.Dot(a, b));
        }

        private static double WrapAngle(double angle)
        {
            while (angle > Math.PI) angle -= 2.0 * Math.PI;
            while (angle < -Math.PI) angle += 2.0 * Math.PI;
            return angle;
        }

        private static double Distance(PmSolverPoint2 a, PmSolverPoint2 b)
        {
            double dx = a.X - b.X, dy = a.Y - b.Y;
            return Math.Sqrt(dx * dx + dy * dy);
        }

        private static double DistancePointToLine(PmSolverPoint2 point, PmSolverLine2 line)
        {
            double dx = line.End.X - line.Start.X, dy = line.End.Y - line.Start.Y;
            double length = Math.Sqrt(dx * dx + dy * dy);
            if (length <= 1e-14) return Distance(point, line.Start);
            return Math.Abs(dx * (line.Start.Y - point.Y) - (line.Start.X - point.X) * dy) / length;
        }

        private static double Norm(double[] v)
        {
            double sum = 0.0;
            for (int i = 0; i < v.Length; i++) sum += v[i] * v[i];
            return Math.Sqrt(sum);
        }

        private static double[] Negate(double[] v)
        {
            double[] result = new double[v.Length];
            for (int i = 0; i < v.Length; i++) result[i] = -v[i];
            return result;
        }

        private static double[] Add(double[] a, double[] b)
        {
            double[] result = new double[a.Length];
            for (int i = 0; i < a.Length; i++) result[i] = a[i] + b[i];
            return result;
        }

        private static bool SolveLinearSystem(double[,] a, double[] b, out double[] x)
        {
            int n = b.Length;
            x = new double[n];
            double[,] m = new double[n, n + 1];
            for (int i = 0; i < n; i++)
            {
                for (int j = 0; j < n; j++) m[i, j] = a[i, j];
                m[i, n] = b[i];
            }

            for (int col = 0; col < n; col++)
            {
                int pivot = col;
                double max = Math.Abs(m[col, col]);
                for (int row = col + 1; row < n; row++)
                    if (Math.Abs(m[row, col]) > max)
                    { max = Math.Abs(m[row, col]); pivot = row; }

                if (max < 1e-18) return false;
                if (pivot != col)
                    for (int j = col; j <= n; j++)
                    {
                        double temp = m[col, j]; m[col, j] = m[pivot, j]; m[pivot, j] = temp;
                    }

                double divisor = m[col, col];
                for (int j = col; j <= n; j++) m[col, j] /= divisor;

                for (int row = 0; row < n; row++)
                {
                    if (row == col) continue;
                    double factor = m[row, col];
                    for (int j = col; j <= n; j++) m[row, j] -= factor * m[col, j];
                }
            }

            for (int i = 0; i < n; i++) x[i] = m[i, n];
            return true;
        }
    }
}


// ============================================================================
// Pattern Mapper — Iteration 55: Viewport and analytic-curve rendering engine
// Rendering tessellation is screen-only. It never modifies stored geometry.
// ============================================================================
namespace MyPatternMapper.Geometry
{
    using System;
    using System.Collections.Generic;
    using System.Drawing;
    using System.Drawing.Drawing2D;
    using System.Globalization;

    public struct PmScreenPoint2
    {
        public readonly float X;
        public readonly float Y;

        public PmScreenPoint2(float x, float y)
        {
            X = x; Y = y;
        }
    }

    public struct PmWorldBounds2
    {
        public readonly double MinX;
        public readonly double MinY;
        public readonly double MaxX;
        public readonly double MaxY;

        public PmWorldBounds2(double minX, double minY, double maxX, double maxY)
        {
            if (maxX < minX || maxY < minY)
                throw new ArgumentException("Некорректные границы области.");
            MinX = minX; MinY = minY; MaxX = maxX; MaxY = maxY;
        }

        public double Width { get { return MaxX - MinX; } }
        public double Height { get { return MaxY - MinY; } }
        public PmPoint2 Center { get { return new PmPoint2((MinX + MaxX) * 0.5, (MinY + MaxY) * 0.5); } }
    }

    /// <summary>
    /// Viewport transform. World coordinates are millimetres, screen coordinates are pixels.
    /// Positive world Y points upward; positive screen Y points downward.
    /// </summary>
    public sealed class PmSketchViewport2
    {
        private double pixelsPerMillimetre;
        private double panX;
        private double panY;

        public double PixelsPerMillimetre { get { return pixelsPerMillimetre; } }
        public double PanX { get { return panX; } }
        public double PanY { get { return panY; } }
        public double MinimumPixelsPerMillimetre { get; set; }
        public double MaximumPixelsPerMillimetre { get; set; }

        public PmSketchViewport2()
        {
            MinimumPixelsPerMillimetre = 0.01;
            MaximumPixelsPerMillimetre = 100000.0;
            pixelsPerMillimetre = 5.0;
            panX = 0.0;
            panY = 0.0;
        }

        public PmScreenPoint2 WorldToScreen(PmPoint2 point, float width, float height)
        {
            double sx = width * 0.5 + panX + point.X * pixelsPerMillimetre;
            double sy = height * 0.5 + panY - point.Y * pixelsPerMillimetre;
            return new PmScreenPoint2((float)sx, (float)sy);
        }

        public PmPoint2 ScreenToWorld(float x, float y, float width, float height)
        {
            double wx = (x - width * 0.5 - panX) / pixelsPerMillimetre;
            double wy = -(y - height * 0.5 - panY) / pixelsPerMillimetre;
            return new PmPoint2(wx, wy);
        }

        public void PanByPixels(double dx, double dy)
        {
            PmNumeric.RequireFinite(dx, "dx");
            PmNumeric.RequireFinite(dy, "dy");
            panX += dx;
            panY += dy;
        }

        /// <summary>Zoom around a screen anchor while keeping the world point under it fixed.</summary>
        public void ZoomAt(float screenX, float screenY, float width, float height, double zoomFactor)
        {
            if (zoomFactor <= 0.0 || Double.IsNaN(zoomFactor) || Double.IsInfinity(zoomFactor))
                throw new ArgumentOutOfRangeException("zoomFactor");

            PmPoint2 anchor = ScreenToWorld(screenX, screenY, width, height);
            double next = pixelsPerMillimetre * zoomFactor;
            if (next < MinimumPixelsPerMillimetre) next = MinimumPixelsPerMillimetre;
            if (next > MaximumPixelsPerMillimetre) next = MaximumPixelsPerMillimetre;
            pixelsPerMillimetre = next;

            double sxWithoutPan = width * 0.5 + anchor.X * pixelsPerMillimetre;
            double syWithoutPan = height * 0.5 - anchor.Y * pixelsPerMillimetre;
            panX = screenX - sxWithoutPan;
            panY = screenY - syWithoutPan;
        }

        public void SetScale(double newPixelsPerMillimetre)
        {
            PmNumeric.RequireFinite(newPixelsPerMillimetre, "newPixelsPerMillimetre");
            if (newPixelsPerMillimetre <= 0.0) throw new ArgumentOutOfRangeException("newPixelsPerMillimetre");
            pixelsPerMillimetre = Math.Max(MinimumPixelsPerMillimetre,
                Math.Min(MaximumPixelsPerMillimetre, newPixelsPerMillimetre));
        }

        public void Reset()
        {
            pixelsPerMillimetre = 5.0;
            panX = 0.0;
            panY = 0.0;
        }

        public void FitBounds(PmWorldBounds2 bounds, float width, float height, float marginPixels)
        {
            if (width <= 0 || height <= 0) return;
            double usableWidth = Math.Max(1.0, width - marginPixels * 2.0);
            double usableHeight = Math.Max(1.0, height - marginPixels * 2.0);
            double sx = bounds.Width <= 1e-12 ? Double.PositiveInfinity : usableWidth / bounds.Width;
            double sy = bounds.Height <= 1e-12 ? Double.PositiveInfinity : usableHeight / bounds.Height;
            double scale = Math.Min(sx, sy);
            if (Double.IsInfinity(scale) || Double.IsNaN(scale)) scale = 5.0;
            SetScale(scale);
            panX = 0.0;
            panY = 0.0;
            PmPoint2 center = bounds.Center;
            panX = -center.X * pixelsPerMillimetre;
            panY = center.Y * pixelsPerMillimetre;
        }
    }

    public sealed class PmRenderOptions2
    {
        public bool DrawGrid { get; set; }
        public bool DrawAxes { get; set; }
        public bool DrawRuler { get; set; }
        public bool DrawOrigin { get; set; }
        public float CurveTolerancePixels { get; set; }
        public float MaximumSegmentPixels { get; set; }
        public int MaximumSubdivisionDepth { get; set; }
        public Color BackgroundColor { get; set; }
        public Color GridColor { get; set; }
        public Color AxisColor { get; set; }
        public Color CurveColor { get; set; }
        public Color OriginColor { get; set; }
        public Color RulerBackgroundColor { get; set; }
        public Color RulerTextColor { get; set; }

        public PmRenderOptions2()
        {
            DrawGrid = true;
            DrawAxes = true;
            DrawRuler = true;
            DrawOrigin = true;
            CurveTolerancePixels = 0.35f;
            MaximumSegmentPixels = 48.0f;
            MaximumSubdivisionDepth = 16;
            BackgroundColor = Color.FromArgb(30, 32, 36);
            GridColor = Color.FromArgb(58, 62, 69);
            AxisColor = Color.FromArgb(125, 132, 143);
            CurveColor = Color.FromArgb(245, 190, 65);
            OriginColor = Color.FromArgb(245, 100, 90);
            RulerBackgroundColor = Color.FromArgb(43, 46, 52);
            RulerTextColor = Color.FromArgb(225, 228, 233);
        }
    }

    /// <summary>
    /// GDI+ renderer for the new analytic geometry model.
    /// Curves are adaptively sampled only for raster display; model data remains analytic.
    /// </summary>
    public sealed class PmSketchRenderer2
    {
        private readonly PmSketchViewport2 viewport;
        private readonly PmRenderOptions2 options;

        public PmSketchViewport2 Viewport { get { return viewport; } }
        public PmRenderOptions2 Options { get { return options; } }

        public PmSketchRenderer2(PmSketchViewport2 viewport, PmRenderOptions2 options)
        {
            if (viewport == null) throw new ArgumentNullException("viewport");
            if (options == null) throw new ArgumentNullException("options");
            this.viewport = viewport;
            this.options = options;
        }

        public void Render(Graphics graphics, IList<IPmCurve2> curves, Rectangle viewportBounds)
        {
            if (graphics == null) throw new ArgumentNullException("graphics");
            if (curves == null) throw new ArgumentNullException("curves");
            if (viewportBounds.Width <= 0 || viewportBounds.Height <= 0) return;

            GraphicsState state = graphics.Save();
            try
            {
                graphics.SetClip(viewportBounds);
                graphics.TranslateTransform(viewportBounds.Left, viewportBounds.Top);
                Rectangle localBounds = new Rectangle(0, 0, viewportBounds.Width, viewportBounds.Height);
                graphics.SmoothingMode = SmoothingMode.AntiAlias;

                using (Brush background = new SolidBrush(options.BackgroundColor))
                    graphics.FillRectangle(background, localBounds);

                if (options.DrawGrid) DrawGrid(graphics, localBounds);
                if (options.DrawAxes) DrawAxes(graphics, localBounds);
                if (options.DrawOrigin) DrawOrigin(graphics, localBounds);

                using (Pen curvePen = new Pen(options.CurveColor, 1.7f))
                {
                    for (int i = 0; i < curves.Count; i++)
                    {
                        if (curves[i] == null) continue;
                        DrawCurve(graphics, curvePen, curves[i], localBounds);
                    }
                }

                if (options.DrawRuler) DrawRuler(graphics, localBounds);
            }
            finally
            {
                graphics.Restore(state);
            }
        }

        private void DrawGrid(Graphics g, Rectangle bounds)
        {
            double step = NiceGridStep(70.0 / viewport.PixelsPerMillimetre);
            if (step <= 0.0 || Double.IsInfinity(step)) return;

            PmPoint2 lowerLeft = viewport.ScreenToWorld(bounds.Left, bounds.Bottom, bounds.Width, bounds.Height);
            PmPoint2 upperRight = viewport.ScreenToWorld(bounds.Right, bounds.Top, bounds.Width, bounds.Height);

            double firstX = Math.Ceiling(lowerLeft.X / step) * step;
            double lastX = upperRight.X;
            double firstY = Math.Ceiling(lowerLeft.Y / step) * step;
            double lastY = upperRight.Y;

            using (Pen gridPen = new Pen(options.GridColor, 1.0f))
            using (Pen majorPen = new Pen(Color.FromArgb(78, 83, 91), 1.0f))
            {
                int count = 0;
                for (double x = firstX; x <= lastX && count < 2000; x += step, count++)
                {
                    PmScreenPoint2 a = viewport.WorldToScreen(new PmPoint2(x, lowerLeft.Y), bounds.Width, bounds.Height);
                    PmScreenPoint2 b = viewport.WorldToScreen(new PmPoint2(x, upperRight.Y), bounds.Width, bounds.Height);
                    bool major = IsMultiple(x / step, 5.0);
                    g.DrawLine(major ? majorPen : gridPen, a.X, bounds.Top, b.X, bounds.Bottom);
                }

                count = 0;
                for (double y = firstY; y <= lastY && count < 2000; y += step, count++)
                {
                    PmScreenPoint2 a = viewport.WorldToScreen(new PmPoint2(lowerLeft.X, y), bounds.Width, bounds.Height);
                    PmScreenPoint2 b = viewport.WorldToScreen(new PmPoint2(upperRight.X, y), bounds.Width, bounds.Height);
                    bool major = IsMultiple(y / step, 5.0);
                    g.DrawLine(major ? majorPen : gridPen, bounds.Left, a.Y, bounds.Right, b.Y);
                }
            }
        }

        private void DrawAxes(Graphics g, Rectangle bounds)
        {
            using (Pen axisPen = new Pen(options.AxisColor, 1.2f))
            {
                PmScreenPoint2 origin = viewport.WorldToScreen(new PmPoint2(0, 0), bounds.Width, bounds.Height);
                if (origin.X >= bounds.Left && origin.X <= bounds.Right)
                    g.DrawLine(axisPen, origin.X, bounds.Top, origin.X, bounds.Bottom);
                if (origin.Y >= bounds.Top && origin.Y <= bounds.Bottom)
                    g.DrawLine(axisPen, bounds.Left, origin.Y, bounds.Right, origin.Y);
            }
        }

        private void DrawOrigin(Graphics g, Rectangle bounds)
        {
            PmScreenPoint2 origin = viewport.WorldToScreen(new PmPoint2(0, 0), bounds.Width, bounds.Height);
            if (origin.X < bounds.Left - 8 || origin.X > bounds.Right + 8 ||
                origin.Y < bounds.Top - 8 || origin.Y > bounds.Bottom + 8) return;
            using (Pen pen = new Pen(options.OriginColor, 1.5f))
            {
                g.DrawEllipse(pen, origin.X - 4, origin.Y - 4, 8, 8);
                g.DrawLine(pen, origin.X - 7, origin.Y, origin.X + 7, origin.Y);
                g.DrawLine(pen, origin.X, origin.Y - 7, origin.X, origin.Y + 7);
            }
        }

        private void DrawCurve(Graphics g, Pen pen, IPmCurve2 curve, Rectangle bounds)
        {
            List<PointF> points = new List<PointF>();
            PmPoint2 first = curve.PointAt(0.0);
            PmPoint2 last = curve.PointAt(1.0);
            PmScreenPoint2 firstScreen = viewport.WorldToScreen(first, bounds.Width, bounds.Height);
            PmScreenPoint2 lastScreen = viewport.WorldToScreen(last, bounds.Width, bounds.Height);
            points.Add(new PointF(firstScreen.X, firstScreen.Y));

            Subdivide(curve, 0.0, first, 1.0, last, firstScreen, lastScreen,
                0, bounds, points);

            if (curve.IsClosed && points.Count > 2)
                points[points.Count - 1] = points[0];

            if (points.Count >= 2)
                g.DrawLines(pen, points.ToArray());
        }

        private void Subdivide(IPmCurve2 curve, double t0, PmPoint2 p0,
            double t1, PmPoint2 p1, PmScreenPoint2 s0, PmScreenPoint2 s1,
            int depth, Rectangle bounds, List<PointF> output)
        {
            double tm = (t0 + t1) * 0.5;
            PmPoint2 pm = curve.PointAt(tm);
            PmScreenPoint2 sm = viewport.WorldToScreen(pm, bounds.Width, bounds.Height);

            double tq1 = (t0 * 3.0 + t1) * 0.25;
            double tq3 = (t0 + t1 * 3.0) * 0.25;
            PmScreenPoint2 sq1 = viewport.WorldToScreen(curve.PointAt(tq1), bounds.Width, bounds.Height);
            PmScreenPoint2 sq3 = viewport.WorldToScreen(curve.PointAt(tq3), bounds.Width, bounds.Height);

            double deviation = Math.Max(
                DistancePointToSegment(sm.X, sm.Y, s0.X, s0.Y, s1.X, s1.Y),
                Math.Max(
                    DistancePointToSegment(sq1.X, sq1.Y, s0.X, s0.Y, s1.X, s1.Y),
                    DistancePointToSegment(sq3.X, sq3.Y, s0.X, s0.Y, s1.X, s1.Y)));

            double chordLength = Distance(s0.X, s0.Y, s1.X, s1.Y);
            bool split = depth < options.MaximumSubdivisionDepth &&
                (deviation > options.CurveTolerancePixels || chordLength > options.MaximumSegmentPixels);

            if (split)
            {
                Subdivide(curve, t0, p0, tm, pm, s0, sm, depth + 1, bounds, output);
                Subdivide(curve, tm, pm, t1, p1, sm, s1, depth + 1, bounds, output);
            }
            else
            {
                output.Add(new PointF(s1.X, s1.Y));
            }
        }

        private void DrawRuler(Graphics g, Rectangle bounds)
        {
            const int rulerHeight = 28;
            Rectangle strip = new Rectangle(bounds.Left, bounds.Bottom - rulerHeight, bounds.Width, rulerHeight);
            using (Brush background = new SolidBrush(options.RulerBackgroundColor))
            using (Pen tickPen = new Pen(options.RulerTextColor, 1.0f))
            using (Brush textBrush = new SolidBrush(options.RulerTextColor))
            using (Font font = new Font("Segoe UI", 8.0f, FontStyle.Regular, GraphicsUnit.Pixel))
            {
                g.FillRectangle(background, strip);
                double mmPerTick = NiceGridStep(85.0 / viewport.PixelsPerMillimetre);
                double pixelStep = mmPerTick * viewport.PixelsPerMillimetre;
                if (pixelStep < 1.0 || Double.IsInfinity(pixelStep)) return;

                PmPoint2 leftWorld = viewport.ScreenToWorld(bounds.Left, strip.Top, bounds.Width, bounds.Height);
                double first = Math.Ceiling(leftWorld.X / mmPerTick) * mmPerTick;
                int count = 0;
                for (double x = first; count < 2000; x += mmPerTick, count++)
                {
                    PmScreenPoint2 s = viewport.WorldToScreen(new PmPoint2(x, 0), bounds.Width, bounds.Height);
                    if (s.X > bounds.Right) break;
                    if (s.X < bounds.Left) continue;
                    g.DrawLine(tickPen, s.X, strip.Top + 2, s.X, strip.Top + 11);
                    string label = FormatMillimetres(x);
                    g.DrawString(label, font, textBrush, s.X + 2, strip.Top + 11);
                }
                g.DrawLine(tickPen, strip.Left, strip.Top, strip.Right, strip.Top);
            }
        }

        private static string FormatMillimetres(double value)
        {
            return value.ToString("0.##", CultureInfo.InvariantCulture);
        }

        private static bool IsMultiple(double value, double divisor)
        {
            return Math.Abs(value / divisor - Math.Round(value / divisor)) < 1e-7;
        }

        private static double NiceGridStep(double desired)
        {
            if (desired <= 0.0 || Double.IsNaN(desired) || Double.IsInfinity(desired))
                return 1.0;
            double power = Math.Pow(10.0, Math.Floor(Math.Log10(desired)));
            double normalized = desired / power;
            double factor;
            if (normalized <= 1.0) factor = 1.0;
            else if (normalized <= 2.0) factor = 2.0;
            else if (normalized <= 5.0) factor = 5.0;
            else factor = 10.0;
            return factor * power;
        }

        private static double Distance(float x1, float y1, float x2, float y2)
        {
            double dx = x2 - x1, dy = y2 - y1;
            return Math.Sqrt(dx * dx + dy * dy);
        }

        private static double DistancePointToSegment(double px, double py,
            double ax, double ay, double bx, double by)
        {
            double dx = bx - ax, dy = by - ay;
            double lengthSquared = dx * dx + dy * dy;
            if (lengthSquared <= 1e-18)
            {
                double ex = px - ax, ey = py - ay;
                return Math.Sqrt(ex * ex + ey * ey);
            }
            double t = ((px - ax) * dx + (py - ay) * dy) / lengthSquared;
            if (t < 0.0) t = 0.0;
            if (t > 1.0) t = 1.0;
            double qx = ax + t * dx, qy = ay + t * dy;
            double rx = px - qx, ry = py - qy;
            return Math.Sqrt(rx * rx + ry * ry);
        }
    }
}


// ============================================================================
// Lossless boundary adapter: legacy editor entities <-> analytic 2D curves.
// This is deliberately an explicit conversion boundary. Unsupported legacy
// geometry (notably splines without native NURBS payload) remains opaque and is
// never tessellated or silently converted to a polyline.
// ============================================================================
namespace MyPatternMapper.Geometry
{
    internal sealed class PmLegacyEntityAdapterResult
    {
        public bool Success { get; internal set; }
        public bool IsOpaque { get; internal set; }
        public string Message { get; internal set; }
        public IPmCurve2 Curve { get; internal set; }
        public MyPatternMapper.Sketch2DEntity SourceSnapshot { get; internal set; }
    }

    internal static class PmLegacyEntityBridge
    {
        private const double LinearEpsilon = 1e-8;

        public static PmLegacyEntityAdapterResult Import(MyPatternMapper.Sketch2DEntity source)
        {
            if (source == null) throw new ArgumentNullException("source");
            MyPatternMapper.Sketch2DEntity snapshot = source.Clone();
            MyPatternMapper.SketchGeometryCodec.NormalizeLegacyEllipse(snapshot);
            PmLegacyEntityAdapterResult result = new PmLegacyEntityAdapterResult();
            result.SourceSnapshot = snapshot;

            try
            {
                List<System.Drawing.PointF> p = snapshot.Points;
                if (p == null) p = new List<System.Drawing.PointF>();
                if (snapshot.Kind == "line" && p.Count >= 2)
                {
                    result.Curve = new PmLine2(ToPoint(p[0]), ToPoint(p[1]));
                }
                else if (snapshot.Kind == "circle" && p.Count >= 2)
                {
                    PmPoint2 c = ToPoint(p[0]);
                    result.Curve = new PmCircle2(c, c.DistanceTo(ToPoint(p[1])));
                }
                else if (snapshot.Kind == "arc" && p.Count >= 3)
                {
                    PmPoint2 c = ToPoint(p[0]);
                    PmPoint2 s = ToPoint(p[1]);
                    PmPoint2 e = ToPoint(p[2]);
                    double radius = c.DistanceTo(s);
                    double start = Math.Atan2(s.Y - c.Y, s.X - c.X);
                    double end = Math.Atan2(e.Y - c.Y, e.X - c.X);
                    double sweep = PositiveAngle(end - start);
                    if (sweep <= 1e-10) sweep = 2.0 * Math.PI;
                    result.Curve = new PmCircularArc2(c, radius, start, sweep);
                }
                else if ((snapshot.Kind == "ellipse" && p.Count >= 3) ||
                         (snapshot.Kind == "ellipseArc" && p.Count >= 5))
                {
                    PmPoint2 center = ToPoint(p[0]);
                    PmVector2 u = ToPoint(p[1]) - center;
                    PmVector2 v = ToPoint(p[2]) - center;
                    double a = u.Length, b = v.Length;
                    if (a <= LinearEpsilon || b <= LinearEpsilon)
                        throw new InvalidOperationException("Полуоси эллипса имеют нулевую длину.");
                    double dot = PmVector2.Dot(u, v);
                    if (Math.Abs(dot) > Math.Max(1e-6, a * b * 1e-5))
                        throw new InvalidOperationException("Оси эллипса не ортогональны; требуется обобщённое представление коники.");
                    double rotation = Math.Atan2(u.Y, u.X);
                    bool reflected = PmVector2.Cross(u, v) < 0.0;
                    if (reflected) rotation += Math.PI;
                    if (snapshot.Kind == "ellipse")
                        result.Curve = new PmEllipse2(center, a, b, rotation);
                    else
                    {
                        double start = EllipseParameter(center, u, v, ToPoint(p[3]));
                        double end = EllipseParameter(center, u, v, ToPoint(p[4]));
                        double sweep = end - start;
                        if (PmVector2.Cross(u, v) >= 0.0)
                        {
                            while (sweep < 0.0) sweep += 2.0 * Math.PI;
                        }
                        else
                        {
                            while (sweep > 0.0) sweep -= 2.0 * Math.PI;
                        }
                        if (reflected) start += Math.PI;
                        if (Math.Abs(sweep) <= 1e-10) sweep = 2.0 * Math.PI;
                        result.Curve = new PmEllipticalArc2(center, a, b, rotation, start, sweep);
                    }
                }
                else
                {
                    result.IsOpaque = true;
                    result.Message = snapshot.Kind == "spline"
                        ? "Сплайн сохранён без преобразования: активная запись не содержит полного набора NURBS-контрольных точек, узлов и весов."
                        : "Тип или формат сущности пока не поддерживается аналитическим адаптером; исходные данные сохранены без изменений.";
                    result.Success = true;
                    return result;
                }

                result.Success = result.Curve != null;
                result.Message = result.Success
                    ? "Сущность преобразована в аналитическую кривую без аппроксимации."
                    : "Не удалось создать аналитическую кривую.";
            }
            catch (Exception ex)
            {
                result.Success = false;
                result.IsOpaque = true;
                result.Message = "Сущность оставлена в исходном виде: " + ex.Message;
            }
            return result;
        }

        // Creates a legacy editor record from an analytic curve while retaining
        // all non-geometric metadata (construction, dimensions, text and node IDs).
        public static MyPatternMapper.Sketch2DEntity Export(IPmCurve2 curve,
            MyPatternMapper.Sketch2DEntity metadataTemplate)
        {
            if (curve == null) throw new ArgumentNullException("curve");
            if (metadataTemplate == null) throw new ArgumentNullException("metadataTemplate");
            MyPatternMapper.Sketch2DEntity target = metadataTemplate.Clone();
            target.Points.Clear();

            PmLine2 line = curve as PmLine2;
            if (line != null)
            {
                target.Kind = "line"; Add(target, line.StartPoint); Add(target, line.EndPoint);
            }
            else
            {
                PmCircle2 circle = curve as PmCircle2;
                PmCircularArc2 arc = curve as PmCircularArc2;
                PmEllipse2 ellipse = curve as PmEllipse2;
                PmEllipticalArc2 ellipseArc = curve as PmEllipticalArc2;
                if (circle != null)
                {
                    target.Kind = "circle"; Add(target, circle.Center);
                    Add(target, new PmPoint2(circle.Center.X + circle.Radius, circle.Center.Y));
                }
                else if (arc != null)
                {
                    if (arc.SweepRadians < 0.0)
                        throw new NotSupportedException("Текущий формат дуги редактора хранит только направление против часовой стрелки. Отрицательная дуга не экспортирована, чтобы не изменить её геометрию.");
                    target.Kind = "arc"; Add(target, arc.Center);
                    Add(target, arc.StartPoint); Add(target, arc.EndPoint);
                }
                else if (ellipse != null)
                {
                    target.Kind = "ellipse"; Add(target, ellipse.Center);
                    Add(target, new PmPoint2(ellipse.Center.X + ellipse.SemiMajor * Math.Cos(ellipse.RotationRadians),
                        ellipse.Center.Y + ellipse.SemiMajor * Math.Sin(ellipse.RotationRadians)));
                    double vAngle = ellipse.RotationRadians + Math.PI * 0.5;
                    Add(target, new PmPoint2(ellipse.Center.X + ellipse.SemiMinor * Math.Cos(vAngle),
                        ellipse.Center.Y + ellipse.SemiMinor * Math.Sin(vAngle)));
                }
                else if (ellipseArc != null)
                {
                    target.Kind = "ellipseArc"; Add(target, ellipseArc.Center);
                    double c = Math.Cos(ellipseArc.RotationRadians), s = Math.Sin(ellipseArc.RotationRadians);
                    bool reverse = ellipseArc.SweepRadians < 0.0;
                    Add(target, new PmPoint2(ellipseArc.Center.X + ellipseArc.SemiMajor * c,
                        ellipseArc.Center.Y + ellipseArc.SemiMajor * s));
                    double side = reverse ? -1.0 : 1.0;
                    Add(target, new PmPoint2(ellipseArc.Center.X - side * ellipseArc.SemiMinor * s,
                        ellipseArc.Center.Y + side * ellipseArc.SemiMinor * c));
                    Add(target, ellipseArc.StartPoint); Add(target, ellipseArc.EndPoint);
                }
                else
                    throw new NotSupportedException("Экспорт этого типа кривой пока не реализован; исходная сущность не должна заменяться полилинией.");
            }
            // Node IDs belong to topology, not curve coordinates. The caller must
            // explicitly rebuild/reconcile them after changing curve endpoints.
            target.StartNodeId = 0;
            target.EndNodeId = 0;
            return target;
        }

        private static PmPoint2 ToPoint(System.Drawing.PointF p) { return new PmPoint2(p.X, p.Y); }
        private static void Add(MyPatternMapper.Sketch2DEntity target, PmPoint2 p)
        { target.Points.Add(new System.Drawing.PointF((float)p.X, (float)p.Y)); }
        private static double PositiveAngle(double angle)
        {
            while (angle < 0.0) angle += 2.0 * Math.PI;
            while (angle >= 2.0 * Math.PI) angle -= 2.0 * Math.PI;
            return angle;
        }
        private static double EllipseParameter(PmPoint2 center, PmVector2 u, PmVector2 v, PmPoint2 point)
        {
            PmVector2 d = point - center;
            double determinant = PmVector2.Cross(u, v);
            if (Math.Abs(determinant) <= 1e-14) throw new InvalidOperationException("Оси эллипса вырождены.");
            double cos = PmVector2.Cross(d, v) / determinant;
            double sin = PmVector2.Cross(u, d) / determinant;
            return Math.Atan2(sin, cos);
        }
    }
}



// ============================================================================
// Iteration 98: build the analytic topology directly from the live editor list.
// This stage does not replace the editor storage. It creates a deterministic,
// lossless analytic view and translates existing endpoint node IDs into explicit
// Coincident relations. Construction entities are retained and flagged in the
// source map so later profile extraction can exclude them deliberately.
// Unsupported entities (especially legacy splines) are reported and preserved
// in the original editor list; they are never approximated or silently dropped.
// ============================================================================
namespace MyPatternMapper.Geometry
{
    internal sealed class PmEditorEntityMapEntry
    {
        public int SourceIndex { get; internal set; }
        public int EdgeId { get; internal set; }
        public bool Construction { get; internal set; }
        public string Kind { get; internal set; }
        public MyPatternMapper.Sketch2DEntity SourceSnapshot { get; internal set; }
        public IPmCurve2 Curve { get; internal set; }
        public bool IsOpaque { get; internal set; }
        public string Diagnostic { get; internal set; }
    }

    internal sealed class PmEditorAnalyticTopologyResult
    {
        private readonly List<PmEditorEntityMapEntry> entries;
        private readonly List<string> diagnostics;
        public PmTopologyBuildResult2 Topology { get; private set; }
        public IList<PmEditorEntityMapEntry> EntityMap { get { return entries.AsReadOnly(); } }
        public IList<string> Diagnostics { get { return diagnostics.AsReadOnly(); } }
        public int ImportedCurveCount { get; private set; }
        public int OpaqueEntityCount { get; private set; }

        internal PmEditorAnalyticTopologyResult(PmTopologyBuildResult2 topology,
            List<PmEditorEntityMapEntry> map, List<string> messages,
            int importedCount, int opaqueCount)
        {
            Topology = topology;
            entries = map;
            diagnostics = messages;
            ImportedCurveCount = importedCount;
            OpaqueEntityCount = opaqueCount;
        }
    }

    internal static class PmEditorTopologyAdapter
    {
        /// <summary>
        /// Creates an analytic topology snapshot from the current editor entities.
        /// Endpoint connectivity is taken only from existing StartNodeId/EndNodeId
        /// identities. Spatial proximity never creates a topological connection.
        /// </summary>
        public static PmEditorAnalyticTopologyResult Build(
            IList<MyPatternMapper.Sketch2DEntity> editorEntities,
            double coordinateWarningToleranceMm)
        {
            if (editorEntities == null) throw new ArgumentNullException("editorEntities");
            if (coordinateWarningToleranceMm < 0.0 || Double.IsNaN(coordinateWarningToleranceMm) ||
                Double.IsInfinity(coordinateWarningToleranceMm))
                throw new ArgumentOutOfRangeException("coordinateWarningToleranceMm");

            PmTopologyBuilder2 builder = new PmTopologyBuilder2();
            List<PmEditorEntityMapEntry> map = new List<PmEditorEntityMapEntry>();
            List<string> diagnostics = new List<string>();
            Dictionary<int, List<PmEndpointRef>> endpointGroups =
                new Dictionary<int, List<PmEndpointRef>>();
            Dictionary<int, PmEditorEntityMapEntry> byEdgeId =
                new Dictionary<int, PmEditorEntityMapEntry>();
            int imported = 0, opaque = 0;

            for (int i = 0; i < editorEntities.Count; i++)
            {
                MyPatternMapper.Sketch2DEntity source = editorEntities[i];
                if (source == null)
                {
                    diagnostics.Add("Сущность с индексом " + i + " равна null и пропущена.");
                    continue;
                }

                PmLegacyEntityAdapterResult converted = PmLegacyEntityBridge.Import(source);
                PmEditorEntityMapEntry entry = new PmEditorEntityMapEntry
                {
                    SourceIndex = i,
                    Construction = source.Construction,
                    Kind = source.Kind ?? String.Empty,
                    SourceSnapshot = source.Clone(),
                    Curve = converted.Curve,
                    IsOpaque = converted.IsOpaque,
                    Diagnostic = converted.Message
                };
                map.Add(entry);

                if (!converted.Success || converted.Curve == null)
                {
                    opaque++;
                    diagnostics.Add("Сущность [" + i + "] " + entry.Kind + ": " +
                        (converted.Message ?? "не удалось преобразовать; исходная запись сохранена."));
                    continue;
                }

                int edgeId = builder.AddCurve(converted.Curve);
                entry.EdgeId = edgeId;
                byEdgeId.Add(edgeId, entry);
                imported++;

                // Closed curves have no endpoint topology. For open curves, only
                // positive persistent node IDs create explicit Coincident links.
                if (!converted.Curve.IsClosed)
                {
                    if (source.StartNodeId > 0) AddEndpoint(endpointGroups, source.StartNodeId,
                        new PmEndpointRef(edgeId, PmEndpointSide.Start));
                    if (source.EndNodeId > 0) AddEndpoint(endpointGroups, source.EndNodeId,
                        new PmEndpointRef(edgeId, PmEndpointSide.End));
                }
            }

            foreach (KeyValuePair<int, List<PmEndpointRef>> group in endpointGroups)
            {
                List<PmEndpointRef> refs = group.Value;
                if (refs.Count < 2) continue;
                refs.Sort(delegate (PmEndpointRef a, PmEndpointRef b)
                {
                    int c = a.EdgeId.CompareTo(b.EdgeId);
                    return c != 0 ? c : a.Side.CompareTo(b.Side);
                });
                for (int j = 1; j < refs.Count; j++)
                    builder.AddCoincident(refs[0], refs[j], "EditorNode:" + group.Key);
            }

            PmTopologyBuildResult2 topology = builder.Build(coordinateWarningToleranceMm);
            for (int i = 0; i < topology.Diagnostics.Count; i++)
                diagnostics.Add(topology.Diagnostics[i]);

            // Validate that every generated edge still maps to exactly one source
            // entity; this is important for editing operations that will later
            // write analytic modifications back to the editor list.
            if (topology.Edges.Count != imported)
                diagnostics.Add("Внутренняя проверка: число аналитических рёбер не совпадает с числом импортированных сущностей.");
            for (int i = 0; i < topology.Edges.Count; i++)
            {
                if (!byEdgeId.ContainsKey(topology.Edges[i].Id))
                    diagnostics.Add("Внутренняя проверка: для ребра " + topology.Edges[i].Id + " отсутствует исходная сущность.");
            }

            return new PmEditorAnalyticTopologyResult(topology, map, diagnostics, imported, opaque);
        }

        private static void AddEndpoint(Dictionary<int, List<PmEndpointRef>> groups,
            int nodeId, PmEndpointRef endpoint)
        {
            List<PmEndpointRef> list;
            if (!groups.TryGetValue(nodeId, out list))
            {
                list = new List<PmEndpointRef>();
                groups.Add(nodeId, list);
            }
            list.Add(endpoint);
        }
    }
}
