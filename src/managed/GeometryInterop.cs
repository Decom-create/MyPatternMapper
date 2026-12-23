using System;
using System.Runtime.InteropServices;
using System.Text;

namespace MyPatternMapper.Geometry
{
    /// <summary>Managed interface to PatternMapper native geometry model API v2.</summary>
    public sealed class GeometryDocument : IDisposable
    {
        private const string DllName = "PatternMapper_Geometry.dll";
        private const uint ExpectedApiVersion = 3;

        public const uint CurveLine = 1;
        public const uint CurveCircle = 2;
        public const uint CurveArc = 3;
        public const uint CurveEllipse = 4;
        public const uint CurveSpline = 5;
        public const uint CurveEllipseArc = 6;

        public const uint Coincident = 1;
        public const uint Horizontal = 2;
        public const uint Vertical = 3;
        public const uint Fixed = 4;
        public const uint Distance = 5;
        public const uint Radius = 6;
        public const uint Equal = 7;
        public const uint Parallel = 8;
        public const uint Perpendicular = 9;
        public const uint Tangent = 10;

        private IntPtr _handle;
        private bool _disposed;

        public GeometryDocument()
        {
            if (IntPtr.Size != 8)
                throw new PlatformNotSupportedException("Требуется 64-битный процесс x64.");

            uint version = Native.pm_api_version();
            if (version != ExpectedApiVersion)
                throw new InvalidOperationException("Ожидалась версия API " + ExpectedApiVersion + ", получена " + version + ".");

            _handle = Native.pm_create_document();
            if (_handle == IntPtr.Zero)
                throw new InvalidOperationException(GetNativeError());
        }

        private GeometryDocument(IntPtr ownedHandle)
        {
            if (IntPtr.Size != 8)
                throw new PlatformNotSupportedException("Требуется 64-битный процесс x64.");
            if (ownedHandle == IntPtr.Zero)
                throw new ArgumentException("Передан пустой указатель документа.", nameof(ownedHandle));
            uint version = Native.pm_api_version();
            if (version != ExpectedApiVersion)
                throw new InvalidOperationException("Ожидалась версия API " + ExpectedApiVersion + ", получена " + version + ".");
            _handle = ownedHandle;
        }

        public static GeometryDocument Adopt(IntPtr ownedHandle)
        {
            return new GeometryDocument(ownedHandle);
        }

        internal IntPtr ReleaseHandle()
        {
            EnsureAlive();
            IntPtr result = _handle;
            _handle = IntPtr.Zero;
            _disposed = true;
            GC.SuppressFinalize(this);
            return result;
        }

        public ulong AddPoint(double x, double y)
        {
            EnsureAlive();
            ulong id = Native.pm_add_point(_handle, x, y);
            if (id == 0) throw new ArgumentException(GetNativeError());
            return id;
        }

        public void SetPoint(ulong id, double x, double y)
        {
            EnsureAlive();
            if (Native.pm_set_point(_handle, id, x, y) == 0)
                throw new ArgumentException(GetNativeError());
        }

        public ulong AddLine(ulong pointA, ulong pointB)
        {
            EnsureAlive();
            return AddCurve(Native.pm_add_line(_handle, pointA, pointB));
        }

        public ulong AddCircle(ulong centerPoint, double radius)
        {
            EnsureAlive();
            return AddCurve(Native.pm_add_circle(_handle, centerPoint, radius));
        }

        public ulong AddArc(ulong centerPoint, ulong startPoint, ulong endPoint)
        {
            EnsureAlive();
            return AddCurve(Native.pm_add_arc(_handle, centerPoint, startPoint, endPoint));
        }

        public ulong AddEllipse(ulong centerPoint, ulong majorAxisPoint, double semiMinor)
        {
            EnsureAlive();
            return AddCurve(Native.pm_add_ellipse(_handle, centerPoint, majorAxisPoint, semiMinor));
        }

        public ulong AddConstraint(uint kind, ulong pointA, ulong pointB, ulong curveA, ulong curveB, double value)
        {
            EnsureAlive();
            ulong id = Native.pm_add_constraint(_handle, kind, pointA, pointB, curveA, curveB, value);
            if (id == 0) throw new ArgumentException(GetNativeError());
            return id;
        }

        public static string RunSelfTest()
        {
            using (GeometryDocument g = new GeometryDocument())
            {
                ulong p1 = g.AddPoint(0, 0);
                ulong p2 = g.AddPoint(10, 0);
                ulong line = g.AddLine(p1, p2);

                ulong centerCircle = g.AddPoint(5, 5);
                ulong circle = g.AddCircle(centerCircle, 2);

                ulong centerArc = g.AddPoint(20, 0);
                ulong startArc = g.AddPoint(25, 0);
                ulong endArc = g.AddPoint(20, 5);
                ulong arc = g.AddArc(centerArc, startArc, endArc);

                ulong centerEllipse = g.AddPoint(30, 0);
                ulong majorEllipse = g.AddPoint(36, 0);
                ulong ellipse = g.AddEllipse(centerEllipse, majorEllipse, 3);

                ulong horizontal = g.AddConstraint(Horizontal, 0, 0, line, 0, 0);

                if (g.PointCount != 8 || g.CurveCount != 4 || g.ConstraintCount != 1)
                    throw new InvalidOperationException("Self-test: неверное количество объектов.");

                CurveInfo l = g.GetCurve(0);
                CurveInfo c = g.GetCurve(1);
                CurveInfo a = g.GetCurve(2);
                CurveInfo e = g.GetCurve(3);
                if (l.Kind != CurveLine || c.Kind != CurveCircle ||
                    a.Kind != CurveArc || e.Kind != CurveEllipse ||
                    l.PointA != p1 || l.PointB != p2 ||
                    c.PointA != centerCircle ||
                    a.PointA != centerArc || a.PointB != startArc || a.PointC != endArc ||
                    e.PointA != centerEllipse || e.PointB != majorEllipse)
                    throw new InvalidOperationException("Self-test: связи геометрии прочитаны неверно.");

                ConstraintInfo relation = g.GetConstraint(0);
                if (relation.Id != horizontal || relation.Kind != Horizontal || relation.CurveA != line)
                    throw new InvalidOperationException("Self-test: ограничение прочитано неверно.");

                return "Native C Geometry API v2: тест пройден.\\r\\n" +
                    "Точек: " + g.PointCount + "\\r\\n" +
                    "Кривых: " + g.CurveCount + "\\r\\n" +
                    "Ограничений: " + g.ConstraintCount;
            }
        }

        public ulong PointCount { get { EnsureAlive(); ulong n; Check(Native.pm_get_point_count(_handle, out n)); return n; } }
        public ulong CurveCount { get { EnsureAlive(); ulong n; Check(Native.pm_get_curve_count(_handle, out n)); return n; } }
        public ulong ConstraintCount { get { EnsureAlive(); ulong n; Check(Native.pm_get_constraint_count(_handle, out n)); return n; } }

        public PointInfo GetPoint(ulong index) { EnsureAlive(); PointInfo v; Check(Native.pm_get_point(_handle, index, out v)); return v; }
        public CurveInfo GetCurve(ulong index) { EnsureAlive(); CurveInfo v; Check(Native.pm_get_curve(_handle, index, out v)); return v; }
        public ConstraintInfo GetConstraint(ulong index) { EnsureAlive(); ConstraintInfo v; Check(Native.pm_get_constraint(_handle, index, out v)); return v; }
        public ulong GetSplinePointCount(ulong curveId) { EnsureAlive(); UIntPtr n; Check(Native.pm_get_spline_point_count(_handle, curveId, out n)); return n.ToUInt64(); }
        public ulong GetSplinePoint(ulong curveId, ulong index) { EnsureAlive(); ulong id; Check(Native.pm_get_spline_point(_handle, curveId, new UIntPtr(index), out id)); return id; }

        /// <summary>Сериализует полный нативный документ, включая ID, флаги, сплайны и ограничения.</summary>
        public string SerializeToBase64()
        {
            EnsureAlive();
            UIntPtr required;
            Check(Native.pm_document_serialize(_handle, IntPtr.Zero, UIntPtr.Zero, out required));
            ulong length = required.ToUInt64();
            if (length == 0 || length > 256UL * 1024UL * 1024UL)
                throw new InvalidOperationException("Размер документа превышает допустимый предел сериализации.");
            IntPtr memory = Marshal.AllocHGlobal(checked((int)length));
            try
            {
                UIntPtr written;
                Check(Native.pm_document_serialize(_handle, memory, new UIntPtr(length), out written));
                if (written.ToUInt64() != length)
                    throw new InvalidOperationException("Размер сериализованного документа изменился во время записи.");
                byte[] bytes = new byte[(int)length];
                Marshal.Copy(memory, bytes, 0, bytes.Length);
                return "PMDOC1:" + Convert.ToBase64String(bytes);
            }
            finally { Marshal.FreeHGlobal(memory); }
        }

        /// <summary>Восстанавливает полный нативный документ из собственного формата редактора.</summary>
        public static GeometryDocument DeserializeFromBase64(string encoded)
        {
            if (String.IsNullOrWhiteSpace(encoded) || !encoded.StartsWith("PMDOC1:", StringComparison.Ordinal))
                throw new ArgumentException("Неизвестный формат документа графического редактора.", nameof(encoded));
            byte[] bytes;
            try { bytes = Convert.FromBase64String(encoded.Substring(7)); }
            catch (FormatException ex) { throw new ArgumentException("Повреждённая Base64-строка документа.", nameof(encoded), ex); }
            if (bytes.Length == 0 || bytes.Length > 256 * 1024 * 1024)
                throw new ArgumentException("Размер документа недопустим.", nameof(encoded));
            IntPtr handle = Native.pm_document_deserialize(bytes, new UIntPtr((uint)bytes.Length));
            if (handle == IntPtr.Zero) throw new InvalidOperationException(GetNativeError());
            return Adopt(handle);
        }

        private ulong AddCurve(ulong id) { EnsureAlive(); if (id == 0) throw new ArgumentException(GetNativeError()); return id; }
        private void Check(int result) { if (result == 0) throw new InvalidOperationException(GetNativeError()); }
        private void EnsureAlive() { if (_disposed || _handle == IntPtr.Zero) throw new ObjectDisposedException(nameof(GeometryDocument)); }

        private static string GetNativeError()
        {
            byte[] buffer = new byte[1024];
            Native.pm_get_last_error(buffer, (UIntPtr)buffer.Length);
            int length = Array.IndexOf(buffer, (byte)0);
            if (length < 0) length = buffer.Length;
            string message = Encoding.UTF8.GetString(buffer, 0, length);
            return String.IsNullOrEmpty(message) ? "Неизвестная ошибка геометрического ядра." : message;
        }

        public void Dispose()
        {
            if (_disposed) return;
            if (_handle != IntPtr.Zero) { Native.pm_destroy_document(_handle); _handle = IntPtr.Zero; }
            _disposed = true;
            GC.SuppressFinalize(this);
        }

        ~GeometryDocument() { if (_handle != IntPtr.Zero) Native.pm_destroy_document(_handle); }

        [StructLayout(LayoutKind.Sequential)]
        public struct PointInfo
        {
            public ulong Id;
            public double X;
            public double Y;
            public uint Flags;
            public uint Reserved;
        }

        [StructLayout(LayoutKind.Sequential)]
        public struct CurveInfo
        {
            public ulong Id;
            public uint Kind;
            public uint Flags;
            public ulong PointA;
            public ulong PointB;
            public ulong PointC;
            public double Parameter0;
            public double Parameter1;
            public double Parameter2;
            public double Parameter3;
        }

        [StructLayout(LayoutKind.Sequential)]
        public struct ConstraintInfo
        {
            public ulong Id;
            public uint Kind;
            public uint Flags;
            public ulong PointA;
            public ulong PointB;
            public ulong CurveA;
            public ulong CurveB;
            public double Value;
        }

        private static class Native
        {
            [DllImport(DllName, CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
            internal static extern uint pm_api_version();
            [DllImport(DllName, CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
            internal static extern IntPtr pm_create_document();
            [DllImport(DllName, CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
            internal static extern void pm_destroy_document(IntPtr document);
            [DllImport(DllName, CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
            internal static extern int pm_document_serialize(IntPtr document, IntPtr buffer, UIntPtr capacity, out UIntPtr written);
            [DllImport(DllName, CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
            internal static extern IntPtr pm_document_deserialize([In] byte[] buffer, UIntPtr size);

            [DllImport(DllName, CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
            internal static extern ulong pm_add_point(IntPtr document, double x, double y);
            [DllImport(DllName, CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
            internal static extern int pm_set_point(IntPtr document, ulong id, double x, double y);
            [DllImport(DllName, CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
            internal static extern int pm_get_point_count(IntPtr document, out ulong count);
            [DllImport(DllName, CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
            internal static extern int pm_get_point(IntPtr document, ulong index, out PointInfo output);

            [DllImport(DllName, CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
            internal static extern ulong pm_add_line(IntPtr document, ulong pointA, ulong pointB);
            [DllImport(DllName, CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
            internal static extern ulong pm_add_circle(IntPtr document, ulong center, double radius);
            [DllImport(DllName, CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
            internal static extern ulong pm_add_arc(IntPtr document, ulong center, ulong start, ulong end);
            [DllImport(DllName, CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
            internal static extern ulong pm_add_ellipse(IntPtr document, ulong center, ulong major, double semiMinor);
            [DllImport(DllName, CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
            internal static extern int pm_get_curve_count(IntPtr document, out ulong count);
            [DllImport(DllName, CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
            internal static extern int pm_get_curve(IntPtr document, ulong index, out CurveInfo output);
            [DllImport(DllName, CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
            internal static extern int pm_get_spline_point_count(IntPtr document, ulong curveId, out UIntPtr pointCount);
            [DllImport(DllName, CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
            internal static extern int pm_get_spline_point(IntPtr document, ulong curveId, UIntPtr index, out ulong pointId);

            [DllImport(DllName, CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
            internal static extern ulong pm_add_constraint(IntPtr document, uint kind, ulong pointA, ulong pointB, ulong curveA, ulong curveB, double value);
            [DllImport(DllName, CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
            internal static extern int pm_get_constraint_count(IntPtr document, out ulong count);
            [DllImport(DllName, CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
            internal static extern int pm_get_constraint(IntPtr document, ulong index, out ConstraintInfo output);

            [DllImport(DllName, CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
            internal static extern UIntPtr pm_get_last_error([Out] byte[] buffer, UIntPtr capacity);
        }
    }
}
