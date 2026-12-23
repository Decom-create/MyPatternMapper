using System;
using System.Runtime.InteropServices;

namespace MyPatternMapper
{
    /// <summary>Запускает нативный редактор и передаёт ему владение документом.</summary>
    internal static class NativeSketchEditor
    {
        private const string DllName = "PatternMapper_Geometry.dll";

        [DllImport(DllName, CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
        private static extern int pm_sketch_editor_run(IntPtr owner, IntPtr initialDocument);
        [DllImport(DllName, CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
        private static extern IntPtr pm_sketch_editor_take_saved_document();
        [DllImport(DllName, CallingConvention = CallingConvention.Cdecl, ExactSpelling = true)]
        private static extern void pm_destroy_document(IntPtr document);

        public static MyPatternMapper.Geometry.GeometryDocument Run(string serializedDocument)
        {
            if (IntPtr.Size != 8)
                throw new PlatformNotSupportedException("Native sketch editor requires x64.");

            MyPatternMapper.Geometry.GeometryDocument initial = null;
            if (!String.IsNullOrWhiteSpace(serializedDocument) && serializedDocument.StartsWith("PMDOC1:", StringComparison.Ordinal))
                initial = MyPatternMapper.Geometry.GeometryDocument.DeserializeFromBase64(serializedDocument);
            else
                initial = new MyPatternMapper.Geometry.GeometryDocument();

            IntPtr nativeDocument = initial.ReleaseHandle();
            int result;
            try { result = pm_sketch_editor_run(IntPtr.Zero, nativeDocument); }
            catch
            {
                // If P/Invoke failed before entering native code, ownership was not transferred.
                pm_destroy_document(nativeDocument);
                throw;
            }
            if (result == 0)
                throw new InvalidOperationException("Не удалось запустить нативный редактор эскизов. Проверьте сборку PatternMapper_Geometry.dll.");
            if (result == 1) return null;
            if (result != 2)
                throw new InvalidOperationException("Нативный редактор вернул неизвестный код завершения: " + result + ".");
            IntPtr saved = pm_sketch_editor_take_saved_document();
            if (saved == IntPtr.Zero)
                throw new InvalidOperationException("Редактор сообщил о сохранении, но не вернул документ.");
            return MyPatternMapper.Geometry.GeometryDocument.Adopt(saved);
        }
    }
}
