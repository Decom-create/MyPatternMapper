#pragma once
#include <stdint.h>
#ifdef _WIN32
#include <windows.h>
#else
typedef void* HWND;
#endif
#include "pm_geometry.h"

#ifdef __cplusplus
extern "C" {
#endif

	/* Returns 0 on launch failure, 1 on cancel/close, 2 when Save Sketch was accepted. */
	__declspec(dllexport) int __cdecl pm_sketch_editor_run(HWND owner, PmDocument* initial_document);
	/* Transfers ownership of the saved document to the caller; call pm_destroy_document afterwards. */
	__declspec(dllexport) PmDocument* __cdecl pm_sketch_editor_take_saved_document(void);

#ifdef __cplusplus
}
#endif
