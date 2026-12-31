/**
 * @file export.hpp
 * @brief Export macros for the public flexiv::tdk API.
 * @copyright Copyright (C) 2016-2026 Flexiv Ltd. All Rights Reserved.
 */
#ifndef FLEXIV_TDK_EXPORT_HPP_
#define FLEXIV_TDK_EXPORT_HPP_

// TDK_API marks the public flexiv::tdk API for export from the library.
#if defined(_WIN32)
// Windows: export the API from the DLL when building it, import it otherwise.
#if defined(FLEXIV_TDK_BUILDING)
#define TDK_API __declspec(dllexport)
#else
#define TDK_API __declspec(dllimport)
#endif
#else
// Linux/macOS: export the API explicitly.
#define TDK_API __attribute__((visibility("default")))
#endif

// TDK_HIDDEN keeps internal classes out of the library's exports; it has no effect in user code.
#if !defined(_WIN32) && defined(FLEXIV_TDK_HIDE_INTERNALS)
#define TDK_HIDDEN __attribute__((visibility("hidden")))
#else
#define TDK_HIDDEN
#endif

#endif /* FLEXIV_TDK_EXPORT_HPP_ */
