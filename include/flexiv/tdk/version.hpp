/**
 * @file version.hpp
 * @brief Version token generated from the CMake project() version.
 * @copyright Copyright (C) 2016-2026 Flexiv Ltd. All Rights Reserved.
 */
#ifndef FLEXIV_TDK_VERSION_HPP_
#define FLEXIV_TDK_VERSION_HPP_

#define FLEXIV_TDK_VERSION_MAJOR 2
#define FLEXIV_TDK_VERSION_MINOR 2
#define FLEXIV_TDK_VERSION_PATCH 0
#define FLEXIV_TDK_VERSION "2.2.0"

namespace flexiv {
namespace tdk {

/**
 * Peer-compatibility token. Major and minor are taken from the CMake project()
 * version, so this is not a second handwritten version string.
 */
inline constexpr char kTDKVersion[] = "v2.2";

} // namespace tdk
} // namespace flexiv

#endif /* FLEXIV_TDK_VERSION_HPP_ */
