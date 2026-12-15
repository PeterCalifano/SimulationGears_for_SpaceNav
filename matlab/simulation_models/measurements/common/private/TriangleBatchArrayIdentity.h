/// @file TriangleBatchArrayIdentity.h
/// @brief Identifies retained MATLAB geometry buffers without reading their contents.
/// @details The host adapter retains each original array through MATLAB copy-on-write references.
///          A storage address is valid as an identity only for that retained lifetime.
///          17-11-2026  Pietro Califano, Codex (GPT-6.1)  Add constant-cost geometry identities.
#pragma once

#include <cstdint>

/// @brief Return the address of a buffer retained by the generated MATLAB host adapter.
/// @param array_data Read-only MATLAB array storage; may be null for an empty array.
/// @return Opaque storage identity, valid only while the original MATLAB array remains retained.
/// @note This function neither dereferences nor owns the buffer. It does not identify contents.
inline std::uint64_t TriangleBatchArrayAddress(const void *array_data) noexcept
{
    static_assert(sizeof(std::uintptr_t) <= sizeof(std::uint64_t));
    return static_cast<std::uint64_t>(reinterpret_cast<std::uintptr_t>(array_data));
}
