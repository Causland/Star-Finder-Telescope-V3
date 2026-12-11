/// @file
/// Copying text into fixed-size wire fields.

#pragma once

#include <algorithm>
#include <cstddef>
#include <span>
#include <string_view>

namespace core
{

/// Copy a string into a fixed buffer, truncating it to fit and always terminating it.
///
/// @param[out] dest the buffer; must not be empty.
/// @param[in] src the string.
inline void copyTruncated(std::span<char> dest, std::string_view src)
{
  const std::size_t length{std::min(src.size(), dest.size() - 1)};
  std::copy_n(src.begin(), length, dest.begin());
  dest[length] = '\0';
}

} // namespace core
