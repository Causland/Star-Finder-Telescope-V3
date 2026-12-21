/// @file
/// The scenario file's syntax: `key = value` lines grouped under `[section]` headers.

#pragma once

#include <cstddef>
#include <expected>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace sim
{

/// One `key = value` line.
struct KeyValue_t
{
  std::string key;    ///< `section.key`, or `key` before the first section.
  std::string value;  ///< The value, trimmed; may contain spaces.
  std::size_t line{}; ///< Line number in the file, from 1.
};

/// Why a file could not be read, for the message.
struct KeyValueError_t
{
  std::size_t line{}; ///< Line number in the file, from 1; 0 when the file could not be opened.
  std::string what;   ///< What is wrong.
};

/// Parse scenario text.
///
/// Blank lines and lines starting with `#` are skipped, and a `#` after a value starts a
/// comment. `[name]` starts a section; its keys become `name.key`. Every other line must be
/// `key = value` with a non-empty key. A key may appear more than once; every occurrence is kept,
/// in order.
///
/// @param[in] text the file's contents.
///
/// @return the entries in file order, or the first error.
[[nodiscard]] std::expected<std::vector<KeyValue_t>, KeyValueError_t>
parseKeyValues(std::string_view text);

/// Read and parse a scenario file.
///
/// @param[in] path the file.
///
/// @return the entries in file order, or the first error.
[[nodiscard]] std::expected<std::vector<KeyValue_t>, KeyValueError_t>
readKeyValueFile(const std::string& path);

/// @param[in] text a number.
/// @return the number, or none unless the whole text is a finite decimal number.
[[nodiscard]] std::optional<double> parseDouble(std::string_view text);

/// @param[in] text `true` or `false`.
/// @return the value, or none for any other text.
[[nodiscard]] std::optional<bool> parseBool(std::string_view text);

} // namespace sim
