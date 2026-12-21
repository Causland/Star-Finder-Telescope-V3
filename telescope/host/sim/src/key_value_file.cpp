/// @file
/// The scenario file's syntax.

#include "sim/key_value_file.hpp"

#include <charconv>
#include <cmath>
#include <fstream>
#include <memory>
#include <sstream>
#include <system_error>

namespace sim
{

namespace
{

/// Characters treated as blank around keys and values.
constexpr std::string_view BLANK{" \t\r"};

/// @param[in] text some text.
/// @return the text without leading and trailing blanks.
std::string_view trim(std::string_view text)
{
  const std::size_t first{text.find_first_not_of(BLANK)};
  if (first == std::string_view::npos)
  {
    return {};
  }
  const std::size_t last{text.find_last_not_of(BLANK)};
  return text.substr(first, last - first + 1);
}

/// @param[in] text a line.
/// @return the line up to its comment, if any.
std::string_view stripComment(std::string_view text)
{
  return text.substr(0, text.find('#'));
}

} // namespace

/// @details Splits on newlines; a final line without one is still read.
std::expected<std::vector<KeyValue_t>, KeyValueError_t> parseKeyValues(std::string_view text)
{
  std::vector<KeyValue_t> entries;
  std::string section;
  std::size_t lineNumber{};
  while (!text.empty())
  {
    const std::size_t end{text.find('\n')};
    const std::string_view raw{text.substr(0, end)};
    text = end == std::string_view::npos ? std::string_view{} : text.substr(end + 1);
    ++lineNumber;

    const std::string_view line{trim(stripComment(raw))};
    if (line.empty())
    {
      continue;
    }
    if (line.front() == '[')
    {
      if (line.back() != ']' || trim(line.substr(1, line.size() - 2)).empty())
      {
        return std::unexpected{KeyValueError_t{.line = lineNumber, .what = "bad section header"}};
      }
      section = trim(line.substr(1, line.size() - 2));
      continue;
    }
    const std::size_t equals{line.find('=')};
    if (equals == std::string_view::npos)
    {
      return std::unexpected{KeyValueError_t{.line = lineNumber, .what = "expected key = value"}};
    }
    const std::string_view key{trim(line.substr(0, equals))};
    if (key.empty())
    {
      return std::unexpected{KeyValueError_t{.line = lineNumber, .what = "empty key"}};
    }
    entries.push_back({.key = section.empty() ? std::string{key} : section + "." + std::string{key},
                       .value = std::string{trim(line.substr(equals + 1))},
                       .line = lineNumber});
  }
  return entries;
}

std::expected<std::vector<KeyValue_t>, KeyValueError_t> readKeyValueFile(const std::string& path)
{
  const std::ifstream file{path};
  if (!file)
  {
    return std::unexpected{KeyValueError_t{.line = 0, .what = "cannot open " + path}};
  }
  std::ostringstream contents;
  contents << file.rdbuf();
  return parseKeyValues(contents.str());
}

std::optional<double> parseDouble(std::string_view text)
{
  double value{};
  const char* last{std::to_address(text.end())};
  const auto [end, error]{std::from_chars(std::to_address(text.begin()), last, value)};
  if (text.empty() || error != std::errc{} || end != last || !std::isfinite(value))
  {
    return std::nullopt;
  }
  return value;
}

std::optional<bool> parseBool(std::string_view text)
{
  if (text == "true")
  {
    return true;
  }
  if (text == "false")
  {
    return false;
  }
  return std::nullopt;
}

} // namespace sim
