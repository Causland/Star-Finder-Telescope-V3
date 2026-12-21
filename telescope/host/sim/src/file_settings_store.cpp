/// @file
/// The simulator's settings store.

#include "sim/file_settings_store.hpp"

#include <cerrno>
#include <cstdint>
#include <fstream>
#include <ios>
#include <system_error>
#include <utility>

namespace sim
{

namespace
{

/// @return `errno`, or `EIO` when the failing call did not set it.
int lastError()
{
  return errno != 0 ? errno : EIO;
}

} // namespace

FileSettingsStore::FileSettingsStore(std::filesystem::path path) : m_path{std::move(path)} {}

/// @details A file larger than the buffer counts as nothing stored, as a blob that does not fit
/// does for NVS.
std::optional<std::size_t> FileSettingsStore::load(std::span<std::byte> buffer)
{
  std::error_code error;
  const std::uintmax_t size{std::filesystem::file_size(m_path, error)};
  if (error || size > buffer.size())
  {
    return std::nullopt;
  }
  std::ifstream file{m_path, std::ios::binary};
  const auto count{static_cast<std::streamsize>(size)};
  // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast): streams read chars.
  if (!file.read(reinterpret_cast<char*>(buffer.data()), count) || file.gcount() != count)
  {
    return std::nullopt;
  }
  return static_cast<std::size_t>(size);
}

std::expected<void, int> FileSettingsStore::save(std::span<const std::byte> blob)
{
  std::filesystem::path temporary{m_path};
  temporary += ".tmp";
  errno = 0;
  {
    std::ofstream file{temporary, std::ios::binary | std::ios::trunc};
    // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast): streams write chars.
    if (!file.write(reinterpret_cast<const char*>(blob.data()),
                    static_cast<std::streamsize>(blob.size())) ||
        !file.flush())
    {
      return std::unexpected{lastError()};
    }
  }
  std::error_code error;
  std::filesystem::rename(temporary, m_path, error);
  if (error)
  {
    return std::unexpected{error.value()};
  }
  return {};
}

} // namespace sim
