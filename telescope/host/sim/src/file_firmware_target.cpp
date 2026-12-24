/// @file
/// The simulator's firmware update target.

#include "sim/file_firmware_target.hpp"

#include <array>
#include <cstddef>
#include <fstream>
#include <ios>
#include <optional>
#include <span>
#include <system_error>
#include <utility>

namespace sim
{

FileFirmwareTarget::FileFirmwareTarget(std::filesystem::path dir, uint32_t slotSizeBytes)
    : m_dir{std::move(dir)}, m_slotSizeBytes{slotSizeBytes},
      m_pendingVerify{std::filesystem::exists(m_dir / "pending")}
{
}

uint32_t FileFirmwareTarget::slotSizeBytes() const
{
  return m_slotSizeBytes;
}

bool FileFirmwareTarget::begin()
{
  std::error_code error;
  std::filesystem::create_directories(m_dir, error);
  if (error)
  {
    return false;
  }
  m_slot.close();
  m_slot.clear();
  m_slot.open(m_dir / "slot.bin", std::ios::binary | std::ios::trunc);
  m_written = 0;
  return m_slot.is_open();
}

bool FileFirmwareTarget::write(std::span<const std::byte> bytes)
{
  if (!m_slot.is_open() || bytes.size() > m_slotSizeBytes - m_written)
  {
    return false;
  }
  // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast): streams write chars.
  if (!m_slot.write(reinterpret_cast<const char*>(bytes.data()),
                    static_cast<std::streamsize>(bytes.size())))
  {
    return false;
  }
  m_written += bytes.size();
  return true;
}

/// @details Closes the file, then hashes what is on disk, as a flash read-back would.
std::optional<core::Sha256Digest> FileFirmwareTarget::finish()
{
  if (!m_slot.is_open())
  {
    return std::nullopt;
  }
  m_slot.close();
  if (m_slot.fail())
  {
    return std::nullopt;
  }
  std::ifstream file{m_dir / "slot.bin", std::ios::binary};
  Sha256 hash;
  std::array<char, 4096> buffer{};
  while (file.read(buffer.data(), static_cast<std::streamsize>(buffer.size())) || file.gcount() > 0)
  {
    // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast): view of the chars read.
    hash.update({reinterpret_cast<const std::byte*>(buffer.data()),
                 static_cast<std::size_t>(file.gcount())});
  }
  if (!file.eof())
  {
    return std::nullopt;
  }
  return hash.digest();
}

bool FileFirmwareTarget::activate()
{
  const std::ofstream marker{m_dir / "pending", std::ios::binary | std::ios::trunc};
  return marker.is_open();
}

void FileFirmwareTarget::abort()
{
  m_slot.close();
  std::error_code error;
  std::filesystem::remove(m_dir / "slot.bin", error);
}

bool FileFirmwareTarget::pendingVerify() const
{
  return m_pendingVerify;
}

bool FileFirmwareTarget::markValid()
{
  std::error_code error;
  std::filesystem::remove(m_dir / "pending", error);
  if (error)
  {
    return false;
  }
  m_pendingVerify = false;
  return true;
}

} // namespace sim
