/// @file
/// The inactive OTA app partition as the core's firmware update target.

#include "esp32/esp_firmware_target.hpp"

#include <esp_err.h>
#include <esp_log.h>

namespace esp32
{
namespace
{
/// Log tag.
constexpr const char* TAG{"ota"};
} // namespace

EspFirmwareTarget::EspFirmwareTarget() : m_slot{esp_ota_get_next_update_partition(nullptr)}
{
  if (m_slot == nullptr)
  {
    ESP_LOGE(TAG, "no OTA update partition; updates are refused");
  }
}

uint32_t EspFirmwareTarget::slotSizeBytes() const
{
  return m_slot == nullptr ? 0 : m_slot->size;
}

bool EspFirmwareTarget::begin()
{
  if (m_slot == nullptr)
  {
    return false;
  }
  abort(); // a handle left open would hold the slot
  if (const esp_err_t err{esp_ota_begin(m_slot, OTA_WITH_SEQUENTIAL_WRITES, &m_handle)};
      err != ESP_OK)
  {
    ESP_LOGE(TAG, "begin on %s: %s", m_slot->label, esp_err_to_name(err));
    return false;
  }
  m_open = true;
  m_written = 0;
  return true;
}

bool EspFirmwareTarget::write(std::span<const std::byte> bytes)
{
  if (!m_open)
  {
    return false;
  }
  if (const esp_err_t err{esp_ota_write(m_handle, bytes.data(), bytes.size())}; err != ESP_OK)
  {
    ESP_LOGE(TAG, "write at %u: %s", static_cast<unsigned>(m_written), esp_err_to_name(err));
    return false;
  }
  m_written += static_cast<uint32_t>(bytes.size());
  return true;
}

/// @details `esp_ota_end` frees the handle whatever its result. The digest must be of the bytes
/// written, as the client hashed the image file. `esp_partition_get_sha256` on an app partition
/// returns the image's appended digest instead, which leaves out the image's last 32 bytes, so
/// it is given the slot as a data partition of the written length: for that type it hashes
/// exactly `size` bytes from `address`.
std::optional<core::Sha256Digest> EspFirmwareTarget::finish()
{
  if (!m_open)
  {
    return std::nullopt;
  }
  m_open = false;
  if (const esp_err_t err{esp_ota_end(m_handle)}; err != ESP_OK)
  {
    ESP_LOGE(TAG, "end after %u bytes: %s", static_cast<unsigned>(m_written), esp_err_to_name(err));
    return std::nullopt;
  }

  esp_partition_t written{*m_slot};
  written.type = ESP_PARTITION_TYPE_DATA;
  written.size = m_written;
  core::Sha256Digest digest{};
  if (const esp_err_t err{esp_partition_get_sha256(&written, digest.data())}; err != ESP_OK)
  {
    ESP_LOGE(TAG, "hash %u bytes: %s", static_cast<unsigned>(m_written), esp_err_to_name(err));
    return std::nullopt;
  }
  return digest;
}

bool EspFirmwareTarget::activate()
{
  if (m_slot == nullptr)
  {
    return false;
  }
  if (const esp_err_t err{esp_ota_set_boot_partition(m_slot)}; err != ESP_OK)
  {
    ESP_LOGE(TAG, "set boot partition %s: %s", m_slot->label, esp_err_to_name(err));
    return false;
  }
  ESP_LOGI(TAG, "next boot runs %s", m_slot->label);
  return true;
}

void EspFirmwareTarget::abort()
{
  if (!m_open)
  {
    return;
  }
  m_open = false;
  if (const esp_err_t err{esp_ota_abort(m_handle)}; err != ESP_OK)
  {
    ESP_LOGW(TAG, "abort: %s", esp_err_to_name(err));
  }
}

bool EspFirmwareTarget::pendingVerify() const
{
  esp_ota_img_states_t state{};
  return esp_ota_get_state_partition(esp_ota_get_running_partition(), &state) == ESP_OK &&
         state == ESP_OTA_IMG_PENDING_VERIFY;
}

bool EspFirmwareTarget::markValid()
{
  if (const esp_err_t err{esp_ota_mark_app_valid_cancel_rollback()}; err != ESP_OK)
  {
    ESP_LOGE(TAG, "confirm the running image: %s", esp_err_to_name(err));
    return false;
  }
  ESP_LOGI(TAG, "running image confirmed");
  return true;
}

} // namespace esp32
