/// @file
/// NVS start-up and the config blob.

#include "esp32/nvs_settings_store.hpp"

#include <esp_err.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <nvs.h>
#include <nvs_flash.h>

#include <cstdint>

namespace esp32
{
namespace
{
/// Log tag.
constexpr const char* TAG{"nvs"};

/// NVS namespace of the telescope's settings.
constexpr const char* NAMESPACE{"telescope"};

/// Key of the config blob.
constexpr const char* CONFIG_KEY{"config"};
} // namespace

// NOLINTBEGIN(misc-const-correctness): ESP_ERROR_CHECK declares a non-const local.
void startNvs()
{
  esp_err_t err{nvs_flash_init()};
  if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND)
  {
    ESP_LOGW(TAG, "erasing NVS: %s", esp_err_to_name(err));
    ESP_ERROR_CHECK(nvs_flash_erase());
    err = nvs_flash_init();
  }
  ESP_ERROR_CHECK(err);
}
// NOLINTEND(misc-const-correctness)

std::optional<std::size_t> NvsSettingsStore::load(std::span<std::byte> buffer)
{
  nvs_handle_t handle{};
  esp_err_t err{nvs_open(NAMESPACE, NVS_READONLY, &handle)};
  if (err == ESP_ERR_NVS_NOT_FOUND)
  {
    return std::nullopt; // nothing was ever saved
  }
  if (err != ESP_OK)
  {
    ESP_LOGE(TAG, "config: open failed (%s)", esp_err_to_name(err));
    return std::nullopt;
  }
  std::size_t length{buffer.size()};
  err = nvs_get_blob(handle, CONFIG_KEY, buffer.data(), &length);
  nvs_close(handle);
  if (err == ESP_ERR_NVS_NOT_FOUND)
  {
    return std::nullopt;
  }
  if (err != ESP_OK)
  {
    ESP_LOGE(TAG, "config: read failed (%s)", esp_err_to_name(err));
    return std::nullopt;
  }
  return length;
}

std::expected<void, int> NvsSettingsStore::save(std::span<const std::byte> blob)
{
  const int64_t startUs{esp_timer_get_time()};
  nvs_handle_t handle{};
  esp_err_t err{nvs_open(NAMESPACE, NVS_READWRITE, &handle)};
  if (err == ESP_OK)
  {
    err = nvs_set_blob(handle, CONFIG_KEY, blob.data(), blob.size());
    if (err == ESP_OK)
    {
      err = nvs_commit(handle);
    }
    nvs_close(handle);
  }
  const int64_t elapsedUs{esp_timer_get_time() - startUs};
  if (err != ESP_OK)
  {
    ESP_LOGE(TAG, "config save failed after %lld us (%s)", static_cast<long long>(elapsedUs),
             esp_err_to_name(err));
    return std::unexpected{err};
  }
  // The save-stall measurement (config-store.md): logged on every save.
  ESP_LOGI(TAG, "config saved: %u bytes in %lld.%03lld ms", static_cast<unsigned>(blob.size()),
           static_cast<long long>(elapsedUs / 1000), static_cast<long long>(elapsedUs % 1000));
  return {};
}

} // namespace esp32
