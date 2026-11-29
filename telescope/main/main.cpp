/// @file
/// ESP32 entry point and composition root.

#include "core/core.hpp"

#include <esp_app_desc.h>
#include <esp_log.h>

namespace
{
constexpr const char* TAG = "main";
} // namespace

/// ESP-IDF application entry point, called once the scheduler is running.
extern "C" void app_main()
{
  ESP_LOGI(TAG, "Telescope firmware %s", esp_app_get_description()->version);
}
