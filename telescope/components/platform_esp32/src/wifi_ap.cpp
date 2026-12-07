/// @file
/// The telescope's Wi-Fi access point, which the ground station joins.

#include "esp32/wifi_ap.hpp"

#include <esp_err.h>
#include <esp_event.h>
#include <esp_log.h>
#include <esp_netif.h>
#include <esp_wifi.h>
#include <nvs_flash.h>
#include <sdkconfig.h>

#include <algorithm>
#include <cstdint>
#include <string_view>

static_assert(sizeof(CONFIG_TELESCOPE_WIFI_PASSWORD) > 8,
              "Set CONFIG_TELESCOPE_WIFI_PASSWORD (8+ characters) in telescope/sdkconfig.local; "
              "see telescope/README.md");

namespace esp32
{

namespace
{

/// Log tag for the access point.
constexpr const char* TAG{"wifi_ap"};

/// Network name, from Kconfig.
constexpr std::string_view SSID{CONFIG_TELESCOPE_WIFI_SSID};

/// WPA2 passphrase, from Kconfig (`telescope/sdkconfig.local`).
constexpr std::string_view PASSWORD{CONFIG_TELESCOPE_WIFI_PASSWORD};

/// 2.4 GHz channel the access point uses.
constexpr uint8_t CHANNEL{1};

/// Most stations joined at once: the ground station plus a spare.
constexpr uint8_t MAX_STATIONS{4};

static_assert(!SSID.empty() && SSID.size() <= sizeof(wifi_ap_config_t::ssid),
              "CONFIG_TELESCOPE_WIFI_SSID must be 1 to 32 characters");
static_assert(PASSWORD.size() < sizeof(wifi_ap_config_t::password),
              "CONFIG_TELESCOPE_WIFI_PASSWORD must be at most 63 characters");

// NOLINTBEGIN(misc-const-correctness): ESP_ERROR_CHECK declares a non-const local.

/// Start NVS, which the Wi-Fi driver keeps calibration data in. A partition that is full or
/// from a newer NVS format is erased and started again.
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

} // namespace

void startWifiAp()
{
  startNvs();
  ESP_ERROR_CHECK(esp_netif_init());
  ESP_ERROR_CHECK(esp_event_loop_create_default());
  // The default access point interface is 192.168.4.1/24 with a DHCP server.
  esp_netif_t* const netif{esp_netif_create_default_wifi_ap()};
  // The telescope has no internet: offer no default route, so a ground station keeps its own
  // internet connection while joined.
  uint8_t offerRouter{0};
  ESP_ERROR_CHECK(esp_netif_dhcps_stop(netif));
  ESP_ERROR_CHECK(esp_netif_dhcps_option(netif, ESP_NETIF_OP_SET,
                                         ESP_NETIF_ROUTER_SOLICITATION_ADDRESS, &offerRouter,
                                         sizeof(offerRouter)));
  ESP_ERROR_CHECK(esp_netif_dhcps_start(netif));

  const wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
  ESP_ERROR_CHECK(esp_wifi_init(&init));
  // The configuration comes from Kconfig every boot; keep the password out of NVS.
  ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));

  wifi_config_t config{};
  std::ranges::copy(SSID, config.ap.ssid);
  config.ap.ssid_len = SSID.size();
  std::ranges::copy(PASSWORD, config.ap.password);
  config.ap.channel = CHANNEL;
  config.ap.authmode = WIFI_AUTH_WPA2_PSK;
  config.ap.max_connection = MAX_STATIONS;
  ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
  ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &config));
  ESP_ERROR_CHECK(esp_wifi_start());
  ESP_LOGI(TAG, "access point \"%s\" up on channel %u", CONFIG_TELESCOPE_WIFI_SSID,
           static_cast<unsigned>(CHANNEL));
}

// NOLINTEND(misc-const-correctness)

} // namespace esp32
