/// @file
/// The telescope's Wi-Fi access point, which the ground station joins.

#pragma once

namespace esp32
{

/// Start the network interface, the default event loop, and a WPA2 access point. Needs
/// `startNvs` (`esp32/nvs_settings_store.hpp`) first: the Wi-Fi driver keeps calibration data
/// in NVS.
///
/// The SSID and password come from `CONFIG_TELESCOPE_WIFI_SSID` and
/// `CONFIG_TELESCOPE_WIFI_PASSWORD` (set in `telescope/sdkconfig.local`). The telescope is
/// at 192.168.4.1 and hands out addresses to stations by DHCP. Call once at startup, before
/// anything opens a socket; aborts on any error.
void startWifiAp();

} // namespace esp32
