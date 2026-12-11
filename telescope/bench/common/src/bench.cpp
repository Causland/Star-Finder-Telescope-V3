/// @file
/// The bench servos' drivers and the clock.

#include "bench/bench.hpp"

#include <driver/mcpwm_cap.h>
#include <esp_err.h>
#include <esp_timer.h>

namespace bench
{

BenchServos startServoDrivers()
{
  static esp32::McpwmPwmOutput azPwm{AZ_CONTROL_GPIO, 0};
  static esp32::McpwmPwmOutput elPwm{EL_CONTROL_GPIO, 0};
  ESP_ERROR_CHECK(azPwm.init());
  ESP_ERROR_CHECK(elPwm.init());

  mcpwm_cap_timer_handle_t captureTimer{};
  mcpwm_capture_timer_config_t timerConfig{};
  timerConfig.group_id = 0;
  timerConfig.clk_src = MCPWM_CAPTURE_CLK_SRC_DEFAULT;
  ESP_ERROR_CHECK(mcpwm_new_capture_timer(&timerConfig, &captureTimer));
  static esp32::McpwmPulseCapture azCapture{AZ_FEEDBACK_GPIO, captureTimer};
  static esp32::McpwmPulseCapture elCapture{EL_FEEDBACK_GPIO, captureTimer};
  ESP_ERROR_CHECK(azCapture.init());
  ESP_ERROR_CHECK(elCapture.init());
  ESP_ERROR_CHECK(mcpwm_capture_timer_enable(captureTimer));
  ESP_ERROR_CHECK(mcpwm_capture_timer_start(captureTimer));

  return {.az = {.pwm = azPwm, .capture = azCapture}, .el = {.pwm = elPwm, .capture = elCapture}};
}

uint64_t nowUs()
{
  return static_cast<uint64_t>(esp_timer_get_time());
}

} // namespace bench
