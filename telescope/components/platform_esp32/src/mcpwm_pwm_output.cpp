/// @file
/// MCPWM implementation of core::PwmOutput for a hobby servo.

#include "esp32/mcpwm_pwm_output.hpp"

#include <esp_log.h>

#include <algorithm>

namespace esp32
{

namespace
{

/// Log tag for this driver.
constexpr const char* TAG{"mcpwm_pwm"};

/// Timer counts per second: one count per µs.
constexpr uint32_t RESOLUTION_HZ{1'000'000};

/// Length of one 50 Hz servo frame, in µs (timer counts).
constexpr uint32_t PERIOD_US{20'000};

/// Log a driver error; the caller has no way to act on it.
///
/// @param[in] err the driver's result.
/// @param[in] what the operation that failed.
void logIfError(esp_err_t err, const char* what)
{
  if (err != ESP_OK)
  {
    ESP_LOGE(TAG, "%s: %s", what, esp_err_to_name(err));
  }
}

} // namespace

// NOLINTNEXTLINE(bugprone-easily-swappable-parameters): built once, in the composition root.
McpwmPwmOutput::McpwmPwmOutput(int gpioNum, int groupId) : m_gpioNum{gpioNum}, m_groupId{groupId} {}

esp_err_t McpwmPwmOutput::init()
{
  mcpwm_timer_config_t timerConfig{};
  timerConfig.group_id = m_groupId;
  timerConfig.clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT;
  timerConfig.resolution_hz = RESOLUTION_HZ;
  timerConfig.count_mode = MCPWM_TIMER_COUNT_MODE_UP;
  timerConfig.period_ticks = PERIOD_US;
  if (const esp_err_t err{mcpwm_new_timer(&timerConfig, &m_timer)}; err != ESP_OK)
  {
    return err;
  }

  mcpwm_operator_config_t operatorConfig{};
  operatorConfig.group_id = m_groupId;
  if (const esp_err_t err{mcpwm_new_operator(&operatorConfig, &m_operator)}; err != ESP_OK)
  {
    return err;
  }
  if (const esp_err_t err{mcpwm_operator_connect_timer(m_operator, m_timer)}; err != ESP_OK)
  {
    return err;
  }

  mcpwm_comparator_config_t compareConfig{};
  compareConfig.flags.update_cmp_on_tez = 1;
  if (const esp_err_t err{mcpwm_new_comparator(m_operator, &compareConfig, &m_compare)};
      err != ESP_OK)
  {
    return err;
  }

  mcpwm_generator_config_t generatorConfig{};
  generatorConfig.gen_gpio_num = m_gpioNum;
  if (const esp_err_t err{mcpwm_new_generator(m_operator, &generatorConfig, &m_generator)};
      err != ESP_OK)
  {
    return err;
  }

  // Stopped before the timer runs, so no pulse goes out until the first `setPulseUs`.
  if (const esp_err_t err{mcpwm_generator_set_force_level(m_generator, 0, true)}; err != ESP_OK)
  {
    return err;
  }
  if (const esp_err_t err{mcpwm_generator_set_action_on_timer_event(
          m_generator,
          MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY,
                                       MCPWM_GEN_ACTION_HIGH))};
      err != ESP_OK)
  {
    return err;
  }
  if (const esp_err_t err{mcpwm_generator_set_action_on_compare_event(
          m_generator, MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, m_compare,
                                                      MCPWM_GEN_ACTION_LOW))};
      err != ESP_OK)
  {
    return err;
  }

  if (const esp_err_t err{mcpwm_timer_enable(m_timer)}; err != ESP_OK)
  {
    return err;
  }
  return mcpwm_timer_start_stop(m_timer, MCPWM_TIMER_START_NO_STOP);
}

/// @details Leaving stop: a one-shot low force first, then the hold is released. The line
/// stays low until the next compare or frame-start event, so the first pulse is always whole;
/// releasing the hold mid-frame alone could let a cut-short pulse through.
void McpwmPwmOutput::setPulseUs(uint32_t widthUs)
{
  // The compare value can be at most the timer's peak, one count below the period.
  logIfError(mcpwm_comparator_set_compare_value(m_compare, std::min(widthUs, PERIOD_US - 1)),
             "set compare value");
  if (m_stopped)
  {
    logIfError(mcpwm_generator_set_force_level(m_generator, 0, false), "one-shot low");
    logIfError(mcpwm_generator_set_force_level(m_generator, -1, true), "release hold");
    m_stopped = false;
  }
}

void McpwmPwmOutput::stop()
{
  logIfError(mcpwm_generator_set_force_level(m_generator, 0, true), "hold low");
  m_stopped = true;
}

} // namespace esp32
