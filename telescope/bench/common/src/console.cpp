/// @file
/// The bench apps' serial console and argument parsing.

#include "bench/console.hpp"

#include <esp_err.h>

#include <cmath>
#include <cstdint>
#include <cstdlib>

namespace bench
{

Console::Console(const char* prompt)
{
  esp_console_repl_config_t replConfig = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
  replConfig.prompt = prompt;
  esp_console_dev_uart_config_t uartConfig = ESP_CONSOLE_DEV_UART_CONFIG_DEFAULT();
  ESP_ERROR_CHECK(esp_console_new_repl_uart(&uartConfig, &replConfig, &m_repl));
}

void Console::start()
{
  ESP_ERROR_CHECK(esp_console_register_help_command());
  ESP_ERROR_CHECK(esp_console_start_repl(m_repl));
}

void Console::registerCommand(const char* name, const char* help, const char* hint, void* context,
                              esp_console_cmd_func_with_context_t func)
{
  esp_console_cmd_t cmd{};
  cmd.command = name;
  cmd.help = help;
  cmd.hint = hint;
  cmd.func_w_context = func;
  cmd.context = context;
  ESP_ERROR_CHECK(esp_console_cmd_register(&cmd));
}

std::optional<uint32_t> parseU32(const char* text)
{
  char* end{};
  const unsigned long value{std::strtoul(text, &end, 10)};
  if (end == text || *end != '\0' || value > UINT32_MAX)
  {
    return std::nullopt;
  }
  return static_cast<uint32_t>(value);
}

std::optional<double> parseDouble(const char* text)
{
  char* end{};
  const double value{std::strtod(text, &end)};
  if (end == text || *end != '\0' || !std::isfinite(value))
  {
    return std::nullopt;
  }
  return value;
}

} // namespace bench
