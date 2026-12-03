/// @file
/// The bench apps' serial console: a UART REPL whose commands call member functions, and
/// parsing of their arguments.

#pragma once

#include <esp_console.h>

#include <cstdint>
#include <optional>

namespace bench
{

/// A UART console whose commands call member functions.
class Console
{
public:
  /// Create the REPL; nothing runs until `start`. Aborts on a driver error.
  ///
  /// @param[in] prompt the prompt; must live for the whole program.
  explicit Console(const char* prompt);

  /// Register a command that calls `(owner.*handler)(argc, argv)`.
  ///
  /// @param[in] owner the handler's object; must live for the whole program.
  /// @param[in] name the command.
  /// @param[in] help the description `help` prints.
  /// @param[in] hint the arguments `help` prints.
  /// @param[in] handler returns 0, or nonzero after printing its usage.
  template <typename Owner>
  void add(Owner& owner, const char* name, const char* help, const char* hint,
           int (Owner::*handler)(int argc, char** argv))
  {
    /// A handler bound to its object.
    struct Binding
    {
      Owner* owner{};                       ///< The handler's object.
      int (Owner::*handler)(int, char**){}; ///< The handler.
    };
    // One small allocation per command at startup: the console keeps the context pointer.
    registerCommand(name, help, hint, new Binding{&owner, handler},
                    [](void* context, int argc, char** argv)
                    {
                      const auto* binding{static_cast<const Binding*>(context)};
                      return (binding->owner->*binding->handler)(argc, argv);
                    });
  }

  /// Add the `help` command and start the REPL task.
  void start();

private:
  /// Register a command with the console component.
  ///
  /// @param[in] name the command.
  /// @param[in] help the description `help` prints.
  /// @param[in] hint the arguments `help` prints.
  /// @param[in] context passed to `func`; must live for the whole program.
  /// @param[in] func the command's entry point.
  void registerCommand(const char* name, const char* help, const char* hint, void* context,
                       esp_console_cmd_func_with_context_t func);

  esp_console_repl_t* m_repl{}; ///< The REPL.
};

/// Parse a whole unsigned decimal number.
///
/// @param[in] text the text to parse.
///
/// @return the number, or none if the text is not one.
std::optional<uint32_t> parseU32(const char* text);

/// Parse a finite decimal number with an optional fraction.
///
/// @param[in] text the text to parse.
///
/// @return the number, or none if the text is not one.
std::optional<double> parseDouble(const char* text);

} // namespace bench
