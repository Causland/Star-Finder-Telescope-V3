/// @file
/// The control runner.

#include "runtime/control_runner.hpp"

namespace runtime
{

ControlRunner::ControlRunner(core::ControlLoop& loop) : m_loop{loop} {}

} // namespace runtime
