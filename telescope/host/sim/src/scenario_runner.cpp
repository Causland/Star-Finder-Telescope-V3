/// @file
/// Applies the scenario's timed events and the runtime commands read from standard input.

#include "sim/scenario_runner.hpp"

#include "sim/sim_command.hpp"

#include <poll.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <expected>
#include <string>
#include <utility>

namespace sim
{
namespace
{

/// Longest wait for input before checking events and `stop` again, in ms.
constexpr int POLL_INTERVAL_MS{50};

/// µs per ms.
constexpr uint64_t US_PER_MS{1000};

} // namespace

// NOLINTBEGIN(bugprone-easily-swappable-parameters): two streams, named.
ScenarioRunner::ScenarioRunner(const Clock& clock, Mount& mount, SimGpsStream& gps,
                               std::vector<ScenarioEvent_t> events, int inputFd, std::FILE* out,
                               std::FILE* errors, LogRing* logs)
    // NOLINTEND(bugprone-easily-swappable-parameters)
    : m_clock{clock}, m_mount{mount}, m_gps{gps}, m_events{std::move(events)}, m_inputFd{inputFd},
      m_out{out}, m_errors{errors}, m_logs{logs}
{
}

void ScenarioRunner::logToGround(core::LogLevel level, const std::string& text) const
{
  if (m_logs == nullptr)
  {
    return;
  }
  m_logs->write(level, std::string{core::levelLetter(level)} + " (" +
                           std::to_string(m_clock.nowUs() / 1000) + ") sim: " + text);
}

ScenarioRunner::~ScenarioRunner()
{
  stop();
}

void ScenarioRunner::start()
{
  m_thread = std::thread{[this] { run(); }};
}

void ScenarioRunner::stop()
{
  m_stopping.store(true);
  if (m_thread.joinable())
  {
    m_thread.join();
  }
}

/// @details Waits on the input for at most `POLL_INTERVAL_MS`, or until the next event's time
/// if that is sooner. Without input it sleeps instead.
void ScenarioRunner::run()
{
  while (!m_stopping.load())
  {
    const uint64_t nowUs{m_clock.nowUs()};
    for (; m_nextEvent < m_events.size() && m_events.at(m_nextEvent).atUs <= nowUs; ++m_nextEvent)
    {
      const SimCommand& command{m_events.at(m_nextEvent).command};
      applySimCommand(command, nowUs, m_mount, m_gps);
      (void)std::fprintf(m_out, "event: %s\n", simCommandText(command).c_str());
      (void)std::fflush(m_out);
      logToGround(core::LogLevel::INFO, "event " + simCommandText(command));
    }

    int waitMs{POLL_INTERVAL_MS};
    if (m_nextEvent < m_events.size())
    {
      const uint64_t untilUs{m_events.at(m_nextEvent).atUs - nowUs};
      waitMs = static_cast<int>(
          std::min<uint64_t>(POLL_INTERVAL_MS, (untilUs + US_PER_MS - 1) / US_PER_MS));
    }
    if (m_inputFd < 0)
    {
      std::this_thread::sleep_for(std::chrono::milliseconds{waitMs});
      continue;
    }
    pollfd input{.fd = m_inputFd, .events = POLLIN, .revents = 0};
    const int ready{poll(&input, 1, waitMs)};
    if (ready > 0)
    {
      readInput();
    }
    else if (ready < 0 && errno != EINTR)
    {
      m_inputFd = -1;
    }
  }
}

void ScenarioRunner::readInput()
{
  constexpr std::size_t CHUNK_BYTES{512};
  std::array<char, CHUNK_BYTES> chunk{};
  const ssize_t count{read(m_inputFd, chunk.data(), chunk.size())};
  if (count < 0 && errno == EINTR)
  {
    return;
  }
  if (count <= 0)
  {
    // End of input, or an error reading it: stop reading, keep running.
    m_inputFd = -1;
    handleLine(m_pending);
    m_pending.clear();
    return;
  }
  m_pending.append(chunk.data(), static_cast<std::size_t>(count));
  std::size_t lineEnd{m_pending.find('\n')};
  while (lineEnd != std::string::npos)
  {
    handleLine(std::string_view{m_pending}.substr(0, lineEnd));
    m_pending.erase(0, lineEnd + 1);
    lineEnd = m_pending.find('\n');
  }
}

void ScenarioRunner::handleLine(std::string_view line)
{
  if (line.find_first_not_of(" \t\r") == std::string_view::npos)
  {
    return;
  }
  const std::expected<SimCommand, std::string> command{parseSimCommand(line)};
  if (!command)
  {
    (void)std::fprintf(m_errors, "error: %s\n", command.error().c_str());
    (void)std::fflush(m_errors);
    logToGround(core::LogLevel::WARN, "bad command line: " + command.error());
    return;
  }
  applySimCommand(*command, m_clock.nowUs(), m_mount, m_gps);
  (void)std::fprintf(m_out, "event: %s\n", simCommandText(*command).c_str());
  (void)std::fflush(m_out);
  logToGround(core::LogLevel::INFO, "event " + simCommandText(*command));
}

} // namespace sim
