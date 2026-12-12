/// @file
/// The network loop: one pass over results, the connection, output, and request frames.

#include "runtime/network_loop.hpp"

#include <cassert>
#include <variant>

namespace runtime
{

NetworkLoop::NetworkLoop(CommandServer& server, core::CommandDispatcher& dispatcher,
                         uint64_t silenceTimeoutUs)
    : m_server{server}, m_dispatcher{dispatcher}, m_monitor{silenceTimeoutUs}
{
}

/// @details
/// A response goes out only if the connection that sent the request is still the current
/// one; after a drop or replacement the dispatcher is still completed (so it can take the
/// next request) and the response is discarded. The link monitor gets this pass's
/// disconnect, connect, and command activity; a connection accepted and lost in the same
/// pass is reported as a connect followed by a disconnect.
std::optional<core::Intent_t> NetworkLoop::step(uint64_t nowUs,
                                                std::span<const core::IntentResult_t> results)
{
  for (const core::IntentResult_t& result : results)
  {
    const std::optional<starfinder_Response> response{m_dispatcher.complete(result)};
    if (response && m_inFlightConnection == m_connection)
    {
      send(*response);
    }
  }

  const bool accepted{m_server.acceptPending()};
  if (accepted)
  {
    ++m_connection;
    m_decoder.reset();
    m_helloReceived = false;
  }

  m_server.flush();
  const FramesRead_t read{readFrames(nowUs)};

  const bool clientNow{m_server.hasClient()};
  m_state = m_monitor.step(nowUs, {.disconnected = m_linkUp && (accepted || !clientNow),
                                   .connected = accepted,
                                   .commandReceived = read.commandReceived});
  if (accepted && !clientNow)
  {
    m_state = m_monitor.step(nowUs, {.disconnected = true});
  }
  m_linkUp = clientNow;
  return read.intent;
}

void NetworkLoop::busy(uint64_t nowUs)
{
  // cppcheck-suppress ignoredReturnValue ; false positive: it initializes `response`.
  const starfinder_Response response{m_dispatcher.busy(nowUs)};
  if (m_inFlightConnection == m_connection)
  {
    send(response);
  }
}

core::LinkSnapshot_t NetworkLoop::snapshot() const
{
  return {.state = m_state,
          .connections = m_monitor.connections(),
          .bytesIn = m_server.bytesIn(),
          .bytesOut = m_server.bytesOut(),
          .udpDrops = {}};
}

/// @details
/// Responses are matched to requests by order, so a frame is taken only when the previous
/// response has been fully sent and no request is in flight. Bytes are received only when
/// no complete frame is buffered. Before `Hello`, any other request is refused with
/// `hello_first` and the connection stays open; the refusal still counts as activity. At
/// most `MAX_FRAMES_PER_PASS` frames are taken; the rest stay buffered for the next pass.
NetworkLoop::FramesRead_t NetworkLoop::readFrames(uint64_t nowUs)
{
  FramesRead_t read;
  std::size_t frames{};
  while (frames < MAX_FRAMES_PER_PASS && m_server.hasClient() && !m_server.sending() &&
         !m_dispatcher.inFlight())
  {
    const auto frame{m_decoder.next()};
    if (!frame)
    {
      m_server.closeClient();
      return read;
    }
    if (!*frame)
    {
      const std::optional<std::size_t> received{m_server.receive(m_decoder.space())};
      if (!received || *received == 0)
      {
        return read; // closed, or nothing waiting
      }
      m_decoder.commit(*received);
      continue;
    }

    ++frames;
    const std::optional<starfinder_Request> request{core::decodeRequest(**frame)};
    if (!request)
    {
      m_server.closeClient();
      return read;
    }
    read.commandReceived = true;
    if (request->which_command == starfinder_Request_hello_tag)
    {
      m_helloReceived = true;
    }
    else if (!m_helloReceived)
    {
      send(m_dispatcher.helloFirst(nowUs));
      continue;
    }

    const core::DispatchOutcome outcome{m_dispatcher.handle(nowUs, *request)};
    if (const auto* response{std::get_if<starfinder_Response>(&outcome)})
    {
      send(*response);
    }
    else if (const auto* intent{std::get_if<core::Intent_t>(&outcome)})
    {
      m_inFlightConnection = m_connection;
      read.intent = *intent;
      return read;
    }
  }
  return read;
}

/// @details
/// Output is empty here: frames are read only when nothing is being sent, and none are read
/// while a request is in flight, so each response is queued after the previous one has gone
/// out. Flushing at once lets the next frame be taken in the same pass. A response that
/// cannot be encoded leaves the client waiting for an answer that will never come, so the
/// connection is closed.
void NetworkLoop::send(const starfinder_Response& response)
{
  if (!m_server.hasClient())
  {
    return;
  }
  assert(!m_server.sending());
  const std::span<const std::byte> bytes{core::encodeResponse(response, m_frame)};
  if (bytes.empty())
  {
    m_server.closeClient();
    return;
  }
  m_server.queue(bytes);
  m_server.flush();
}

} // namespace runtime
