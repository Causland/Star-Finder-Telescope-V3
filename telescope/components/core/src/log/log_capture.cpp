/// @file
/// Log capture: raw line parsing and the multi-producer ring.

#include "core/log/log_capture.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

namespace core
{

namespace
{

constexpr char ESCAPE{'\x1b'}; ///< Starts an ANSI sequence.

/// @param[in] letter a candidate level letter.
/// @param[out] level the level, if the letter is one.
/// @return the letter names a level.
bool levelFromLetter(char letter, LogLevel& level)
{
  switch (letter)
  {
  case 'E':
    level = LogLevel::ERROR;
    return true;
  case 'W':
    level = LogLevel::WARN;
    return true;
  case 'I':
    level = LogLevel::INFO;
    return true;
  case 'D':
    level = LogLevel::DEBUG;
    return true;
  case 'V':
    level = LogLevel::VERBOSE;
    return true;
  default:
    return false;
  }
}

/// @param[in] text text that may end in the first part of a UTF-8 sequence.
/// @return `text` without such an incomplete last sequence.
std::string_view trimIncompleteUtf8(std::string_view text)
{
  constexpr std::size_t LONGEST_SEQUENCE{4};
  for (std::size_t back{1}; back <= std::min(LONGEST_SEQUENCE - 1, text.size()); ++back)
  {
    const auto byte{static_cast<unsigned char>(text[text.size() - back])};
    if ((byte & 0xC0U) == 0x80U)
    {
      continue; // a continuation byte: keep looking for its lead byte
    }
    std::size_t needed{1};
    if ((byte & 0xE0U) == 0xC0U)
    {
      needed = 2;
    }
    else if ((byte & 0xF0U) == 0xE0U)
    {
      needed = 3;
    }
    else if ((byte & 0xF8U) == 0xF0U)
    {
      needed = 4;
    }
    return needed > back ? text.substr(0, text.size() - back) : text;
  }
  return text;
}

} // namespace

LogLine_t parseLogLine(std::string_view raw, bool rawTruncated)
{
  std::array<char, RAW_LOG_MAX> clean{};
  std::size_t length{};
  std::size_t i{};
  for (; i < raw.size() && length < clean.size(); ++i)
  {
    if (raw[i] == ESCAPE && i + 1 == raw.size())
    {
      continue; // a lone escape at the end: the start of a sequence that was cut off
    }
    if (raw[i] == ESCAPE && raw[i + 1] == '[')
    {
      i += 2; // skip to the final byte of the sequence
      while (i < raw.size() && (raw[i] < '@' || raw[i] > '~'))
      {
        ++i;
      }
      continue;
    }
    clean.at(length) = raw[i];
    ++length;
  }

  const bool cut{rawTruncated || i < raw.size()};
  std::string_view text{clean.data(), length};
  if (cut)
  {
    text = trimIncompleteUtf8(text); // a cut can end inside a multi-byte character
  }
  LogLevel level{LogLevel::INFO};
  // The prefix is `L (`: the letter, a space, an opening bracket.
  if (text.size() >= 3 && text[1] == ' ' && text[2] == '(')
  {
    (void)levelFromLetter(text[0], level);
  }
  LogLine_t line{makeLogLine(level, text)};
  line.truncated = line.truncated || cut;
  return line;
}

LogCapture::LogCapture()
{
  for (std::size_t i{}; i < m_slots.size(); ++i)
  {
    m_slots.at(i).sequence.store(i, std::memory_order_relaxed);
  }
}

/// @details A bounded multi-producer queue after Vyukov: a producer claims a position with a
/// compare-and-swap, fills the slot, then publishes it by moving the slot's sequence. A slot
/// whose sequence is behind its position still holds an unread line, so the ring is full.
void LogCapture::push(std::string_view raw, bool rawTruncated)
{
  std::size_t pos{m_tail.load(std::memory_order_relaxed)};
  for (;;)
  {
    Slot_t& slot{m_slots.at(pos % m_slots.size())};
    const std::size_t sequence{slot.sequence.load(std::memory_order_acquire)};
    if (sequence == pos)
    {
      if (m_tail.compare_exchange_weak(pos, pos + 1, std::memory_order_relaxed))
      {
        const std::size_t length{std::min(raw.size(), slot.raw.size())};
        std::copy_n(raw.begin(), length, slot.raw.begin());
        slot.length = static_cast<uint8_t>(length);
        slot.truncated = rawTruncated || raw.size() > length;
        slot.sequence.store(pos + 1, std::memory_order_release);
        return;
      }
    }
    else if (sequence < pos)
    {
      m_lost.fetch_add(1, std::memory_order_relaxed);
      return;
    }
    else
    {
      pos = m_tail.load(std::memory_order_relaxed);
    }
  }
}

std::size_t LogCapture::drain(std::span<LogLine_t> out)
{
  std::size_t taken{};
  while (taken < out.size())
  {
    Slot_t& slot{m_slots.at(m_head % m_slots.size())};
    if (slot.sequence.load(std::memory_order_acquire) != m_head + 1)
    {
      break; // empty, or the producer is still filling this slot
    }
    out[taken] = parseLogLine({slot.raw.data(), slot.length}, slot.truncated);
    ++taken;
    slot.sequence.store(m_head + m_slots.size(), std::memory_order_release);
    ++m_head;
  }
  return taken;
}

uint32_t LogCapture::lost() const
{
  return m_lost.load(std::memory_order_relaxed);
}

} // namespace core
