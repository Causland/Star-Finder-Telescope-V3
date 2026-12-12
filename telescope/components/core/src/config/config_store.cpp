/// @file
/// The config store: loading at boot, staging, committing, and saving.

#include "core/config/config_store.hpp"

#include <pb_decode.h>
#include <pb_encode.h>

#include <cassert>
#include <span>

namespace core
{

const char* sourceName(ConfigSource source)
{
  switch (source)
  {
  case ConfigSource::STORED:
    return "STORED";
  case ConfigSource::NOTHING_STORED:
    return "NOTHING_STORED";
  case ConfigSource::UNREADABLE:
    return "UNREADABLE";
  case ConfigSource::INVALID:
    return "INVALID";
  }
  return "UNKNOWN"; // unreachable: every value handled
}

ConfigStore::ConfigStore(const Config_t& defaults, SettingsStore& settings)
    : m_defaults{defaults}, m_settings{settings}, m_boot{load()}, m_current{m_boot}
{
  assert(validateConfig(m_defaults).has_value() && "the composition root's defaults are invalid");
}

const Config_t& ConfigStore::current() const
{
  return m_current;
}

const std::optional<FieldPath>& ConfigStore::invalidField() const
{
  return m_invalidField;
}

std::expected<Config_t, FieldPath> ConfigStore::stage(const starfinder_Config& changes)
{
  m_staged.reset();
  auto merged{mergeConfig(m_current, changes)};
  if (merged)
  {
    m_staged = *merged;
  }
  return merged;
}

const Config_t& ConfigStore::stageDefaults()
{
  return m_staged.emplace(m_defaults);
}

bool ConfigStore::commit()
{
  assert(m_staged.has_value() && "commit without a staged config");
  if (m_staged)
  {
    m_current = *m_staged;
    m_staged.reset();
    m_unsaved = true;
  }
  return needsReboot(m_boot, m_current);
}

void ConfigStore::discard()
{
  m_staged.reset();
}

std::expected<void, int> ConfigStore::save()
{
  // cppcheck-suppress ignoredReturnValue ; false positive: it initializes `wire`.
  const starfinder_Config wire{toWire(m_current)};
  pb_ostream_t stream{pb_ostream_from_buffer(m_blob.data(), m_blob.size())};
  // The buffer holds the largest Config, so encoding cannot fail.
  [[maybe_unused]] const bool encoded{pb_encode(&stream, starfinder_Config_fields, &wire)};
  assert(encoded);
  if (auto saved{m_settings.save(std::as_bytes(std::span{m_blob}.first(stream.bytes_written)))};
      !saved)
  {
    return saved;
  }
  m_unsaved = false;
  return {};
}

ConfigSnapshot_t ConfigStore::snapshot() const
{
  return {.source = m_source, .unsaved = m_unsaved};
}

/// @details
/// The blob is plain protobuf, so a blob from another build loads: fields it lacks take the
/// defaults through the merge, and fields this build does not know are skipped.
Config_t ConfigStore::load()
{
  const std::optional<std::size_t> length{
      m_settings.load(std::as_writable_bytes(std::span{m_blob}))};
  if (!length)
  {
    m_source = ConfigSource::NOTHING_STORED;
    return m_defaults;
  }
  starfinder_Config stored starfinder_Config_init_zero;
  pb_istream_t stream{pb_istream_from_buffer(m_blob.data(), *length)};
  if (!pb_decode(&stream, starfinder_Config_fields, &stored))
  {
    m_source = ConfigSource::UNREADABLE;
    return m_defaults;
  }
  auto merged{mergeConfig(m_defaults, stored)};
  if (!merged)
  {
    m_source = ConfigSource::INVALID;
    m_invalidField = merged.error();
    return m_defaults;
  }
  m_source = ConfigSource::STORED;
  return *merged;
}

} // namespace core
