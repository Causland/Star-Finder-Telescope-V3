/// @file
/// Shared test fake for core::FirmwareUpdateTarget.

#pragma once

#include "core/hw/firmware_update_target.hpp"

#include <cstddef>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace test
{

/// Records every call in order and returns whatever the test set.
///
/// Calls are logged as `begin`, `write`, `finish`, `activate`, `abort` and `markValid`.
class FakeFirmwareUpdateTarget final : public core::FirmwareUpdateTarget
{
public:
  [[nodiscard]] uint32_t slotSizeBytes() const override { return slotSize; }

  [[nodiscard]] bool begin() override
  {
    calls.emplace_back("begin");
    return beginOk;
  }

  [[nodiscard]] bool write(std::span<const std::byte> bytes) override
  {
    calls.emplace_back("write");
    if (writeOk)
    {
      written.insert(written.end(), bytes.begin(), bytes.end());
    }
    return writeOk;
  }

  [[nodiscard]] std::optional<core::Sha256_t> finish() override
  {
    calls.emplace_back("finish");
    return finishHash;
  }

  [[nodiscard]] bool activate() override
  {
    calls.emplace_back("activate");
    return activateOk;
  }

  void abort() override { calls.emplace_back("abort"); }

  [[nodiscard]] bool pendingVerify() const override { return pending; }

  void markValid() override { calls.emplace_back("markValid"); }

  uint32_t slotSize{1000};                    ///< Value `slotSizeBytes()` returns.
  bool beginOk{true};                         ///< Value `begin()` returns.
  bool writeOk{true};                         ///< Value `write()` returns.
  std::optional<core::Sha256_t> finishHash{}; ///< Value `finish()` returns.
  bool activateOk{true};                      ///< Value `activate()` returns.
  bool pending{false};                        ///< Value `pendingVerify()` returns.
  std::vector<std::string> calls;             ///< Calls so far, in order.
  std::vector<std::byte> written;             ///< Bytes accepted by `write()`.
};

} // namespace test
