/// @file
/// Shared test fake for core::FirmwareUpdateTarget.

#pragma once

#include "core/hw/firmware_update_target.hpp"

#include <cstddef>
#include <functional>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace test
{

/// Records every call in order and returns whatever the test set.
///
/// Calls are logged as `begin`, `write`, `finish`, `activate`, `abort` and `markValid`.
/// `onCall`, if set, runs at the start of each of those calls with its name, so a test can
/// block a call to hold the caller inside it.
class FakeFirmwareUpdateTarget final : public core::FirmwareUpdateTarget
{
public:
  [[nodiscard]] uint32_t slotSizeBytes() const override { return slotSize; }

  [[nodiscard]] bool begin() override
  {
    record("begin");
    return beginOk;
  }

  [[nodiscard]] bool write(std::span<const std::byte> bytes) override
  {
    record("write");
    if (writeOk)
    {
      written.insert(written.end(), bytes.begin(), bytes.end());
    }
    return writeOk;
  }

  [[nodiscard]] std::optional<core::Sha256Digest> finish() override
  {
    record("finish");
    return finishHash;
  }

  [[nodiscard]] bool activate() override
  {
    record("activate");
    return activateOk;
  }

  void abort() override { record("abort"); }

  [[nodiscard]] bool pendingVerify() const override { return pending; }

  [[nodiscard]] bool markValid() override
  {
    record("markValid");
    return markValidOk;
  }

  uint32_t slotSize{1000};                      ///< Value `slotSizeBytes()` returns.
  bool beginOk{true};                           ///< Value `begin()` returns.
  bool writeOk{true};                           ///< Value `write()` returns.
  std::optional<core::Sha256Digest> finishHash; ///< Value `finish()` returns.
  bool activateOk{true};                        ///< Value `activate()` returns.
  bool pending{false};                          ///< Value `pendingVerify()` returns.
  bool markValidOk{true};                       ///< Value `markValid()` returns.
  std::vector<std::string> calls;               ///< Calls so far, in order.
  std::vector<std::byte> written;               ///< Bytes accepted by `write()`.
  std::function<void(std::string_view)> onCall; ///< Runs first in each logged call.

private:
  /// Run `onCall`, then log the call.
  ///
  /// @param[in] call the call's name.
  void record(std::string_view call)
  {
    if (onCall)
    {
      onCall(call);
    }
    calls.emplace_back(call);
  }
};

} // namespace test
