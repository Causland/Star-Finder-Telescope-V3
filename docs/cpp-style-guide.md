# C++ Style Guide

Conventions for the telescope firmware (`telescope/`), carried over from V2 and adjusted
as we write code. Layout (indentation, braces, include order, line length) is set by the
repository-wide [`.clang-format`](../.clang-format); run `telescope/tools/format.sh` and
don't format by hand. Correctness and idiom follow the C++ Core Guidelines, enforced in
part by [`telescope/.clang-tidy`](../telescope/.clang-tidy), which also checks the naming
rules below.

## Files

- Headers use `.hpp`, sources use `.cpp`. One class (or one cohesive group of free
  functions) per header/source pair. File names are `lower_snake_case` after the class:
  `PidController` lives in `pid_controller.hpp` / `pid_controller.cpp`.
- Headers start with `#pragma once`.
- Project headers are included with quotes, rooted at the component's `include/`
  directory: `#include "core/core.hpp"`. External and standard headers use angle
  brackets. clang-format sorts and groups includes.
- Code lives in a namespace named after where it is built: `core` (application core),
  `runtime` (portable task loops and the socket shell, `components/runtime`), `esp32`
  (`platform_esp32`), `sim` (host simulator), `bench` (code shared by the bench apps,
  `bench/common`), `test` (shared test code in `host/test`, such as fakes). Helpers private to
  one `.cpp` go in an anonymous namespace.

## Naming

| Kind | Style | Example |
| --- | --- | --- |
| Class, enum, type alias, template parameter | `PascalCase` | `PidController`, `CommandId` |
| Value struct | `PascalCase_t` | `AxisSnapshot_t` |
| Other struct | `PascalCase` | `AxisHardware` |
| Function, method | `camelCase` | `updateTarget()` |
| Variable, parameter (including `const` locals and parameters) | `camelCase` | `targetAngle` |
| Private or protected data member | `m_` + `camelCase` | `m_targetAngle` |
| Field of a struct | `camelCase`, no prefix | `snapshot.angle` |
| Constant: `constexpr`, namespace-scope or `static` `const`, enumerator, macro | `UPPER_SNAKE_CASE` | `MAX_CMD_SIZE` |
| Namespace | `lower_snake_case` | `core`, `esp32` |

`struct` is for plain data: public fields only, no invariants or behavior. A type with any
private or protected member is a `class`.

A struct whose fields are all values (numbers, enums, strings, containers and optionals of
values, other `_t` structs) is a value struct and takes the `_t` suffix: copying it copies
the data. A struct that holds a reference, pointer, view (`std::span`, `std::string_view`),
or callable drops the suffix (`AxisHardware`, `SupervisorInputs`), since copying it shares
what it points to. clang-tidy checks the case but not the suffix.

## Initialization

Brace-initialize every variable and data member that would otherwise start
indeterminate. When the starting value is zero, `false`, `nullptr`, or
default-constructed, use empty braces rather than spelling it out:

```cpp
double angleDeg{};          // not {0.0} or = 0.0
bool settled{};             // not {false}
Servo* servo{};             // not {nullptr}
int settlingTimeSec{-1};    // non-default values go inside the braces
```

Leave the initializer off where it would be redundant:

- the type's default construction already gives the starting value: class types
  (`std::vector`, `std::optional`, `std::string`, ...) and structs whose fields all have
  initializers, including arrays of them (clang-tidy `readability-redundant-member-init`);
- a data member that every constructor sets in its member initializer list. A default
  constructor (implicit or `= default`) sets nothing, so this only applies to a class
  with no default constructor; structs always initialize every field.

```cpp
std::vector<PwmCall_t> m_calls;           // not m_calls{}
std::optional<PulseSample_t> m_sample;    // not m_sample{}
std::array<LimitSwitches_t, 3> limits;    // every field of LimitSwitches_t has `{}`
int m_gpioNum;                            // every constructor sets it; no default constructor
```

## Types

- Values with a defined size (wire fields, registers, timestamps, pulse widths) use
  fixed-width integers: `uint32_t`, `int16_t`. Sizes and indices use `std::size_t`.
- Enumerations are `enum class`, with an explicit underlying type when stored or sent:
  `enum class Mode : uint8_t`.
- Use `auto` only when the type is already visible on the line: casts, `make_*` calls,
  iterators, lambdas, structured bindings.
- Buffers are `std::array` or `std::span<std::byte>`, not raw pointer and length.

## Units

Put the unit in the name whenever a value has one: `settlingTimeSec`, `targetAngleDeg`,
`pulseWidthUs`. The core's units are:

| Quantity | Unit | Type |
| --- | --- | --- |
| Angle | degrees | `double` |
| Telescope time | µs of the telescope clock | `uint64_t` |
| Pulse width, period | µs | `uint32_t` |

Convert at the boundary where a different unit enters (a sensor driver, a message
decoder), not in the middle of the logic.

## Functions and parameters

- Pass cheap types by value: built-in types, enums, `std::span`, `std::string_view`, and
  structs of a few fields. Pass everything else by `const&`. V2's
  `const int&` / `const double&` parameters don't carry over.
- Return results rather than writing through output parameters. Use `T&` only for a
  parameter the function genuinely reads and modifies.
- Don't mark by-value parameters `const` in declarations; it means nothing to the caller.

## Error handling

Exceptions and RTTI are disabled on both builds (ESP-IDF's defaults, mirrored by
`host/CMakeLists.txt`): no `throw`, `try`, `dynamic_cast`, or `typeid`. Report failure in
the return type:

| Situation | Return |
| --- | --- |
| "Nothing yet" is a normal answer (no sample captured, queue empty) | `std::optional<T>` |
| The operation can fail and produces a value | `std::expected<T, E>` |
| The operation can fail and produces no value | `std::expected<void, E>` |
| A hardware interface that can fail in only one way, with a reason nobody reads | `bool`, or `std::optional<T>` when it produces a value |

`E` is the operation's own error type, such as `RejectReason` or `OpenError_t`: use an existing
one if it says what went wrong, else declare a small enum or struct beside the function. In the
last row the driver logs the cause and the caller only needs to know that it failed; `true` is
success. Don't use `bool` or `-1` for success/failure anywhere else. Mark all of these functions
`[[nodiscard]]`, so ignoring an error is a compile warning.

Read a `std::optional` or `std::expected` only after checking it: `if (result)` then
`*result` / `result->field` / `result.error()`, or the monadic `and_then`/`transform`/
`or_else`. Don't call `.value()`: it throws on an empty result, which under
`-fno-exceptions` aborts.

`assert` is for programmer errors that cannot happen in a correct program. Never assert
on anything that comes from hardware, the link, or stored configuration; those are
handled as errors.

## Memory

Allocate during startup. Code that runs on every control tick must not allocate: no
`new`, `make_unique`, growing a `std::vector`, building a `std::string`, or capturing
lambdas into a `std::function` that may allocate. Use `std::array`, fixed-capacity
buffers, or containers reserved at startup.

The composition root (`main`, or the simulator) owns the concrete objects. Components
hold references (`T&`) to their dependencies and never own or delete them. No raw owning
pointers; where ownership has to move, use `std::unique_ptr`.

## Interfaces

Hardware interfaces (`PwmOutput`, `PulseCapture`, ...) are abstract classes:

- Named for what they provide, with no `I` prefix.
- Copy and move are deleted, and the destructor is protected and non-virtual: the core
  never deletes through an interface, and nothing can slice one by copying.
- Implementations are `final` and mark every overridden method `override`.

```cpp
/// Sets the servo pulse width. One instance per axis.
class PwmOutput
{
public:
  PwmOutput() = default;
  PwmOutput(const PwmOutput&) = delete;
  PwmOutput& operator=(const PwmOutput&) = delete;
  PwmOutput(PwmOutput&&) = delete;
  PwmOutput& operator=(PwmOutput&&) = delete;

  /// Set the pulse width; the latest value wins.
  ///
  /// @param[in] widthUs the pulse width, in µs.
  virtual void setPulseUs(uint32_t widthUs) = 0;

  /// Stop sending pulses, leaving the servo unpowered.
  virtual void stop() = 0;

protected:
  ~PwmOutput() = default;
};

/// MCPWM implementation of PwmOutput.
class McpwmPwmOutput final : public PwmOutput
{
public:
  void setPulseUs(uint32_t widthUs) override;
  void stop() override;
};
```

## Tests

- One test file per unit, named `<unit>_test.cpp` (`pid_controller_test.cpp`), in
  `host/test/`.
- `TEST(UnitName, Behavior)`, both in `PascalCase` with no underscores (GoogleTest
  reserves them). The name says what happens:
  `TEST(PidController, ClampsIntegratorAtMinSpeedOffset)`.
- One behavior per test.
- Fakes of hardware interfaces are named `Fake` + the interface (`FakePwmOutput`) and
  shared across tests in `host/test/`.
- A fixture (`class AxisTest : public ::testing::Test`) shares state with its tests through
  protected members, `m_`-prefixed like any other.

## Doxygen

Doxygen comments use `///`. Do not use `/** */`, `//!`, or `@brief`: the first sentence
(up to the first period) is the brief (`JAVADOC_AUTOBRIEF` in the Doxyfile). Tags used:

| Tag | Use |
| --- | --- |
| `@file` | First line of every header and source file |
| `@details` | Above a function definition in the `.cpp`, when its behavior needs explaining |
| `@param[in]` / `@param[out]` / `@param[in,out]` | Every parameter, with its direction |
| `@return` | Every non-`void` function |
| `@note`, `@warning`, `@see` | Sparingly, when it matters to a caller |

Write header comments for the caller: what it does, units, valid ranges, ownership, and
what happens on failure. Don't restate the name (`/// Gets the angle.` on `getAngle()`
adds nothing). How it works belongs in the `.cpp` (`@details`), not the header.

### Header vs source

The header is the documentation. Every public and protected declaration in a header gets
a `///` block. Private members get one too, since they show up in the generated docs and
are read by whoever maintains the class.

The `.cpp` file gets:

- a `/// @file` line describing the file;
- a `/// @details` block above a function definition, when the function's behavior is
  complicated enough that the caller-facing summary in the header doesn't explain it
  (algorithm, filtering, edge cases, timing);
- `///` blocks on things declared *only* in that file (functions and constants in the
  anonymous namespace);
- plain `//` comments inside function bodies explaining *why*, where the code isn't
  obvious.

Don't repeat the header's summary, `@param`, or `@return` in the `.cpp`; duplicated
comments drift. Doxygen merges the two: the generated page shows the header's summary,
parameters, and return value, followed by the `.cpp`'s `@details` text.

### File header

```cpp
/// @file
/// PID controller that closes the loop from a shaped setpoint to an axis angle.

#pragma once
```

### Classes

One `///` block above the class saying what it is responsible for and, if useful, what
it is not.

```cpp
/// Closes the loop from a shaped setpoint to an axis angle for one continuous servo.
///
/// Does not decide whether the axis may move; the caller applies the supervisor's permit.
class PidController
{
  ...
};
```

### Functions

A one-line summary, a blank `///` line, then parameters and return value. Single-line
summaries with no parameters and no return value need nothing else.

```cpp
/// Serialize the command into a buffer in network byte order.
///
/// @param[out] buf the buffer to write into.
///
/// @return the number of bytes written, or none if `buf` is too small.
[[nodiscard]] std::optional<std::size_t> serialize(std::span<std::byte> buf) const;

/// Stop driving the servo and clear the integrator.
void stop();
```

### Member variables

Document data members with a trailing `///<` on the same line. If the comment won't fit
in the column limit, continue it on the next line with `///<`, aligned.

```cpp
private:
  double m_kP{}; ///< The proportional gain.
  double m_kI{}; ///< The integral gain.

  int m_settlingTimeSec{-1}; ///< How long to run the loop after a new target before stopping.
                             ///< Stops integrator drift; -1 never stops.
```

A leading `///` block above the member is also fine for long descriptions. Use `///<`
only for trailing comments; a trailing `///` attaches to the *next* declaration.

### Getters and setters

First ask whether you need them. A getter/setter pair that only reads and writes a field,
with no invariant to protect, is a public field with extra steps (Core Guidelines C.131):
make it a field of a struct instead.

When accessors do earn their place, don't write the same sentence twice:

- **Getter for a documented member:** `@copydoc` copies the member's comment.
- **Several related accessors:** wrap them in a `@name` group with one description.
  The members inside need no comments of their own.

```cpp
public:
  /// @copydoc m_targetDeg
  double targetDeg() const { return m_targetDeg; }

  /// @name Gains
  /// Proportional and integral gains, unitless. Take effect on the next step().
  /// @{
  double kP() const { return m_kP; }
  void setKP(double kP) { m_kP = kP; }
  double kI() const { return m_kI; }
  void setKI(double kI) { m_kI = kI; }
  /// @}

private:
  double m_targetDeg{}; ///< The target angle, in degrees.
  double m_kP{};        ///< The proportional gain.
  double m_kI{};        ///< The integral gain.
```

### Enums

Document the enum with a leading block and each enumerator with `///<`.

```cpp
/// Operating mode of the telescope.
enum class Mode : uint8_t
{
  IDLE,  ///< Axes stopped, no setpoint.
  TRACK, ///< Following a trajectory.
  FAULT, ///< Latched fault; axes stopped until cleared.
};
```

### Source file example

```cpp
/// @file
/// PID controller implementation.

#include "core/pid_controller.hpp"

namespace core
{
namespace
{
/// Low-pass cutoff applied to the measured angle, in Hz.
constexpr double ANGLE_FILTER_HZ{100.0};
} // namespace

/// @details
/// Filters the measured angle with a first-order low-pass before differentiating, so
/// encoder noise doesn't reach the derivative term. The integrator is clamped to the
/// servo's minimum speed offset to stop wind-up while the axis is held.
double PidController::step(double dtSec)
{
  ...
}

void PidController::stop()
{
  // Reset here rather than on the next target so a stopped axis can't wind up.
  m_integral = {};
}
} // namespace core
```
