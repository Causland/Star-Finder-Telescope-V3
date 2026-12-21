# Telescope Firmware

ESP32 firmware for the Star Finder Telescope: hardware I/O, closed-loop axis control,
trajectory interpolation, safety, and the link to the ground station. Built with
ESP-IDF v6.1.1 in C++26.

Architecture: [docs/architecture/02-telescope-firmware.md](../docs/architecture/02-telescope-firmware.md).

## Layout

```
telescope/
  CMakeLists.txt        ESP-IDF project (idf.py)
  CMakePresets.json     Puts idf.py output in build/esp32
  sdkconfig.defaults    Project ESP-IDF settings (sdkconfig is generated, not committed)
  .clangd               Editor (clangd) compile databases per directory
  main/                 ESP32 composition root (app_main)
  components/
    core/               Portable application core + hardware interfaces. No ESP-IDF headers.
    runtime/            Portable task loops and the socket shell (POSIX sockets, lwIP-compatible)
    platform_esp32/     ESP-IDF implementations of the hardware interfaces
    proto/              nanopb code generated from ../proto/*.proto, plus the nanopb runtime
  host/                 Plain-CMake host build (Linux), never seen by idf.py
    test/               Unit tests for core (GoogleTest)
    sim/                Simulated platform + telescope-sim
  bench/servo/          Standalone ESP-IDF app: one servo on the real drivers + core::Axis
  bench/control/        Standalone ESP-IDF app: core::ControlLoop on the real drivers
  bench/common/         Code the bench apps share: servo config and drivers, console, CSV output
  tools/                format.sh, clang-tidy.sh, cppcheck.sh, clang_compile_db.py,
                        link_client.py (test client), sim_checks.py (simulator end-to-end checks)
  Doxyfile              API docs
  build/                All generated output (ignored by git)
    esp32/              idf.py build, generated sdkconfig, clangd/compile_commands.json
    host/               host build (cmake -S host -B build/host)
    analysis/           cppcheck reports
    docs/               Doxygen HTML
```

Two builds share `components/core`, `components/runtime` and `components/proto`:

| Build | Command | Contents |
| --- | --- | --- |
| ESP-IDF | `idf.py build` | `main` + `core` + `proto` + `platform_esp32` → firmware image |
| Host | `cmake -S host -B build/host` | `core` + `runtime` + `proto` + unit tests + `telescope-sim` |

ESP-IDF requires `main/` (the default entry component) and scans `components/`
automatically. It has no requirement for a `test/` directory; its test conventions
target on-device Unity tests. Unit tests here run on the host, so they live in `host/`.

## Setup

### Required: Wi-Fi credentials

The telescope opens its own WPA2 Wi-Fi network for the ground station. Its name and
password come from `sdkconfig.local`, which is gitignored and must never be committed:

```bash
cp sdkconfig.local.example sdkconfig.local
# Edit sdkconfig.local: set CONFIG_TELESCOPE_WIFI_PASSWORD (8 to 63 characters)
idf.py fullclean
```

Without it, or with a password shorter than 8 characters, every ESP-IDF build (firmware
and benches) stops with a message naming `sdkconfig.local`. After creating or changing it,
run `idf.py fullclean` (and in each bench directory you build): an existing
`build/esp32/sdkconfig` keeps the old values.

### ESP-IDF (Ubuntu / WSL)

ESP-IDF v6 installs through the ESP-IDF Installation Manager (EIM):

```bash
# Install EIM (CLI) from Espressif's APT repository
echo "deb [trusted=yes] https://dl.espressif.com/dl/eim/apt/ stable main" \
  | sudo tee /etc/apt/sources.list.d/espressif.list
sudo apt update
sudo apt install eim-cli

# Install ESP-IDF v6.1.1 and its tools (default location: ~/.espressif)
eim install -i v6.1.1

# Activate in each new terminal; EIM prints the exact path when it finishes
source ~/.espressif/tools/activate_idf_v6.1.1.sh

# Serial port access for flashing (log out and back in afterwards)
sudo usermod -aG dialout "$USER"
```

On WSL, attach the ESP32's USB serial adapter to the Linux side with
[usbipd-win](https://learn.microsoft.com/en-us/windows/wsl/connect-usb).

### Host tools

```bash
sudo apt install build-essential cmake ninja-build nanopb clang-format clang-tidy cppcheck doxygen graphviz
```

`nanopb` provides the protobuf code generator both builds run on `../proto/*.proto`. CMake
downloads the nanopb runtime at the same version (0.4.9.1) and stops if the installed
generator's version differs.

## Build

### Firmware

From `telescope/`, in an activated ESP-IDF terminal:

```bash
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
```

`idf.py` picks up the `default` preset in `CMakePresets.json` (it prints a notice saying
so) and builds into `build/esp32`. `idf.py fullclean` empties only that directory. Each
build also refreshes `build/esp32/clangd/compile_commands.json` (see Editor setup).

The firmware version comes from `git describe`.

### Host unit tests

```bash
cmake -S host -B build/host -G Ninja
cmake --build build/host
ctest --test-dir build/host --output-on-failure
```

GoogleTest is downloaded by CMake on first configure.

### Simulator

The host build also produces `telescope-sim`: the firmware core and runtime on simulated
hardware, serving the command link on TCP port 8000 and telemetry over UDP like the telescope.
It keeps the saved config in a file (`telescope-sim-settings.bin` in the working directory, or
`--settings FILE`), so a restart is a reboot that keeps it.

```bash
build/host/sim/telescope-sim [--settings FILE] [--port TCP_PORT] [--telemetry-port UDP_PORT] \
                             [--truth-port UDP_PORT]
python3 tools/link_client.py --host 127.0.0.1 --motion --telemetry 5
```

Stop it with Ctrl-C. Telemetry reaches a client on the same machine, WSL included. `--port 0`
lets the OS pick a free command port; the simulator prints `listening on port N` once it
listens, `config: SOURCE` for the config it booted with, and `mode NAME` on each mode change.

**Truth channel.** The simulator also sends the simulated mount's ground truth, which the
firmware never sees, so tests can measure real pointing error rather than what the telescope
believes. It sends one UDP datagram 50 times a second to `127.0.0.1` on port 8002
(`--truth-port`; `0` turns it off), holding one line of JSON:

```json
{"t_us":1500000,
 "az":{"axis_deg":12.5,"shaft_deg":12.5,"shaft_speed_dps":0,"pulse_us":null},
 "el":{"axis_deg":45,"shaft_deg":0,"shaft_speed_dps":0,"pulse_us":null},
 "focus":{"axis_deg":0,"shaft_deg":0,"shaft_speed_dps":0,"pulse_us":null}}
```

(sent on one line). `t_us` is telescope time in µs, the clock in telemetry and responses. Per
axis: `axis_deg` is the true axis angle, `shaft_deg` the servo shaft angle since startup
(multi-turn), `shaft_speed_dps` the shaft speed in °/s, and `pulse_us` the pulse width driving
the servo, or `null` while it is unpowered. The telescope measures each axis from where it was
at boot, so its angles differ from `axis_deg` by the start pose (the tube starts at 45°
elevation). True sky pointing will be added once the simulator models the base orientation.

**End-to-end checks.** `tools/sim_checks.py` starts `telescope-sim` itself for each check, in a
fresh temporary directory with its own settings file, on free ports, and drives it through
`link_client.py`: config round trip across a restart, booting on defaults from a missing or
corrupt settings file, out-of-bounds `ConfigSet`, manual go-to measured on the truth channel,
and link drop and silence during a manual move and during a trajectory. It prints `ok:`,
`FAIL:`, or `skip:` (checks waiting on simulator features) lines and exits 1 if any check
fails. It needs the same Python packages as the test client.

```bash
python3 tools/sim_checks.py                      # all checks, against build/host/sim/telescope-sim
python3 tools/sim_checks.py --only manual-go-to  # one check
python3 tools/sim_checks.py --sim path/to/telescope-sim
```

`ctest` runs it as the `sim_checks` test when CMake finds Python 3 with `google.protobuf` and
`protoc` or `grpc_tools` at configure time; otherwise CMake prints that it is skipped.

## Configuration

`sdkconfig.defaults` holds only the settings that differ from ESP-IDF defaults, with a
comment explaining each. The full `sdkconfig` is generated from it into
`build/esp32/sdkconfig`; `idf.py fullclean` deletes it, so changes made only in
`idf.py menuconfig` are lost unless copied into `sdkconfig.defaults`.

To change a setting, edit `sdkconfig.defaults` directly, or find the option in
`idf.py menuconfig` and copy the resulting `CONFIG_...` line across. `idf.py
save-defconfig` also works, but it rewrites the file, drops the comments, and copies the
Wi-Fi credentials from `sdkconfig.local` into it. Delete every `CONFIG_TELESCOPE_WIFI_` line
before committing (the configure step and CI refuse them).

Edits to `sdkconfig.defaults` do not reach an existing build: the generated
`sdkconfig` already holds a value for every option and wins. After editing, run
`idf.py fullclean` (or delete `build/esp32/sdkconfig`) before building.

`sdkconfig.local` (see Setup) is read after `sdkconfig.defaults` and holds only the Wi-Fi
credentials.

## Test client

`tools/link_client.py` checks the command link and telemetry against a running telescope. Join the
telescope's Wi-Fi (the SSID and password set in `sdkconfig.local`), then:

```sh
python3 tools/link_client.py [--host 192.168.4.1] [--port 8000] [--motion] [--telemetry SECONDS]
```

It needs the Python `protobuf` package and either `protoc` or the Python `grpcio-tools`
package, and exits non-zero on the first failed check. `--motion` adds manual-move and
trajectory checks, for the control bench.

`--telemetry SECONDS` sets the rate to 20 Hz, prints one telemetry line per second, and
checks the stream (rate, sender, time order, mode, no new tick overruns). It listens on UDP
port 8001. Under WSL's default NAT networking, datagrams do not reach WSL, so run the client
on Windows instead: `py -m pip install grpcio-tools`, copy `telescope/tools/link_client.py`
and `proto/` to a folder with the same relative layout, and run
`py telescope\tools\link_client.py --telemetry 20` there. Windows Firewall must allow Python
on the telescope's network.

### Reading and changing the config

The config options replace the checks. The client sends `Hello`, then runs the options given
in this order: `--config-reset`, `--config-set PATH=VALUE [PATH=VALUE ...]` (one `ConfigSet`
with every pair), `--save`, `--config-get`. It prints one line per response and exits 1 on
the first rejection; an unknown path or a bad value exits before connecting. Paths name
fields of `proto/config.proto` (`az.pid.kp`, `supervisor.horizon_limit_deg`, ...); booleans
are `true` or `false`.

```sh
python3 tools/link_client.py --config-set az.pid.kp=0.012 --save
# set: accepted
# save: accepted
python3 tools/link_client.py --config-get
# az.feedback.duty_max=0.971
# ...
```

A change applies at once, in RAM; `--save` keeps it across a reboot (refused while an axis
moves). A value that applies only at boot says `set: accepted, reboot required`. A rejected
change names the field: `set: rejected REJECT_REASON_CONFIG_INVALID az.pid.kp`.

## Editor setup (clangd)

`.clangd` points clangd at the right compile database for each directory:

| Files | Database | Produced by |
| --- | --- | --- |
| `main/`, `components/platform_esp32/` | `build/esp32/clangd/` | `idf.py build` |
| `components/core/`, `host/` | `build/host/` | host build (`cmake -S host -B build/host`) |

The ESP-IDF build's own `build/esp32/compile_commands.json` targets the Xtensa GCC
toolchain and does not parse under clang; `tools/clang_compile_db.py` writes the
converted copy as part of every build. Editing `core` against the host database keeps
ESP-IDF headers out of reach there too.

## Code quality

| Tool | Config | Run |
| --- | --- | --- |
| clang-format | [`../.clang-format`](../.clang-format) (repository-wide) | `tools/format.sh` (fix) / `tools/format.sh --check` |
| clang-tidy | [`.clang-tidy`](.clang-tidy) | `tools/clang-tidy.sh` |
| cppcheck | [`tools/cppcheck.sh`](tools/cppcheck.sh) | `tools/cppcheck.sh` → `build/analysis/cppcheck/` |
| Doxygen | [`Doxyfile`](Doxyfile) | `doxygen` → `build/docs/html/index.html` |

clang-tidy and cppcheck read the compile database of each build that exists: the host
build (`build/host`) covers `core` and `host/`; the ESP-IDF build (`build/esp32`) covers
`main/` and `platform_esp32/`. Build first. clang-tidy uses the converted ESP-IDF
database in `build/esp32/clangd/`. Run `tools/clang-tidy.sh` in a shell without ESP-IDF
activated: activation puts Espressif's `clang-tidy` and `clang-format` first on `PATH`.

CI ([`../.github/workflows/telescope.yml`](../.github/workflows/telescope.yml)) runs the
format check, unit tests, firmware build, clang-tidy, and cppcheck on every push to `main`
and every pull request. The format check, clang-tidy, and cppcheck fail on any finding.
CI only reports unformatted code; run `tools/format.sh` before committing.

## Conventions

- C++26 with GNU extensions (`gnu++26`) on both builds: ESP-IDF v6.1's default, matched
  by `host/CMakeLists.txt`.
- C++ Core Guidelines (enforced in part by clang-tidy).
- Headers use `.hpp`, sources use `.cpp`. Project headers are included with quotes,
  rooted at the component's `include/` directory (e.g. `"core/core.hpp"`).
- Naming, file layout, and Doxygen comments: see the
  [C++ style guide](../docs/cpp-style-guide.md).
