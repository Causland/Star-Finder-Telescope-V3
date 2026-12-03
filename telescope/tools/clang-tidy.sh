#!/usr/bin/env bash
# Run clang-tidy (config: .clang-tidy) over project sources, using each build's compile database.
#   Host build    (build/host):         components/core, components/runtime, host/
#   ESP-IDF build (build/esp32/clangd): main/, components/platform_esp32/
#     (clang-compatible copy of the ESP-IDF database, written by `idf.py build`)
# Build first (see README.md); a missing build is skipped with a message.
# Exits non-zero if clang-tidy reports any warning or error (CI gate).
# Run outside an ESP-IDF-activated shell: activation puts Espressif's clang-tidy first on
# PATH, and it cannot find the host C++ standard library headers.
set -euo pipefail
cd "$(dirname "$0")/.."

status=0

# Lists tracked and new (not ignored) .cpp files under the given directories.
sources() { git ls-files --cached --others --exclude-standard -- "${@/%//*.cpp}"; }

# Runs clang-tidy with compile database directory $1 over sources under the remaining directories.
tidy() {
  local db="$1"
  shift
  if [[ ! -f "${db}/compile_commands.json" ]]; then
    echo "clang-tidy: skipping $* (no ${db}/compile_commands.json)" >&2
    return
  fi
  mapfile -t files < <(sources "$@")
  if [[ ${#files[@]} -gt 0 ]]; then
    clang-tidy -p "${db}" --quiet --warnings-as-errors='*' "${files[@]}" || status=1
  fi
}

tidy build/host components/core components/runtime host
tidy build/esp32/clangd main components/platform_esp32

exit "${status}"
