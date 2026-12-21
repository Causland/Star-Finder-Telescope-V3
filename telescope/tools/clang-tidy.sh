#!/usr/bin/env bash
# Run clang-tidy (config: .clang-tidy) over project sources, using each build's compile database.
#   Host build    (build/host):         components/core, components/runtime, host/
#   ESP-IDF build (build/esp32/clangd): main/, components/platform_esp32/
#     (clang-compatible copy of the ESP-IDF database, written by `idf.py build`)
# Unit tests (*_test.cpp) are skipped: they are slow to analyse (GoogleTest macros) and are not
# shipped code. Test fixtures are checked: the fakes and samples under host/test (headers,
# checked on their own) and the simulator under host/sim. Pass --tests to check unit tests too.
# Build first (see README.md); a missing build is skipped with a message.
# Files are checked in parallel, one clang-tidy per file, nproc at a time.
# Exits non-zero if clang-tidy reports any warning or error (CI gate).
# Run outside an ESP-IDF-activated shell: activation puts Espressif's clang-tidy first on
# PATH, and it cannot find the host C++ standard library headers.
set -euo pipefail
cd "$(dirname "$0")/.."

status=0
tests=0
for arg in "$@"; do
  case "${arg}" in
    --tests) tests=1 ;;
    *)
      echo "usage: $0 [--tests]" >&2
      exit 2
      ;;
  esac
done

# Lists tracked and new (not ignored) .cpp files under the given directories, without unit
# tests unless --tests, plus the test fixture headers when host/ is one of them.
sources() {
  local filter='_test\.cpp$'
  [[ ${tests} -eq 1 ]] && filter='^$'
  git ls-files --cached --others --exclude-standard -- "${@/%//*.cpp}" | grep -Ev "${filter}" || true
  if [[ " $* " == *" host "* ]]; then
    git ls-files --cached --others --exclude-standard -- 'host/test/*.hpp'
  fi
}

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
    # One clang-tidy per file, nproc at a time. Each file's output is printed as one block so
    # parallel runs do not interleave; xargs fails if any file has a finding.
    # shellcheck disable=SC2016 # $1 and $out belong to the inner shell.
    printf '%s\0' "${files[@]}" |
      xargs -0 -n 1 -P "$(nproc)" bash -c \
        'out=$(clang-tidy -p "$0" --quiet --warnings-as-errors="*" "$1" 2>&1) && exit 0
         printf "%s\n" "${out}"
         exit 1' "${db}" || status=1
  fi
}

tidy build/host components/core components/runtime host
tidy build/esp32/clangd main components/platform_esp32

exit "${status}"
