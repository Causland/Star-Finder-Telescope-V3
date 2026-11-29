#!/usr/bin/env bash
# Format all tracked and new (not ignored) telescope C++ sources with clang-format.
# Style: repository-root .clang-format.
#   tools/format.sh          rewrite files in place
#   tools/format.sh --check  report unformatted files and exit non-zero (for CI)
set -euo pipefail
cd "$(dirname "$0")/.."

mode=(-i)
if [[ "${1:-}" == "--check" ]]; then
  mode=(--dry-run --Werror)
fi

mapfile -t files < <(git ls-files --cached --others --exclude-standard -- '*.cpp' '*.hpp')
if [[ ${#files[@]} -eq 0 ]]; then
  exit 0
fi
clang-format "${mode[@]}" "${files[@]}"
