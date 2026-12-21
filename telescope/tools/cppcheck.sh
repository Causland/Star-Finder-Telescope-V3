#!/usr/bin/env bash
# Run cppcheck over project sources, using each build's compile database.
#   Host build (build/host) and ESP-IDF build (build/esp32), whichever exist.
# Results: build/analysis/cppcheck/<build>.xml, plus an HTML report per build when
# cppcheck-htmlreport is installed. Build first (see README.md).
# Exits non-zero if cppcheck reports any finding (CI gate); the findings are also printed.
set -euo pipefail
cd "$(dirname "$0")/.."

out=build/analysis/cppcheck
mkdir -p "${out}"
ran=0
status=0

for build in host esp32; do
  db="build/${build}/compile_commands.json"
  if [[ ! -f "${db}" ]]; then
    echo "cppcheck: skipping build/${build} (no ${db})" >&2
    continue
  fi
  ran=1
  mkdir -p "${out}/${build}-cache"
  failed=0
  # Check project sources only: ignore ESP-IDF, fetched dependencies, and generated files.
  # The googletest library defines the TEST macros, which cppcheck otherwise reports as syntax
  # errors; the tests they define are called by GoogleTest, so they look unused.
  # Cached results ignore changes to these options: delete ${out}/*-cache after editing them.
  cppcheck --enable=all \
           --check-level=exhaustive \
           --std=c++26 \
           --library=googletest \
           --inline-suppr \
           --suppress=missingIncludeSystem \
           --suppress=unmatchedSuppression \
           --suppress='*:*/_deps/*' \
           --suppress='unusedFunction:*host/test/*_test.cpp' \
           --suppress='unusedFunction:*host/sim/test/*_test.cpp' \
           ${IDF_PATH:+--suppress="*:${IDF_PATH}/*"} \
           ${IDF_PATH:+-i"${IDF_PATH}"} \
           -ibuild -imanaged_components \
           --project="${db}" \
           --cppcheck-build-dir="${out}/${build}-cache" \
           -j"$(nproc)" \
           --error-exitcode=1 \
           --xml 2> "${out}/${build}.xml" || failed=1
  if command -v cppcheck-htmlreport > /dev/null; then
    cppcheck-htmlreport --file="${out}/${build}.xml" \
                        --report-dir="${out}/${build}-html" \
                        --source-dir=. \
                        --title="telescope (${build})"
  fi
  if [[ ${failed} -ne 0 ]]; then
    status=1
    echo "cppcheck: findings in build/${build} (${out}/${build}.xml):" >&2
    grep -E '<error |<location ' "${out}/${build}.xml" | grep -v 'id="checkersReport"' >&2
  fi
done

if [[ ${ran} -eq 0 ]]; then
  echo "cppcheck: no compile database found; build first" >&2
  exit 1
fi

exit "${status}"
