#!/usr/bin/env bash
# Run cppcheck over project sources, using each build's compile database.
#   Host build (build/host) and ESP-IDF build (build/esp32), whichever exist.
# Results: build/analysis/cppcheck/<build>.xml, plus an HTML report per build when
# cppcheck-htmlreport is installed. Build first (see README.md).
set -euo pipefail
cd "$(dirname "$0")/.."

out=build/analysis/cppcheck
mkdir -p "${out}"
ran=0

for build in host esp32; do
  db="build/${build}/compile_commands.json"
  if [[ ! -f "${db}" ]]; then
    echo "cppcheck: skipping build/${build} (no ${db})" >&2
    continue
  fi
  ran=1
  mkdir -p "${out}/${build}-cache"
  # Check project sources only: ignore ESP-IDF, fetched dependencies, and generated files.
  cppcheck --enable=all \
           --std=c++26 \
           --inline-suppr \
           --suppress=missingIncludeSystem \
           --suppress=unmatchedSuppression \
           --suppress='*:*/_deps/*' \
           ${IDF_PATH:+--suppress="*:${IDF_PATH}/*"} \
           ${IDF_PATH:+-i"${IDF_PATH}"} \
           -ibuild -imanaged_components \
           --project="${db}" \
           --cppcheck-build-dir="${out}/${build}-cache" \
           -j"$(nproc)" \
           --xml 2> "${out}/${build}.xml"
  if command -v cppcheck-htmlreport > /dev/null; then
    cppcheck-htmlreport --file="${out}/${build}.xml" \
                        --report-dir="${out}/${build}-html" \
                        --source-dir=. \
                        --title="telescope (${build})"
  fi
done

if [[ ${ran} -eq 0 ]]; then
  echo "cppcheck: no compile database found; build first" >&2
  exit 1
fi
