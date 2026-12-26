#!/usr/bin/env bash
# Run every check of the mount models. CAD_JOBS sets how many run at once.
set -euo pipefail
cd "$(dirname "$0")"
exec .venv/bin/pytest -n "${CAD_JOBS:-3}" --dist loadgroup -q "$@"
