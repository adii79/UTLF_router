#!/usr/bin/env bash
# Run the UTLP host unit tests. Invoke from anywhere; paths resolve to the
# project root (the parent of this script's dir).
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

# Pick up a --user-install'd ceedling if it isn't already on PATH.
if ! command -v ceedling >/dev/null 2>&1; then
  GEMBIN="$(ruby -e 'print Gem.user_dir' 2>/dev/null)/bin"
  [ -d "$GEMBIN" ] && export PATH="$GEMBIN:$PATH"
fi

if ! command -v ceedling >/dev/null 2>&1; then
  echo "ceedling not found. Install it with:  gem install ceedling -v 0.31.1" >&2
  exit 1
fi

export CEEDLING_MAIN_PROJECT_FILE=test/project.yml
exec ceedling "${@:-test:all}"
