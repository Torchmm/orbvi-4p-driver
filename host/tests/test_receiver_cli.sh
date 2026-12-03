#!/usr/bin/env bash
set -euo pipefail

receiver=$1
help=$("$receiver" --help)
grep -q -- '--discard-images' <<<"$help"
grep -q 'consumer discards are counted separately' <<<"$help"
grep -q 'orbvi_receiver_summary' <<<"$help"

discard_help=$("$receiver" --discard-images --help)
grep -q -- '--discard-images' <<<"$discard_help"

if "$receiver" --discard-images=true >/dev/null 2>&1; then
  echo 'receiver accepted an invalid valued discard flag' >&2
  exit 1
fi
