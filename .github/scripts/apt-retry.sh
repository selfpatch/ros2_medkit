#!/usr/bin/env bash
# Run an apt-get command (install, upgrade) against a fresh package index, and retry
# it when the Ubuntu or ROS mirror is mid-sync: a stale index then names files the
# mirror no longer has (404) or index files with the wrong size ("Mirror sync in
# progress?"). Each attempt refreshes the index first, and waits longer each time.
#
# Usage: .github/scripts/apt-retry.sh install -y <packages...>
#        .github/scripts/apt-retry.sh -- rosdep install ...   (any command that runs apt)
# Not root (a GitHub runner): call it with sudo.
set -euo pipefail

if [ "${1:-}" = "--" ]; then
  shift
  cmd=("$@")
else
  cmd=(apt-get "$@")
fi

# Retry single transient download errors inside apt itself; rosdep's own apt-get
# calls later in the job pick this up too.
echo 'Acquire::Retries "3";' > /etc/apt/apt.conf.d/80-ci-retries

attempts=4
for attempt in $(seq 1 "$attempts"); do
  if apt-get update && "${cmd[@]}"; then
    exit 0
  fi
  if [ "$attempt" = "$attempts" ]; then
    echo "${cmd[*]} failed after $attempts attempts" >&2
    exit 1
  fi
  echo "${cmd[*]} failed (attempt $attempt of $attempts), retrying in $((attempt * 30)) s" >&2
  sleep $((attempt * 30))
done
