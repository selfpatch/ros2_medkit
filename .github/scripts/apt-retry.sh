#!/usr/bin/env bash
# Run an apt-get command (install, upgrade) against a fresh package index, and retry
# it when the Ubuntu or ROS mirror is mid-sync: a stale index then names files the
# mirror no longer has (404) or index files with the wrong size ("Mirror sync in
# progress?"). Each attempt refreshes the index once and waits longer each time.
#
# Usage: .github/scripts/apt-retry.sh install -y <packages...>
#        .github/scripts/apt-retry.sh -- <command...>   (anything that runs apt, e.g. a
#        function that upgrades, installs and runs rosdep install from one index)
# Not root (a GitHub runner): call it with sudo.
#
# A package or rosdep key that does not exist fails on the first attempt: retrying
# cannot fix it.
set -euo pipefail

if [ "${1:-}" = "--" ]; then
  shift
  cmd=("$@")
else
  cmd=(apt-get "$@")
fi

# Retry single transient download errors inside apt itself.
echo 'Acquire::Retries "3";' > /etc/apt/apt.conf.d/80-ci-retries

log=$(mktemp)
trap 'rm -f "$log"' EXIT
attempts=4
for attempt in $(seq 1 "$attempts"); do
  rc=0
  { apt-get update && "${cmd[@]}"; } 2>&1 | tee "$log" || rc=$?
  if [ "$rc" = 0 ]; then
    exit 0
  fi
  if grep -qE "Unable to locate package|has no installation candidate|Cannot locate rosdep definition|could not have their rosdep keys resolved" "$log"; then
    echo "${cmd[*]} failed on a package or rosdep key that does not exist, not retrying" >&2
    exit "$rc"
  fi
  if [ "$attempt" = "$attempts" ]; then
    echo "${cmd[*]} failed after $attempts attempts" >&2
    exit "$rc"
  fi
  echo "${cmd[*]} failed (attempt $attempt of $attempts), retrying in $((attempt * 30)) s" >&2
  sleep $((attempt * 30))
done
