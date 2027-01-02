#!/usr/bin/env bash
# Pin when .github/scripts/rosdep-update.sh may go on after a failed `rosdep update`:
# only when the image has lists to go on with. rosdep is a stand-in here, so this does
# not notice a change in rosdep itself or in the images.
set -euo pipefail

cd "$(dirname "$0")/.."
helper=.github/scripts/rosdep-update.sh

tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
export IMAGE_ROS_HOME="$tmp/image"
# As in a container job: HOME is not the image's, and ROS_HOME is not set.
export HOME="$tmp/job"
unset ROS_HOME

fail() {
  echo "FAIL: $1" >&2
  exit 1
}

# Exported functions replace the commands in the helper's own shell.
# rosdep answers with ROSDEP_EXIT_CODE.
export ROSDEP_EXIT_CODE=1
sleep() { :; }
rosdep() { return "$ROSDEP_EXIT_CODE"; }
export -f sleep rosdep

if "$helper"; then
  fail "the update failed and the image has no lists, but the helper succeeded"
fi

mkdir -p "$IMAGE_ROS_HOME/rosdep/sources.cache"
echo "from the image" > "$IMAGE_ROS_HOME/rosdep/sources.cache/index"
# Captured: Actions would show the warning on every run of this test.
output=$("$helper") || fail "the update failed and the image has lists, but the helper failed"
[[ "$output" == *"::warning::"* ]] || fail "the helper went on without a warning"
grep -qx "from the image" "$HOME/.ros/rosdep/sources.cache/index" ||
  fail "the image's lists are not where rosdep looks"

ROSDEP_EXIT_CODE=0
HOME="$tmp/fresh" IMAGE_ROS_HOME="$tmp/none" "$helper" || fail "the update succeeded, but the helper failed"

echo "OK"
