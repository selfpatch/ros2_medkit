#!/usr/bin/env bash
# Run `rosdep update` in a ros:* container, and go on with the lists the image carries
# when raw.githubusercontent.com does not serve them.
#
# Actions sets HOME=/github/home in a container job, so rosdep does not see the lists
# the image has in /root/.ros. They are copied to where it looks. rosdep keeps the old
# list of a source it cannot download, so a failed update leaves lists that are at most
# as old as the image. A key newer than the image then fails `rosdep install`.
set -euo pipefail

image_lists="${IMAGE_ROS_HOME:-/root/.ros}/rosdep"
lists="${ROS_HOME:-$HOME/.ros}/rosdep"

have_image_lists=false
if [ -f "$image_lists/sources.cache/index" ]; then
  have_image_lists=true
  if [ ! "$image_lists" -ef "$lists" ]; then
    mkdir -p "$lists"
    cp -r "$image_lists/." "$lists/"
  fi
fi

for attempt in 1 2 3; do
  if rosdep update; then
    exit 0
  fi
  echo "rosdep update attempt $attempt of 3 failed" >&2
  if [ "$attempt" != 3 ]; then
    sleep 5
  fi
done

if [ "$have_image_lists" = true ]; then
  echo "::warning::rosdep update failed after 3 attempts, continuing with the image's lists, which may be out of date"
  exit 0
fi
exit 1
