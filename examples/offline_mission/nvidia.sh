#!/bin/bash
# Copyright 2026 ahmedsleem109
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# Lets the simulator and its window draw with an NVIDIA card, without the NVIDIA container
# runtime. Writes compose.nvidia.yaml with the devices and the libraries of the installed
# driver, so run it again after a driver update. The field is then drawn with high detail:
#
#   ./nvidia.sh
#   COMPOSE_FILE=compose.yaml:compose.nvidia.yaml docker compose up --build
set -e
cd "$(dirname "$0")"
libraries=/usr/lib/x86_64-linux-gnu
vendor=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
egl=$(readlink -f "$libraries/libEGL_nvidia.so.0")
if [ ! -e "$egl" ] || [ ! -e "$vendor" ]; then
  echo "no NVIDIA driver found in $libraries" >&2
  exit 1
fi
version=${egl##*.so.}

mount() {
  # Without create_host_path Docker stops when the file is gone after a driver update. Otherwise it
  # would make a folder with this name in the system of the host.
  echo "      - {type: bind, source: $1, target: $2, read_only: true, bind: {create_host_path: false}}"
}

mounts() {
  for name in libEGL_nvidia.so.0 libGLX_nvidia.so.0 libGLESv2_nvidia.so.2 \
    libnvidia-allocator.so.1 libnvidia-{eglcore,glcore,glsi,tls,gpucomp,glvkspirv}.so."$version"; do
    if [ -e "$libraries/$name" ]; then
      mount "$(readlink -f "$libraries/$name")" "$libraries/$name"
    fi
  done
  mount "$vendor" "$vendor"
}

devices() {
  for device in /dev/nvidia0 /dev/nvidiactl /dev/nvidia-modeset /dev/dri; do
    if [ -e "$device" ]; then
      echo "      - $device"
    fi
  done
}

{
  echo "# Written by nvidia.sh for driver $version."
  echo "services:"
  for service in sim window; do
    echo "  $service:"
    echo "    devices:"
    devices
    echo "    volumes:"
    mounts
    echo "    environment:"
    echo "      __EGL_VENDOR_LIBRARY_FILENAMES: $vendor"
    if [ "$service" = sim ]; then
      echo "      DETAIL: \${DETAIL:-high}"
    fi
  done
} > compose.nvidia.yaml
echo "wrote compose.nvidia.yaml for driver $version"
