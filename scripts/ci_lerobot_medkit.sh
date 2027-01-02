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

# CI for src/lerobot-medkit and examples/lerobot-so101 (pip packages and a
# COLCON_IGNOREd example: the colcon jobs do not see them).
#
#   ci_lerobot_medkit.sh plain   in a plain Python 3.12 image: build the sdist and wheel,
#                                check them, and test the installed wheel without ROS
#   ci_lerobot_medkit.sh rollout <wheel>
#                                in a plain Python 3.12 image: install the wheel with only
#                                the [lerobot] extra and start lerobot-medkit-rollout
#   ci_lerobot_medkit.sh ros     in ros:jazzy-ros-base: lint, and every test with rclpy
#   ci_lerobot_medkit.sh e2e     on the host: build the example image, run its tests in it
#
# Every test must run: a skipped test fails the job.
set -euo pipefail
cd "$(dirname "$0")/.."

no_skips() {
  local log=$1
  if grep -E '^SKIPPED' "$log"; then
    echo "error: tests were skipped; every test must run here" >&2
    exit 1
  fi
}

FLAKE8=(flake8 flake8-import-order flake8-quotes flake8-docstrings flake8-builtins flake8-comprehensions)

case "${1:-}" in
  plain)
    # What PyPI would get: the sdist and the wheel built from it, checked, and the
    # wheel installed in a fresh venv. The tests run from a copy outside the
    # source tree, so they import the installed package, not src/lerobot-medkit.
    pip install --no-cache-dir build twine
    rm -rf /tmp/lm_dist
    python -m build --outdir /tmp/lm_dist src/lerobot-medkit
    twine check --strict /tmp/lm_dist/*
    python -m venv --clear /tmp/lm_plain_venv
    /tmp/lm_plain_venv/bin/pip install --no-cache-dir /tmp/lm_dist/*.whl pytest
    # The ROS-free tests: the package must import and work without rclpy.
    /tmp/lm_plain_venv/bin/python -c \
      'import importlib.util as u, sys; sys.exit(u.find_spec("rclpy") is not None)'
    # The wheel carries the default configuration.
    /tmp/lm_plain_venv/bin/lerobot-medkit-config | grep -q '^lerobot_medkit:'
    rm -rf /tmp/lm_tests && cp -r src/lerobot-medkit/tests /tmp/lm_tests
    cd /tmp/lm_tests
    # Every test file but the rclpy ones: a new ROS-free file runs here without a list to edit.
    /tmp/lm_plain_venv/bin/python -m pytest -p no:cacheprovider -rs . --ignore-glob='test_rclpy_*' \
      | tee /tmp/lm_plain.log
    no_skips /tmp/lm_plain.log
    ;;
  rollout)
    wheel=${2:?usage: $0 rollout <wheel>}
    # The [lerobot] extra alone must be enough to start the rollout command, which
    # imports lerobot-rollout. The CPU index keeps the CUDA wheels of torch out.
    python -m venv --clear /tmp/lm_rollout_venv
    /tmp/lm_rollout_venv/bin/pip install --no-cache-dir \
      --extra-index-url https://download.pytorch.org/whl/cpu "${wheel}[lerobot]"
    /tmp/lm_rollout_venv/bin/lerobot-medkit-config > /tmp/lm_medkit.yaml
    /tmp/lm_rollout_venv/bin/lerobot-medkit-rollout --medkit.config=/tmp/lm_medkit.yaml --help > /dev/null
    ;;
  ros)
    # The ROS setup scripts read unset variables.
    set +u
    # shellcheck source=/dev/null
    source /opt/ros/jazzy/setup.bash
    set -u
    apt-get update
    apt-get install -y --no-install-recommends python3-pip python3-venv \
      python3-colcon-common-extensions
    # The fault reports need ros2_medkit_msgs, from this checkout.
    colcon build --base-paths src --packages-up-to ros2_medkit_msgs \
      --build-base /tmp/lm_build --install-base /tmp/lm_install --event-handlers console_direct-
    set +u
    # shellcheck source=/dev/null
    source /tmp/lm_install/setup.bash
    set -u
    python3 -m venv --clear --system-site-packages /tmp/lm_venv
    # shellcheck source=/dev/null
    source /tmp/lm_venv/bin/activate
    pip install --no-cache-dir -e 'src/lerobot-medkit[test]' "${FLAKE8[@]}"
    python -m flake8 --config src/ros2_medkit_cmake/cmake/.flake8 src/lerobot-medkit examples/lerobot-so101
    cd src/lerobot-medkit
    python -m pytest -p no:cacheprovider -rs tests | tee /tmp/lm_ros.log
    no_skips /tmp/lm_ros.log
    ;;
  e2e)
    image=lerobot-so101:ci
    docker build -f examples/lerobot-so101/Dockerfile -t "$image" .
    docker run --rm -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
      -v "$PWD/examples/lerobot-so101:/example:ro" "$image" bash -c '
        set -eo pipefail
        source /opt/example_ws/install/setup.bash  # reads unset variables: no -u before it
        set -u
        pip install --no-cache-dir -q pytest
        cp -r /example /tmp/example && cd /tmp/example
        python -m pytest -p no:cacheprovider -rs lerobot_robot_so101_ros/tests tests/e2e \
          | tee /tmp/e2e.log
        if grep -E "^SKIPPED" /tmp/e2e.log; then
          echo "error: tests were skipped; every test must run here" >&2
          exit 1
        fi'
    ;;
  *)
    echo "usage: $0 plain|rollout <wheel>|ros|e2e" >&2
    exit 2
    ;;
esac
