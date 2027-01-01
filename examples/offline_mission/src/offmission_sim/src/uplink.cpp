// Copyright 2026 ahmedsleem109
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// The network of the robot, which reaches only as far as the depot.
//
//   uplink DOCK_X DOCK_Y
//
// Away from the dock it drops every packet on the network that the robot has with the outside. Dropped
// and not refused, so a client runs into a timeout, like in the field. The interface stays up: the
// processes of ROS recognise each other by the addresses of the computer. Everything on the robot,
// the cable of the camera and the network of the simulator go on.
//
// It ends with an error when it cannot do that, and robot.sh then stops the robot.
//
// It runs in the container of the robot, because the filter belongs to the network of this container.
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/odometry.pb.h>

#include <cmath>
#include <cstdlib>
#include <functional>
#include <gz/transport/Node.hh>
#include <iostream>
#include <stdexcept>
#include <string>

// Metres from the dock. The robot passes the dock at 1.8 m on its way from one row to the next, and the
// network must not come back there.
constexpr double kLost = 1.2;
constexpr double kBack = 0.4;

bool run(const std::string & command) {
  return std::system(command.c_str()) == 0;
}

// Everything to and from the outside goes through the chain "radio", which is still empty. The outside is
// where the default route goes, the network of the simulator has none.
bool prepare() {
  return run(R"(
    outside=$(ip -o route show default | sed -n 's/.* dev \([^ ]*\).*/\1/p' | head -n 1)
    if [ -z "$outside" ]; then
      echo "uplink: the robot has no network with a default route" >&2
      exit 1
    fi
    nft -f - << END
table inet uplink
delete table inet uplink
table inet uplink {
  chain radio { }
  chain in { type filter hook input priority 0; iifname "$outside" jump radio; }
  chain out { type filter hook output priority 0; oifname "$outside" jump radio; }
}
END)");
}

int main(int argc, char ** argv) {
  double dock_x = 0.0;
  double dock_y = 0.0;
  try {
    if (argc != 3) {
      throw std::invalid_argument("wrong number of arguments");
    }
    dock_x = std::stod(argv[1]);
    dock_y = std::stod(argv[2]);
  } catch (const std::exception &) {
    std::cerr << "usage: uplink DOCK_X DOCK_Y" << std::endl;
    return 2;
  }
  if (!prepare()) {
    std::cerr << "uplink: cannot filter the network. It needs NET_ADMIN and nftables in the kernel" << std::endl;
    return 1;
  }
  gz::transport::Node node;
  auto publisher = node.Advertise<gz::msgs::Boolean>("/robot/network");
  bool up = true;
  std::function<void(const gz::msgs::Odometry &)> on_truth = [&](const gz::msgs::Odometry & truth) {
    const double distance = std::hypot(truth.pose().position().x() - dock_x, truth.pose().position().y() - dock_y);
    const bool wanted = up ? distance < kLost : distance < kBack;
    if (wanted != up) {
      if (!run(wanted ? "nft flush chain inet uplink radio" : "nft add rule inet uplink radio drop")) {
        std::cerr << "uplink: cannot change the filter" << std::endl;
        std::_Exit(1);  // this is a thread of Gazebo, which would not stop in order
      }
      up = wanted;
      std::cout << "uplink: network " << (up ? "back" : "lost") << ", " << distance << " m from the dock" << std::endl;
    }
    gz::msgs::Boolean state;
    state.set_data(up);
    publisher.Publish(state);
  };
  if (!node.Subscribe("/robot/truth", on_truth)) {
    return 1;
  }
  gz::transport::waitForShutdown();
  return 0;
}
