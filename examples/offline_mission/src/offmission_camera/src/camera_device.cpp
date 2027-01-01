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

// The inspection camera as a device on its own network cable.
//
// It gets the pictures from Gazebo and sends them to the robot over a direct virtual cable
// (veth). The end of the camera is in a network namespace of its own, so the robot can only
// reach the camera through the cable. A Docker network would not do: a container does not
// notice when the cable of its bridge is unplugged.
//
// The cable loses packets on request, in percent:
//   gz topic -t /robot/camera_loss -m gz.msgs.Double -p 'data: 5'
// Its plug can lose contact. The robot sees an interface without a link, as with a real cable:
//   gz service -s /robot/camera_cable --reqtype gz.msgs.Boolean --reptype gz.msgs.Boolean
//     --timeout 1000 --req 'data: false'
#include <fcntl.h>
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/double.pb.h>
#include <gz/msgs/image.pb.h>
#include <poll.h>
#include <sched.h>
#include <sys/socket.h>
#include <sys/uio.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <functional>
#include <gz/transport/Node.hh>
#include <iostream>
#include <mutex>
#include <optional>
#include <random>
#include <string>
#include <thread>
#include <utility>

#include "camera_link.hpp"

using Clock = std::chrono::steady_clock;
using camera_link::Header;
using std::chrono::milliseconds;

struct Image {
  Header header;
  std::string data;
};

bool run(const std::string & command) {
  return std::system(command.c_str()) == 0;
}

struct Link {
  int socket = -1;
  int network = -1;  // the network namespace of the camera
};

// Lay the cable. The socket is -1 when that fails. A network namespace belongs to a
// thread, and a socket stays in the namespace where it was opened. So a short thread is enough.
Link connect_camera() {
  const std::string robot = camera_link::kRobotInterface;
  const std::string camera = camera_link::kCameraInterface;
  const std::string mtu = " mtu " + std::to_string(camera_link::kMtu);
  Link result;
  std::thread([&] {
    if (unshare(CLONE_NEWNET) != 0) {
      std::perror("camera: no network namespace, are NET_ADMIN and SYS_ADMIN missing?");
      return;
    }
    const bool linked = run("ip link add " + camera + mtu + " type veth peer name " + robot + mtu + " netns " +
                            std::to_string(getpid())) &&
                        run("ip addr add " + std::string(camera_link::kCameraIp) + "/24 dev " + camera) &&
                        run("ip link set " + camera + " up");
    if (!linked) {
      return;
    }
    const int s = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    const sockaddr_in own = camera_link::address(camera_link::kCameraIp, camera_link::kControlPort);
    if (bind(s, reinterpret_cast<const sockaddr *>(&own), sizeof own) != 0) {
      std::perror("camera: bind");
      close(s);
      return;
    }
    result.socket = s;
    result.network = open("/proc/thread-self/ns/net", O_RDONLY | O_CLOEXEC);
  }).join();
  if (result.socket >= 0 && !(run("ip addr add " + std::string(camera_link::kRobotIp) + "/24 dev " + robot) &&
                              run("ip link set " + robot + " up"))) {
    return {};
  }
  return result;
}

// Unplug the cable at the camera, or plug it in again. Again in a short thread, see above.
bool plug(int network, bool contact) {
  bool done = false;
  std::thread([&] {
    done = setns(network, CLONE_NEWNET) == 0 &&
           run("ip link set " + std::string(camera_link::kCameraInterface) + (contact ? " up" : " down"));
  }).join();
  return done;
}

class Camera {
 public:
  explicit Camera(int socket)
    : socket_(socket), robot_(camera_link::address(camera_link::kRobotIp, camera_link::kStreamPort)) {
  }

  void set_loss(double percent) {
    loss_ = percent / 100.0;
  }

  // Called by Gazebo. An image that was not sent yet is replaced by the new one.
  void take(const gz::msgs::Image & message) {
    Image image;
    image.header.width = static_cast<uint16_t>(message.width());
    image.header.height = static_cast<uint16_t>(message.height());
    image.header.bytes = static_cast<uint32_t>(message.data().size());
    image.header.packets = camera_link::packet_count(message.data().size());
    image.header.stamp = message.header().stamp().sec() * 1000000000LL + message.header().stamp().nsec();
    image.data = message.data();
    std::lock_guard<std::mutex> lock(mutex_);
    next_ = std::move(image);
  }

  [[noreturn]] void work() {
    while (true) {
      pollfd wait{socket_, POLLIN, 0};
      poll(&wait, 1, 5);
      answer();
      std::optional<Image> image;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        image.swap(next_);
      }
      if (image && Clock::now() - heartbeat_ < milliseconds(1500)) {
        send(std::move(*image));
      }
    }
  }

 private:
  void send(Image && image) {
    image.header.block = ++blocks_;
    sent_.push_back(std::move(image));
    if (sent_.size() > 8) {
      sent_.pop_front();
    }
    // The newest image is the last one, answer() does not change the list.
    const Image & newest = sent_.back();
    for (uint32_t i = 0; i < newest.header.packets; ++i) {
      send_packet(newest, i, false);
      if (i % 16 == 15) {
        std::this_thread::sleep_for(milliseconds(1));
        answer();
      }
    }
  }

  void send_packet(const Image & image, uint32_t number, bool again) {
    if (std::uniform_real_distribution<>()(random_) < loss_) {
      return;
    }
    Header header = image.header;
    header.packet = number;
    header.again = again;
    const size_t start = number * camera_link::kPayload;
    iovec parts[2] = {
        {&header, sizeof header},
        {const_cast<char *>(image.data.data()) + start, std::min(camera_link::kPayload, image.data.size() - start)}};
    msghdr message{};
    message.msg_name = &robot_;
    message.msg_namelen = sizeof robot_;
    message.msg_iov = parts;
    message.msg_iovlen = 2;
    // Errors are normal here: the cable can be unplugged.
    sendmsg(socket_, &message, 0);
  }

  // Heartbeats and requests for lost packets.
  void answer() {
    camera_link::Resend request;
    while (recv(socket_, &request, sizeof request, MSG_DONTWAIT) >= static_cast<ssize_t>(sizeof(Header))) {
      if (request.header.magic != camera_link::kMagic) {
        continue;
      }
      if (request.header.type == camera_link::kHeartbeat) {
        heartbeat_ = Clock::now();
      } else if (request.header.type == camera_link::kResend) {
        for (const Image & image : sent_) {
          if (image.header.block == request.header.block) {
            for (uint32_t i = request.first; i <= request.last && i < image.header.packets; ++i) {
              send_packet(image, i, true);
            }
          }
        }
      }
    }
  }

  int socket_;
  sockaddr_in robot_;
  std::atomic<double> loss_{0.0};
  std::mutex mutex_;
  std::optional<Image> next_;
  std::deque<Image> sent_;
  uint32_t blocks_ = 0;
  Clock::time_point heartbeat_{};
  std::mt19937 random_{17};
};

int main() {
  const Link link = connect_camera();
  if (link.socket < 0 || link.network < 0) {
    std::cerr << "camera: cannot lay the cable" << std::endl;
    return 1;
  }
  Camera camera(link.socket);
  gz::transport::Node node;
  std::function<void(const gz::msgs::Image &)> on_image = [&](const gz::msgs::Image & message) {
    camera.take(message);
  };
  std::function<void(const gz::msgs::Double &)> on_loss = [&](const gz::msgs::Double & message) {
    camera.set_loss(message.data());
  };
  std::function<bool(const gz::msgs::Boolean &, gz::msgs::Boolean &)> on_cable = [&](const gz::msgs::Boolean & contact,
                                                                                     gz::msgs::Boolean & done) {
    done.set_data(plug(link.network, contact.data()));
    return true;
  };
  if (!node.Subscribe("/robot/inspection_camera_raw", on_image) || !node.Subscribe("/robot/camera_loss", on_loss) ||
      !node.Advertise("/robot/camera_cable", on_cable)) {
    return 1;
  }
  camera.work();
}
