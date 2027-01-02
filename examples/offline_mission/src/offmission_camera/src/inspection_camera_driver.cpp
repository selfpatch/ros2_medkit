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

// ROS 2 driver of the inspection camera. It collects the packets of an image in one of a few
// buffers, asks for lost packets again and publishes the complete image.
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstring>
#include <fstream>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "camera_link.hpp"
#include "offmission_interfaces/msg/camera_status.hpp"
#include "sensor_msgs/msg/image.hpp"

using Clock = std::chrono::steady_clock;
using camera_link::Header;
using std::chrono::milliseconds;

class InspectionCamera : public rclcpp::Node {
 public:
  InspectionCamera() : Node("inspection_camera") {
    frame_id_ = declare_parameter("frame_id", "inspection_camera_optical");
    image_pub_ = create_publisher<sensor_msgs::msg::Image>("~/image", rclcpp::SensorDataQoS());
    status_pub_ = create_publisher<offmission_interfaces::msg::CameraStatus>("~/status", 10);
    timer_ = create_wall_timer(milliseconds(500), [this] {
      publish_status();
    });
    thread_ = std::thread([this] {
      receive();
    });
  }

  ~InspectionCamera() override {
    stop_ = true;
    thread_.join();
  }

 private:
  struct Buffer {
    bool in_use = false;
    Header header;
    std::vector<uint8_t> data;
    std::vector<bool> have;
    uint32_t received = 0;
    uint32_t end = 0;  // the packets before this one were sent already
    int requests = 0;
    Clock::time_point requested{};
  };

  static bool cable_has_link() {
    // The file cannot be read while the interface is switched off.
    std::ifstream file(std::string("/sys/class/net/") + camera_link::kRobotInterface + "/carrier");
    int carrier = 0;
    file >> carrier;
    return carrier == 1;
  }

  int open_socket() {
    const int s = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    // Room for a few images. The forced size needs NET_ADMIN, the other one has a system limit.
    const int size = 16 << 20;
    if (setsockopt(s, SOL_SOCKET, SO_RCVBUFFORCE, &size, sizeof size) != 0) {
      setsockopt(s, SOL_SOCKET, SO_RCVBUF, &size, sizeof size);
    }
    const sockaddr_in own = camera_link::address(camera_link::kRobotIp, camera_link::kStreamPort);
    if (bind(s, reinterpret_cast<const sockaddr *>(&own), sizeof own) != 0) {
      close(s);
      return -1;
    }
    return s;
  }

  template <class Message>
  void tell_camera(const Message & message) {
    sendto(socket_, &message, sizeof message, 0, reinterpret_cast<const sockaddr *>(&camera_), sizeof camera_);
  }

  void receive() {
    while (!stop_ && (socket_ = open_socket()) < 0) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "no cable to the camera");
      std::this_thread::sleep_for(milliseconds(200));
    }
    std::vector<uint8_t> packet(camera_link::kMtu);
    Clock::time_point heartbeat{};
    while (!stop_) {
      watch_cable();
      if (connected_ && Clock::now() - heartbeat > milliseconds(300)) {
        heartbeat = Clock::now();
        Header header;
        header.type = camera_link::kHeartbeat;
        tell_camera(header);
      }
      pollfd wait{socket_, POLLIN, 0};
      poll(&wait, 1, 5);
      for (int i = 0; i < 64; ++i) {
        const ssize_t size = recv(socket_, packet.data(), packet.size(), MSG_DONTWAIT);
        if (size < static_cast<ssize_t>(sizeof(Header))) {
          break;
        }
        on_packet(packet.data(), size);
      }
      if (connected_) {
        request_lost_packets();
      }
    }
    if (socket_ >= 0) {
      close(socket_);
    }
  }

  void watch_cable() {
    const bool link = cable_has_link();
    if (link == connected_) {
      return;
    }
    connected_ = link;
    if (link) {
      RCLCPP_INFO(get_logger(), "camera connected");
      return;
    }
    RCLCPP_ERROR(get_logger(), "camera disconnected, the cable has no link");
    for (Buffer & buffer : buffers_) {
      if (buffer.in_use) {
        drop(buffer);
      }
    }
  }

  void on_packet(const uint8_t * bytes, size_t size) {
    Header header;
    std::memcpy(&header, bytes, sizeof header);
    if (header.magic != camera_link::kMagic || header.type != camera_link::kData ||
        header.packets != camera_link::packet_count(header.bytes) || header.packet >= header.packets) {
      return;
    }
    const size_t start = header.packet * camera_link::kPayload;
    if (size - sizeof header != std::min(camera_link::kPayload, header.bytes - start)) {
      return;
    }
    Buffer * buffer = find_buffer(header);
    if (!buffer || buffer->have[header.packet]) {
      return;
    }
    std::memcpy(buffer->data.data() + start, bytes + sizeof header, size - sizeof header);
    buffer->have[header.packet] = true;
    ++buffer->received;
    if (header.again) {
      ++resent_;
    } else {
      buffer->end = header.packet + 1;
    }
    if (buffer->received == header.packets) {
      deliver(*buffer);
    }
  }

  // Return the buffer of this image, or a free one when the image is new.
  Buffer * find_buffer(const Header & header) {
    for (Buffer & buffer : buffers_) {
      if (buffer.in_use && buffer.header.block == header.block) {
        return &buffer;
      }
    }
    if (header.block <= newest_) {
      return nullptr;  // a late packet of an image that is delivered or dropped
    }
    if (newest_ > 0) {
      dropped_ += header.block - newest_ - 1;  // images of which no packet arrived
    }
    newest_ = header.block;
    for (Buffer & buffer : buffers_) {
      if (!buffer.in_use) {
        buffer.in_use = true;
        buffer.header = header;
        buffer.data.resize(header.bytes);
        buffer.have.assign(header.packets, false);
        buffer.received = buffer.end = 0;
        buffer.requests = 0;
        buffer.requested = {};
        return &buffer;
      }
    }
    ++dropped_;
    return nullptr;
  }

  // The cable keeps the order of the packets, so a gap means that packets were lost.
  void request_lost_packets() {
    for (Buffer & buffer : buffers_) {
      if (!buffer.in_use || Clock::now() - buffer.requested < milliseconds(25)) {
        continue;
      }
      const uint32_t end = buffer.header.block < newest_ ? buffer.header.packets : buffer.end;
      bool gap = false;
      for (uint32_t i = 0; i < end; ++i) {
        if (buffer.have[i]) {
          continue;
        }
        camera_link::Resend request;
        request.header.type = camera_link::kResend;
        request.header.block = buffer.header.block;
        request.first = i;
        while (i + 1 < end && !buffer.have[i + 1]) {
          ++i;
        }
        request.last = i;
        tell_camera(request);
        gap = true;
      }
      if (!gap) {
        continue;
      }
      buffer.requested = Clock::now();
      if (++buffer.requests > 40) {
        RCLCPP_WARN(get_logger(), "image %u stays incomplete, dropped", buffer.header.block);
        drop(buffer);
      }
    }
  }

  void deliver(Buffer & buffer) {
    auto image = std::make_unique<sensor_msgs::msg::Image>();
    image->header.stamp = rclcpp::Time(buffer.header.stamp);
    image->header.frame_id = frame_id_;
    image->width = buffer.header.width;
    image->height = buffer.header.height;
    image->encoding = "rgb8";
    image->step = buffer.header.width * 3u;
    image->data.swap(buffer.data);
    image_pub_->publish(std::move(image));
    ++delivered_;
    buffer.in_use = false;
  }

  void drop(Buffer & buffer) {
    ++dropped_;
    buffer.in_use = false;
  }

  void publish_status() {
    offmission_interfaces::msg::CameraStatus status;
    status.header.stamp = now();
    status.header.frame_id = frame_id_;
    status.connected = connected_;
    status.images_delivered = delivered_;
    status.images_dropped = dropped_;
    status.packets_resent = resent_;
    status_pub_->publish(status);
  }

  const sockaddr_in camera_ = camera_link::address(camera_link::kCameraIp, camera_link::kControlPort);
  int socket_ = -1;
  std::array<Buffer, 4> buffers_;
  std::string frame_id_;
  uint32_t newest_ = 0;
  std::atomic<bool> stop_{false};
  std::atomic<bool> connected_{false};
  std::atomic<uint32_t> delivered_{0};
  std::atomic<uint32_t> dropped_{0};
  std::atomic<uint32_t> resent_{0};
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
  rclcpp::Publisher<offmission_interfaces::msg::CameraStatus>::SharedPtr status_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::thread thread_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<InspectionCamera>());
  rclcpp::shutdown();
  return 0;
}
