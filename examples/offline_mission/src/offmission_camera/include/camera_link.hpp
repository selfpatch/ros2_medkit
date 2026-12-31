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

// What travels on the cable between the camera and the robot, over UDP. Modelled after GigE
// Vision: an image is a block of numbered packets, lost packets are requested again, and the
// camera only sends while it gets heartbeats.
#pragma once

#include <arpa/inet.h>
#include <netinet/in.h>

#include <cstddef>
#include <cstdint>

namespace camera_link {

constexpr char kRobotInterface[] = "cam0";
constexpr char kCameraInterface[] = "cam1";
constexpr char kRobotIp[] = "10.77.0.1";
constexpr char kCameraIp[] = "10.77.0.2";
constexpr uint16_t kStreamPort = 5000;
constexpr uint16_t kControlPort = 5001;
constexpr uint32_t kMagic = 0x4f4d4331;
// One packet with its headers fits into a jumbo frame of 9000 bytes.
constexpr int kMtu = 9000;
constexpr size_t kPayload = 8800;

enum Type : uint8_t { kData = 1, kHeartbeat = 2, kResend = 3 };

// Both ends run on the same computer, so there is no byte order to take care of.
#pragma pack(push, 1)
struct Header {
  uint32_t magic = kMagic;
  uint8_t type = kData;
  uint8_t again = 0;  // 1 for a packet that was requested again
  uint16_t width = 0;
  uint16_t height = 0;
  uint32_t block = 0;  // number of the image, from 1
  uint32_t packet = 0;
  uint32_t packets = 0;  // in this image
  uint32_t bytes = 0;    // of this image
  int64_t stamp = 0;     // nanoseconds
};

struct Resend {
  Header header;
  uint32_t first = 0;
  uint32_t last = 0;
};
#pragma pack(pop)

inline uint32_t packet_count(size_t bytes) {
  return static_cast<uint32_t>((bytes + kPayload - 1) / kPayload);
}

inline sockaddr_in address(const char * ip, uint16_t port) {
  sockaddr_in result{};
  result.sin_family = AF_INET;
  result.sin_port = htons(port);
  inet_pton(AF_INET, ip, &result.sin_addr);
  return result;
}

}  // namespace camera_link
