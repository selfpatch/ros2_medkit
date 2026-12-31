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

cmake_minimum_required(VERSION 3.22)
project(offmission_camera)

set(CMAKE_CXX_STANDARD 17)
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(gz_msgs_vendor REQUIRED)
find_package(gz_transport_vendor REQUIRED)
find_package(gz-msgs REQUIRED)
find_package(gz-transport REQUIRED)
find_package(offmission_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(Threads REQUIRED)

# The camera itself. It knows nothing about ROS.
add_executable(camera_device src/camera_device.cpp)
target_include_directories(camera_device PRIVATE include)
target_link_libraries(camera_device gz-msgs::core gz-transport::core Threads::Threads)

# The driver on the computer of the robot.
add_executable(inspection_camera_driver src/inspection_camera_driver.cpp)
target_include_directories(inspection_camera_driver PRIVATE include)
ament_target_dependencies(inspection_camera_driver offmission_interfaces rclcpp sensor_msgs)
target_link_libraries(inspection_camera_driver Threads::Threads)

install(TARGETS camera_device inspection_camera_driver DESTINATION lib/${PROJECT_NAME})

ament_package()
