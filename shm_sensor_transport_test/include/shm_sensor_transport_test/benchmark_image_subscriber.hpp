// Copyright 2026 Maik Knof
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

#pragma once

#include <cstddef>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <shm_sensor_transport/shm_subscriber.hpp>

namespace shm_sensor_transport_test
{

/// Collect identical latency and payload checks for native ROS, SHM, and IPC subscribers.
class BenchmarkImageSubscriber : public rclcpp::Node
{
public:
  explicit BenchmarkImageSubscriber(const rclcpp::NodeOptions & options, int index = 0);
  bool complete() const;
  std::string result_json() const;
  void set_pointer_check(std::function<bool(const sensor_msgs::msg::Image &)> check);

private:
  void record(const sensor_msgs::msg::Image & image);

  int frame_count_;
  std::size_t payload_size_;
  double receive_window_;
  std::vector<double> latencies_ms_;
  std::vector<double> receive_times_;
  std::vector<bool> valid_samples_;
  int valid_frames_{0};
  int zero_copy_frames_{0};
  std::function<bool(const sensor_msgs::msg::Image &)> pointer_check_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subscription_;
  std::unique_ptr<shm_sensor_transport::ShmImageSubscriber> shm_subscription_;
};

}  // namespace shm_sensor_transport_test
