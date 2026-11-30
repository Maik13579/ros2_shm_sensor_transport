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

#include "shm_sensor_transport_test/benchmark_image_subscriber.hpp"

#include <array>
#include <chrono>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace shm_sensor_transport_test
{
namespace
{
double monotonic_seconds()
{
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

template<typename ValuesT>
void write_array(std::ostream & output, const ValuesT & values)
{
  output << '[';
  bool first = true;
  for (const auto value : values) {
    if (!first) {output << ',';}
    output << value;
    first = false;
  }
  output << ']';
}
}  // namespace

BenchmarkImageSubscriber::BenchmarkImageSubscriber(const rclcpp::NodeOptions & options, int index)
: Node("benchmark_image_subscriber_" + std::to_string(index), options)
{
  frame_count_ = declare_parameter<int>("frames", 120);
  payload_size_ = static_cast<std::size_t>(declare_parameter<int>("payload_size", 1048576));
  receive_window_ = frame_count_ / declare_parameter<double>("rate_hz", 120.0) + 1.0;
  const auto topic = declare_parameter<std::string>("topic", "/benchmark/image_raw");
  const auto mode = declare_parameter<std::string>("mode", "normal");
  latencies_ms_.reserve(frame_count_);
  receive_times_.reserve(frame_count_);
  valid_samples_.reserve(frame_count_);
  if (mode == "normal") {
    subscription_ = create_subscription<sensor_msgs::msg::Image>(
      topic, rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Image::ConstSharedPtr image) {record(*image);});
  } else if (mode == "shm") {
    shm_subscription_ = std::make_unique<shm_sensor_transport::ShmImageSubscriber>(
      this, topic, [this](auto image, const auto &) {record(*image);});
  } else {
    throw std::invalid_argument("unknown benchmark subscriber mode: " + mode);
  }
}

void BenchmarkImageSubscriber::set_pointer_check(
  std::function<bool(const sensor_msgs::msg::Image &)> check)
{
  pointer_check_ = std::move(check);
}

void BenchmarkImageSubscriber::record(const sensor_msgs::msg::Image & image)
{
  if (image.header.frame_id.compare(0, 7, "warmup_") == 0) {return;}
  std::size_t consumed = 0;
  int sequence;
  try {
    sequence = std::stoi(image.header.frame_id, &consumed);
  } catch (const std::exception &) {
    return;
  }
  if (consumed != image.header.frame_id.size() || sequence < 0 || sequence >= frame_count_) {
    return;
  }
  const auto received_ns = now().nanoseconds();
  latencies_ms_.push_back(
    (received_ns - rclcpp::Time(image.header.stamp).nanoseconds()) / 1000000.0);
  receive_times_.push_back(monotonic_seconds());
  // Use the same five deterministic sentinel positions as the Python subscriber.
  const std::array<std::size_t, 5> offsets{
    0, payload_size_ / 4, payload_size_ / 2, payload_size_ * 3 / 4, payload_size_ - 1};
  bool valid = image.data.size() == payload_size_;
  if (valid) {
    for (const auto offset : offsets) {
      valid = valid && image.data[offset] == (sequence + offset) % 251;
    }
  }
  valid_samples_.push_back(valid);
  if (valid) {++valid_frames_;}
  if (pointer_check_ && pointer_check_(image)) {++zero_copy_frames_;}
}

bool BenchmarkImageSubscriber::complete() const
{
  return latencies_ms_.size() >= static_cast<std::size_t>(frame_count_) ||
         (!receive_times_.empty() &&
         monotonic_seconds() - receive_times_.front() >= receive_window_);
}

std::string BenchmarkImageSubscriber::result_json() const
{
  std::ostringstream output;
  output << std::setprecision(17) << std::boolalpha << "{\"latencies_ms\":";
  write_array(output, latencies_ms_);
  output << ",\"receive_times\":";
  write_array(output, receive_times_);
  output << ",\"valid_samples\":";
  write_array(output, valid_samples_);
  output << ",\"valid_frames\":" << valid_frames_ << ",\"first_receive_time\":";
  if (receive_times_.empty()) {output << "null";} else {output << receive_times_.front();}
  output << ",\"last_receive_time\":";
  if (receive_times_.empty()) {output << "null";} else {output << receive_times_.back();}
  output << ",\"zero_copy_frames\":";
  if (pointer_check_) {output << zero_copy_frames_;} else {output << "null";}
  output << '}';
  return output.str();
}

}  // namespace shm_sensor_transport_test
