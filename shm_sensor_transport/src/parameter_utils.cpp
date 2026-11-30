// Copyright 2026 Maik Knof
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

#include "shm_sensor_transport/parameter_utils.hpp"

#include <algorithm>
#include <shm_transport/metadata.hpp>

namespace shm_sensor_transport
{

RelayParameters declare_relay_parameters(
  rclcpp::Node & node,
  const std::string & default_input_topic)
{
  RelayParameters params;
  params.input_topic = node.declare_parameter<std::string>(
    "common.input_topic", default_input_topic);
  params.meta_topic = shm_transport::resolve_metadata_topic(params.input_topic);
  params.status_topic = node.declare_parameter<std::string>("common.status_topic", "");
  params.name_prefix = node.declare_parameter<std::string>("common.name_prefix", "ros2_shm_sensor");
  params.slot_count = node.declare_parameter<int>("common.slot_count", 8);
  const auto capacity = node.declare_parameter<std::int64_t>("common.slot_size_bytes", 0);
  if (capacity < 0) {throw std::invalid_argument("common.slot_size_bytes must be nonnegative");}
  params.slot_size_bytes = static_cast<std::uint64_t>(capacity);
  params.allow_resize = node.declare_parameter<bool>("common.allow_resize", false);
  params.publish_status = node.declare_parameter<bool>("common.publish_status", false);
  params.status_rate = node.declare_parameter<double>("common.status_rate", 1.0);
  params.rate_limit_hz = node.declare_parameter<double>("common.rate_limit_hz", 0.0);

  params.use_sensor_data_qos = node.declare_parameter<bool>("qos.use_sensor_data_qos", true);
  params.reliable = node.declare_parameter<bool>("qos.reliable", false);
  params.depth = node.declare_parameter<int>("qos.depth", 1);

  params.warn_on_oversized_frame =
    node.declare_parameter<bool>("diagnostics.warn_on_oversized_frame", true);
  params.warn_on_late_initialization =
    node.declare_parameter<bool>("diagnostics.warn_on_late_initialization", true);

  params.slot_count = std::max(1, params.slot_count);
  params.depth = std::max(1, params.depth);
  params.status_rate = std::max(0.0, params.status_rate);
  params.rate_limit_hz = std::max(0.0, params.rate_limit_hz);
  return params;
}

}  // namespace shm_sensor_transport
