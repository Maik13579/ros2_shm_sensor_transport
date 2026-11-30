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

#pragma once

#include <cstdint>
#include <stdexcept>
#include <string>
#include <utility>

#include <rclcpp/rclcpp.hpp>
#include <shm_transport/shm_publisher.hpp>

#include "shm_sensor_transport/qos_utils.hpp"
#include "shm_sensor_transport/shm_message_traits.hpp"

namespace shm_sensor_transport
{

/// Sensor publication settings; allocation and synchronization belong to shm_transport.
struct ShmPublisherOptions
{
  std::string name_prefix{"ros2_shm_sensor"};
  int slot_count{8};
  std::uint64_t slot_size_bytes{0};
  bool allow_resize{false};
  rclcpp::QoS qos{make_metadata_qos(true, false, 1)};
  bool warn_on_oversized_frame{true};
};

enum class ShmPublishError
{
  None,
  Oversized,
  CreateFailed,
  WriteFailed,
};

/// Publish sensor data and its layout through the generic SHM transport.
template<typename SensorMessageT>
class ShmPublisher
{
public:
  using Traits = ShmMessageTraits<SensorMessageT>;
  using MetadataMessage = typename Traits::MetadataMessage;

  template<typename NodeT>
  ShmPublisher(NodeT * node, const std::string & topic, ShmPublisherOptions options = {})
  : logger_(checked_node(node).get_logger()), clock_(node->get_clock()),
    warn_on_failure_(options.warn_on_oversized_frame),
    transport_(*node, topic, transport_options(options)) {}

  bool publish(const SensorMessageT & msg)
  {
    last_error_ = ShmPublishError::None;
    try {
      transport_.publish(Traits::payload(msg), Traits::encode(msg));
      return true;
    } catch (const std::length_error & error) {
      last_error_ = ShmPublishError::Oversized;
      warn(error.what());
    } catch (const std::exception & error) {
      last_error_ = transport_.is_open() ?
        ShmPublishError::WriteFailed : ShmPublishError::CreateFailed;
      RCLCPP_ERROR(logger_, "Sensor SHM publication failed: %s", error.what());
    }
    return false;
  }

  void close() {transport_.close();}
  rclcpp::PublisherBase::SharedPtr metadata_publisher() const
  {
    return transport_.metadata_publisher();
  }
  std::string metadata_topic() const {return transport_.metadata_topic();}
  std::string shm_name() const {return transport_.shm_name();}
  bool is_open() const {return transport_.is_open();}
  std::uint32_t slot_count() const {return transport_.slot_count();}
  std::uint64_t slot_size() const {return transport_.slot_size();}
  std::uint64_t total_size() const {return transport_.total_size();}
  ShmPublishError last_error() const {return last_error_;}

private:
  template<typename NodeT>
  static NodeT & checked_node(NodeT * node)
  {
    if (node == nullptr) {throw std::invalid_argument("node must not be null");}
    return *node;
  }

  static shm_transport::ShmPublisherOptions transport_options(const ShmPublisherOptions & options)
  {
    if (options.slot_count <= 0) {throw std::invalid_argument("slot_count must be positive");}
    shm_transport::ShmPublisherOptions result;
    result.ring.slot_count = static_cast<std::uint32_t>(options.slot_count);
    result.ring.slot_size_bytes = options.slot_size_bytes;
    result.ring.allow_resize = options.allow_resize;
    result.ring.name_prefix = options.name_prefix;
    result.qos = options.qos;
    return result;
  }

  void warn(const char * message)
  {
    if (warn_on_failure_) {
      RCLCPP_WARN_THROTTLE(logger_, *clock_, 5000, "%s", message);
    }
  }

  rclcpp::Logger logger_;
  rclcpp::Clock::SharedPtr clock_;
  bool warn_on_failure_;
  shm_transport::ShmPublisher<MetadataMessage> transport_;
  ShmPublishError last_error_{ShmPublishError::None};
};

using ShmCompressedImagePublisher = ShmPublisher<sensor_msgs::msg::CompressedImage>;
using ShmImagePublisher = ShmPublisher<sensor_msgs::msg::Image>;
using ShmPointCloud2Publisher = ShmPublisher<sensor_msgs::msg::PointCloud2>;

}  // namespace shm_sensor_transport
