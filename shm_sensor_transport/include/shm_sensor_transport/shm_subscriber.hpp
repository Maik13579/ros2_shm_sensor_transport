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

#include <algorithm>
#include <chrono>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>
#include <utility>

#include <shm_transport/shm_subscriber.hpp>

#include "shm_sensor_transport/qos_utils.hpp"
#include "shm_sensor_transport/shm_message_traits.hpp"

namespace shm_sensor_transport
{

struct ShmSubscriberOptions
{
  rclcpp::QoS qos{make_metadata_qos(true, false, 1)};
  double rate_limit_hz{0.0};
  rclcpp::SubscriptionOptions subscription_options;
};

/// Decode owned SHM bytes into normal sensor messages before application callbacks.
template<typename SensorMessageT>
class ShmSubscriber
{
public:
  using Traits = ShmMessageTraits<SensorMessageT>;
  using MetadataMessage = typename Traits::MetadataMessage;
  using Callback = std::function<void (std::unique_ptr<SensorMessageT>, const MetadataMessage &)>;

  template<typename NodeT>
  ShmSubscriber(
    NodeT * node, const std::string & topic, Callback callback, ShmSubscriberOptions options = {})
  {
    if (node == nullptr) {throw std::invalid_argument("node must not be null");}
    if (!callback) {throw std::invalid_argument("callback must not be empty");}
    auto state = std::make_shared<State>(
      std::move(callback), options.rate_limit_hz,
      node->get_logger());
    shm_transport::ShmSubscriberOptions transport_options;
    transport_options.qos = options.qos;
    transport_options.subscription_options = options.subscription_options;
    transport_ = std::make_unique<shm_transport::ShmSubscriber<MetadataMessage>>(
      *node, topic,
      [state](std::vector<std::uint8_t> bytes, typename MetadataMessage::ConstSharedPtr metadata) {
        const auto now = std::chrono::steady_clock::now();
        if (state->last_callback && state->rate_limit_hz > 0.0 &&
        std::chrono::duration<double>(now - *state->last_callback).count() <
        1.0 / state->rate_limit_hz)
        {
          return;
        }
        try {
          state->callback(Traits::decode(std::move(bytes), *metadata), *metadata);
          state->last_callback = now;
        } catch (const std::exception & error) {
          RCLCPP_ERROR(state->logger, "Sensor SHM callback failed: %s", error.what());
        }
      }, transport_options);
  }

  void close() {transport_->close();}
  typename rclcpp::Subscription<MetadataMessage>::SharedPtr subscription() const
  {
    return transport_->subscription();
  }
  std::string metadata_topic() const {return transport_->metadata_topic();}

private:
  struct State
  {
    State(Callback value, double rate, rclcpp::Logger log)
    : callback(std::move(value)), rate_limit_hz(std::max(0.0, rate)), logger(log) {}
    Callback callback;
    double rate_limit_hz;
    rclcpp::Logger logger;
    std::optional<std::chrono::steady_clock::time_point> last_callback;
  };
  std::unique_ptr<shm_transport::ShmSubscriber<MetadataMessage>> transport_;
};

using ShmCompressedImageSubscriber = ShmSubscriber<sensor_msgs::msg::CompressedImage>;
using ShmImageSubscriber = ShmSubscriber<sensor_msgs::msg::Image>;
using ShmPointCloud2Subscriber = ShmSubscriber<sensor_msgs::msg::PointCloud2>;

}  // namespace shm_sensor_transport
