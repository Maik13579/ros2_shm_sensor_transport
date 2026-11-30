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

#include <memory>
#include <string>
#include <utility>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/create_publisher.hpp>
#include <rclcpp/create_subscription.hpp>

namespace shm_sensor_transport
{

/// Provide node operations for transport APIs that supply individual ROS interfaces.
class NodeContext
{
public:
  template<typename NodeT>
  explicit NodeContext(NodeT & node, rclcpp::PublisherOptions options = {})
  : parameters_(node.get_node_parameters_interface()), topics_(node.get_node_topics_interface()),
    logging_(node.get_node_logging_interface()),
    clock_(std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME)), options_(std::move(options)) {}

  rclcpp::Logger get_logger() const {return logging_->get_logger();}
  rclcpp::Clock::SharedPtr get_clock() const {return clock_;}

  template<typename T>
  T declare_parameter(const std::string & name, const T & value)
  {
    return parameters_->declare_parameter(name, rclcpp::ParameterValue(value)).get<T>();
  }

  rclcpp::Parameter get_parameter(const std::string & name) const
  {
    return parameters_->get_parameter(name);
  }

  template<typename MessageT>
  auto create_publisher(const std::string & topic, const rclcpp::QoS & qos)
  {
    return rclcpp::create_publisher<MessageT>(parameters_, topics_, topic, qos, options_);
  }

  template<typename MessageT, typename CallbackT>
  auto create_subscription(
    const std::string & topic, const rclcpp::QoS & qos, CallbackT && callback,
    const rclcpp::SubscriptionOptions & options = {})
  {
    return rclcpp::create_subscription<MessageT>(
      parameters_, topics_, topic, qos,
      std::forward<CallbackT>(callback), options);
  }

private:
  rclcpp::node_interfaces::NodeParametersInterface::SharedPtr parameters_;
  rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr topics_;
  rclcpp::node_interfaces::NodeLoggingInterface::SharedPtr logging_;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::PublisherOptions options_;
};

}  // namespace shm_sensor_transport
