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


#include <chrono>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <type_traits>
#include <shm_sensor_transport/shm_publisher.hpp>
#include <shm_sensor_transport/shm_subscriber.hpp>

template<typename MessageT>
MessageT sample()
{
  MessageT message;
  message.header.frame_id = "shm_sensor_interop";
  message.header.stamp.sec = 123;
  message.header.stamp.nanosec = 456;
  message.data = {0, 127, 128, 255};
  if constexpr (std::is_same_v<MessageT, sensor_msgs::msg::CompressedImage>) {
    message.format = "test/bytes";
  } else {
    message.height = 1;
    message.is_bigendian = true;
    if constexpr (std::is_same_v<MessageT, sensor_msgs::msg::Image>) {
      message.width = 4;
      message.encoding = "mono8";
      message.step = 4;
    } else {
      message.width = 1;
      message.point_step = 4;
      message.row_step = 4;
      message.is_dense = true;
      sensor_msgs::msg::PointField field;
      field.name = "value";
      field.datatype = sensor_msgs::msg::PointField::UINT32;
      field.count = 1;
      message.fields.push_back(field);
    }
  }
  return message;
}

template<typename MessageT>
int run(rclcpp::Node & node, const std::string & mode, const std::string & topic)
{
  const auto expected = sample<MessageT>();
  const auto qos = shm_transport::make_metadata_qos(true, true);
  if (mode == "publisher") {
    shm_sensor_transport::ShmPublisherOptions options;
    options.qos = qos;
    shm_sensor_transport::ShmPublisher<MessageT> publisher(&node, topic, options);
    if (!publisher.publish(expected)) {return 2;}
    std::cout << "READY" << std::endl;
    std::string command;
    std::getline(std::cin, command);
    return 0;
  }
  bool received = false;
  bool valid = false;
  shm_sensor_transport::ShmSubscriberOptions options;
  options.qos = qos;
  shm_sensor_transport::ShmSubscriber<MessageT> subscriber(&node, topic,
    [&](auto message, const auto &) {
      valid = *message == expected;
      received = true;
    }, options);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node.get_node_base_interface());
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(8);
  while (!received && std::chrono::steady_clock::now() < deadline) {
    executor.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  std::cout << (valid ? "OK" : "MISMATCH") << std::endl;
  return valid ? 0 : 3;
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  if (argc < 4) {return 1;}
  auto node = std::make_shared<rclcpp::Node>("sensor_interop_peer");
  const std::string type = argv[1];
  int result = 1;
  if (type == "image") {result = run<sensor_msgs::msg::Image>(*node, argv[2], argv[3]);}
  if (type == "compressed") {
    result = run<sensor_msgs::msg::CompressedImage>(*node, argv[2], argv[3]);
  }
  if (type == "cloud") {result = run<sensor_msgs::msg::PointCloud2>(*node, argv[2], argv[3]);}
  node.reset();
  rclcpp::shutdown();
  return result;
}
