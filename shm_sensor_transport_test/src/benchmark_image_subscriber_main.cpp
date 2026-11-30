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

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <iostream>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "shm_sensor_transport_test/benchmark_image_publisher_component.hpp"
#include "shm_sensor_transport_test/benchmark_image_subscriber.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    rclcpp::NodeOptions options;
    auto config = std::make_shared<rclcpp::Node>("benchmark_worker_config", options);
    const bool ipc = config->declare_parameter<bool>("ipc", false);
    const int count = ipc ? config->declare_parameter<int>("subscribers", 1) : 1;
    const auto timeout = config->declare_parameter<double>("timeout", 20.0);
    const auto result_file = config->declare_parameter<std::string>("result_file", "");
    const int worker_index = config->declare_parameter<int>("subscriber_index", 0);
    const int frames = config->declare_parameter<int>("frames", 120);
    const int payload_size = config->declare_parameter<int>("payload_size", 1048576);
    const auto rate_hz = config->declare_parameter<double>("rate_hz", 120.0);
    if (count < 1 || frames < 1 || timeout <= 0.0 || payload_size < 1 || rate_hz <= 0.0) {
      throw std::invalid_argument("benchmark counts, sizes, rate, and timeout must be positive");
    }
    // Keep publisher and subscriber defaults identical when running the native worker directly.
    options.parameter_overrides(config->get_parameters({"frames", "payload_size", "rate_hz"}));
    config.reset();
    options.use_intra_process_comms(ipc);
    rclcpp::executors::SingleThreadedExecutor executor;
    using Subscriber = shm_sensor_transport_test::BenchmarkImageSubscriber;
    std::vector<std::shared_ptr<Subscriber>> subscribers;
    // Compare addresses as integers; these entries never dereference a destroyed image.
    std::vector<std::pair<std::uintptr_t, std::uintptr_t>> addresses(ipc ? frames : 0);
    std::shared_ptr<shm_sensor_transport_test::BenchmarkImagePublisherComponent> publisher;
    if (ipc) {
      publisher =
        std::make_shared<shm_sensor_transport_test::BenchmarkImagePublisherComponent>(options);
      publisher->set_publish_observer(
        [&addresses](const auto & image) {
          if (image.header.frame_id.compare(0, 7, "warmup_") != 0) {
            addresses.at(std::stoul(image.header.frame_id)) = {
              reinterpret_cast<std::uintptr_t>(&image),
              reinterpret_cast<std::uintptr_t>(image.data.data())};
          }
        });
      executor.add_node(publisher);
    }
    for (int index = 0; index < count; ++index) {
      auto subscriber = std::make_shared<Subscriber>(options, worker_index + index);
      if (ipc) {
        subscriber->set_pointer_check(
          [&addresses](const auto & image) {
            const auto expected = addresses.at(std::stoul(image.header.frame_id));
            const auto actual = std::make_pair(
              reinterpret_cast<std::uintptr_t>(&image),
              reinterpret_cast<std::uintptr_t>(image.data.data()));
            return expected == actual;
          });
      }
      executor.add_node(subscriber);
      subscribers.push_back(std::move(subscriber));
    }
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout);
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline &&
      !std::all_of(
        subscribers.begin(), subscribers.end(), [](const auto & sub) {
          return sub->complete();
        }))
    {
      executor.spin_once(std::chrono::milliseconds(20));
    }
    std::ofstream file;
    if (!result_file.empty()) {
      file.open(result_file);
      if (!file) {throw std::runtime_error("Cannot open benchmark result file");}
    }
    auto & output = result_file.empty() ? std::cout : file;
    if (ipc) {output << "{\"subscribers\":[";}
    for (std::size_t index = 0; index < subscribers.size(); ++index) {
      if (index > 0) {output << ',';}
      output << subscribers[index]->result_json();
    }
    if (ipc) {output << "]}";}
    output << std::endl;
  } catch (const std::exception & error) {
    std::cerr << error.what() << std::endl;
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
