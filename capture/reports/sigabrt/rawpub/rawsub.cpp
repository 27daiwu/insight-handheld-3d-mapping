// rawsub: GenericSubscription that logs length / buffer pointer / capacity of every received serialized message
// (exactly the object rosbag2 Recorder receives). Sandbox-only. usage: rawsub <topic> <type> [seconds]
#include <chrono>
#include <cstdio>
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/generic_subscription.hpp"
int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("rawsub");
  rclcpp::QoS qos(rclcpp::KeepLast(10)); qos.reliable();
  long n = 0;
  auto sub = node->create_generic_subscription(argv[1], argv[2], qos,
    [&](std::shared_ptr<rclcpp::SerializedMessage> m) {
      auto & r = m->get_rcl_serialized_message();
      printf("[rawsub] #%ld len=%zu cap=%zu buf=%p\n", n++, r.buffer_length, r.buffer_capacity, (void*)r.buffer); fflush(stdout);
    });
  rclcpp::executors::SingleThreadedExecutor ex; ex.add_node(node);
  auto end = std::chrono::steady_clock::now() + std::chrono::seconds(argc > 3 ? atoi(argv[3]) : 8);
  while (std::chrono::steady_clock::now() < end) ex.spin_some(std::chrono::milliseconds(50));
  rclcpp::shutdown();
}
