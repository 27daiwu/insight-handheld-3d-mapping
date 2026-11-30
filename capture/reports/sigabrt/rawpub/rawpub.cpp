// rawpub: publish RAW serialized payloads with exact control of the payload length via rclcpp::GenericPublisher.
// Sandbox-only tool for the SIGABRT investigation (ROS_DOMAIN_ID must NOT be 9).
//   rawpub <topic> <type> <mode> [rate_hz] [count] [transient_local]
// modes: empty   -> SerializedMessage(0): zero bytes, buffer_length=0
//        hdr     -> 4-byte CDR encapsulation header only (00 01 00 00)
//        valid   -> a correct CDR std_msgs/String ("hello")
//        garbage -> 3 random bytes
//        nullbuf -> buffer_length=0 and the rcl buffer freed (buffer==NULL, capacity 0)
//        big     -> 64 MiB valid-looking blob (header + zeros)
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <thread>
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/generic_publisher.hpp"
int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  if (argc < 4) { fprintf(stderr, "usage: rawpub topic type mode [hz] [count] [tl]\n"); return 2; }
  std::string topic = argv[1], type = argv[2], mode = argv[3];
  double hz = argc > 4 ? atof(argv[4]) : 10.0;
  long count = argc > 5 ? atol(argv[5]) : 20;
  bool tl = argc > 6 && std::string(argv[6]) == "tl";
  auto node = std::make_shared<rclcpp::Node>("rawpub");
  rclcpp::QoS qos(rclcpp::KeepLast(10));
  qos.reliable();
  if (tl) qos.transient_local();
  auto pub = node->create_generic_publisher(topic, type, qos);
  std::this_thread::sleep_for(std::chrono::seconds(2));   // let the recorder match
  for (long i = 0; i < count && rclcpp::ok(); ++i) {
    rclcpp::SerializedMessage m(0);
    auto & r = const_cast<rcl_serialized_message_t &>(m.get_rcl_serialized_message());
    auto fill = [&](const std::vector<uint8_t> & b) {
      m.reserve(b.size() ? b.size() : 1);
      if (!b.empty()) memcpy(r.buffer, b.data(), b.size());
      r.buffer_length = b.size();
    };
    if (mode == "empty") { m.reserve(8); r.buffer_length = 0; }
    else if (mode == "hdr") fill({0, 1, 0, 0});
    else if (mode == "valid") fill({0,1,0,0, 6,0,0,0, 'h','e','l','l','o',0});
    else if (mode == "garbage") fill({1, 2, 3});
    else if (mode == "nullbuf") { rcutils_allocator_t a = rcutils_get_default_allocator(); a.deallocate(r.buffer, a.state); r.buffer = nullptr; r.buffer_capacity = 0; r.buffer_length = 0; }
    else if (mode == "big") { std::vector<uint8_t> b(64u << 20, 0); b[1] = 1; fill(b); }
    try { pub->publish(m); fprintf(stderr, "[rawpub] published #%ld mode=%s len=%zu buf=%p\n", i, mode.c_str(), r.buffer_length, (void*)r.buffer); }
    catch (const std::exception & e) { fprintf(stderr, "[rawpub] publish threw: %s\n", e.what()); }
    std::this_thread::sleep_for(std::chrono::duration<double>(1.0 / hz));
  }
  rclcpp::shutdown();
  return 0;
}
