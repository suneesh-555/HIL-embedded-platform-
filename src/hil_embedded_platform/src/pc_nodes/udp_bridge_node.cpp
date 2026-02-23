#include "hil_embedded_platform/udp_bridge.hpp"

int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<hil_embedded_platform::UDPBridge>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
