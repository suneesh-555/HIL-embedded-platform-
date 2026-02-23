#ifndef HIL_EMBEDDED_PLATFORM__UDP_BRIDGE_HPP_
#define HIL_EMBEDDED_PLATFORM__UDP_BRIDGE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/float32.hpp>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <unistd.h>
#include <thread>
#include <mutex>
#include <vector>

namespace hil_embedded_platform
{

struct UDPMessage
{
  uint32_t timestamp;      // milliseconds
  float target_v;          // target linear velocity
  float target_w;          // target angular velocity
  float current_x;         // current x position
  float current_y;         // current y position
  float current_theta;     // current orientation
  float battery_voltage;   // from embedded
  uint8_t checksum;        // simple XOR checksum
} __attribute__((packed));

class UDPBridge : public rclcpp::Node
{
public:
  explicit UDPBridge(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
  ~UDPBridge();

private:
  // ROS2 callbacks
  void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg);
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
  
  // UDP communication
  void udpReceiveLoop();
  void sendToEmbedded(const UDPMessage& msg);
  bool receiveFromEmbedded(UDPMessage& msg);
  uint8_t calculateChecksum(const UDPMessage& msg);
  bool validateChecksum(const UDPMessage& msg);
  
  // Metrics and logging
  void publishMetrics();
  void logPerformance();
  
  // ROS2 publishers and subscribers
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr embedded_odom_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr latency_pub_;
  
  // UDP socket
  int sockfd_;
  struct sockaddr_in esp_addr_;
  struct sockaddr_in pc_addr_;
  bool running_;
  std::unique_ptr<std::thread> receive_thread_;
  std::mutex udp_mutex_;
  
  // State
  geometry_msgs::msg::Twist last_cmd_;
  nav_msgs::msg::Odometry last_odom_;
  rclcpp::Time last_receive_time_;
  
  // Performance metrics
  std::vector<double> latencies_;
  int packet_count_;
  int packet_loss_count_;
  
  // Parameters
  std::string esp_ip_;
  int esp_port_;
  int pc_port_;
  double timeout_ms_;
};

}  // namespace hil_embedded_platform

#endif  // HIL_EMBEDDED_PLATFORM__UDP_BRIDGE_HPP_
