#include "hil_embedded_platform/udp_bridge.hpp"
#include <chrono>
#include <cstring>
#include <iostream>

namespace hil_embedded_platform
{

UDPBridge::UDPBridge(const rclcpp::NodeOptions& options)
: Node("udp_bridge", options),
  running_(false),
  packet_count_(0),
  packet_loss_count_(0)
{
  // Declare parameters
  this->declare_parameter<std::string>("esp_ip", "192.168.4.1");
  this->declare_parameter<int>("esp_port", 8888);
  this->declare_parameter<int>("pc_port", 8889);
  this->declare_parameter<double>("timeout_ms", 100.0);
  
  // Get parameters
  esp_ip_ = this->get_parameter("esp_ip").as_string();
  esp_port_ = this->get_parameter("esp_port").as_int();
  pc_port_ = this->get_parameter("pc_port").as_int();
  timeout_ms_ = this->get_parameter("timeout_ms").as_double();
  
  // Create ROS2 interfaces
  cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
    "/cmd_vel", 10, std::bind(&UDPBridge::cmdVelCallback, this, std::placeholders::_1));
    
  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    "/odom", 10, std::bind(&UDPBridge::odomCallback, this, std::placeholders::_1));
    
  embedded_odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/embedded_odom", 10);
  latency_pub_ = this->create_publisher<std_msgs::msg::Float32>("/hil_latency", 10);
  
  // Create UDP socket
  sockfd_ = socket(AF_INET, SOCK_DGRAM, 0);
  if (sockfd_ < 0) {
    RCLCPP_ERROR(this->get_logger(), "Failed to create socket");
    return;
  }
  
  // Set socket timeout
  struct timeval tv;
  tv.tv_sec = 0;
  tv.tv_usec = 100000; // 100ms timeout
  setsockopt(sockfd_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
  
  // Bind to PC port
  memset(&pc_addr_, 0, sizeof(pc_addr_));
  pc_addr_.sin_family = AF_INET;
  pc_addr_.sin_addr.s_addr = INADDR_ANY;
  pc_addr_.sin_port = htons(pc_port_);
  
  if (bind(sockfd_, (struct sockaddr*)&pc_addr_, sizeof(pc_addr_)) < 0) {
    RCLCPP_ERROR(this->get_logger(), "Failed to bind socket to port %d", pc_port_);
    close(sockfd_);
    return;
  }
  
  // Configure ESP address
  memset(&esp_addr_, 0, sizeof(esp_addr_));
  esp_addr_.sin_family = AF_INET;
  esp_addr_.sin_addr.s_addr = inet_addr(esp_ip_.c_str());
  esp_addr_.sin_port = htons(esp_port_);
  
  // Start receive thread
  running_ = true;
  receive_thread_ = std::make_unique<std::thread>(&UDPBridge::udpReceiveLoop, this);
  
  RCLCPP_INFO(this->get_logger(), "UDP Bridge initialized");
  RCLCPP_INFO(this->get_logger(), "ESP32 IP: %s:%d", esp_ip_.c_str(), esp_port_);
  RCLCPP_INFO(this->get_logger(), "PC listening on port: %d", pc_port_);
}

UDPBridge::~UDPBridge()
{
  running_ = false;
  if (receive_thread_ && receive_thread_->joinable()) {
    receive_thread_->join();
  }
  if (sockfd_ >= 0) {
    close(sockfd_);
  }
  RCLCPP_INFO(this->get_logger(), "UDP Bridge shutdown");
}

void UDPBridge::cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  last_cmd_ = *msg;
}

void UDPBridge::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  last_odom_ = *msg;
  
  // Send command to embedded
  UDPMessage out_msg;
  out_msg.timestamp = static_cast<uint32_t>(
    std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::steady_clock::now().time_since_epoch()
    ).count()
  );
  out_msg.target_v = last_cmd_.linear.x;
  out_msg.target_w = last_cmd_.angular.z;
  out_msg.current_x = msg->pose.pose.position.x;
  out_msg.current_y = msg->pose.pose.position.y;
  out_msg.current_theta = 0.0; // Extract from quaternion
  out_msg.battery_voltage = 0.0;
  out_msg.checksum = calculateChecksum(out_msg);
  
  sendToEmbedded(out_msg);
  packet_count_++;
}

void UDPBridge::udpReceiveLoop()
{
  RCLCPP_INFO(this->get_logger(), "UDP receive thread started");
  
  while (running_ && rclcpp::ok()) {
    UDPMessage in_msg;
    if (receiveFromEmbedded(in_msg)) {
      auto now = std::chrono::steady_clock::now();
      auto receive_time = std::chrono::duration_cast<std::chrono::milliseconds>(
        now.time_since_epoch()).count();
      
      // Calculate latency
      int64_t latency = receive_time - in_msg.timestamp;
      
      // Publish metrics
      std_msgs::msg::Float32 latency_msg;
      latency_msg.data = static_cast<float>(latency);
      latency_pub_->publish(latency_msg);
      
      // Store for statistics
      latencies_.push_back(latency);
      if (latencies_.size() > 100) {
        latencies_.erase(latencies_.begin());
      }
      
      last_receive_time_ = this->now();
      
      // Log periodically
      if (packet_count_ % 100 == 0) {
        logPerformance();
      }
    } else {
      // Check for timeout
      auto time_since_last = this->now() - last_receive_time_;
      if (time_since_last.seconds() > timeout_ms_ / 1000.0) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
          "No data from ESP32 for %.1f seconds", time_since_last.seconds());
        packet_loss_count_++;
      }
    }
  }
}

void UDPBridge::sendToEmbedded(const UDPMessage& msg)
{
  std::lock_guard<std::mutex> lock(udp_mutex_);
  sendto(sockfd_, &msg, sizeof(msg), 0, 
         (struct sockaddr*)&esp_addr_, sizeof(esp_addr_));
}

bool UDPBridge::receiveFromEmbedded(UDPMessage& msg)
{
  socklen_t addr_len = sizeof(esp_addr_);
  int n = recvfrom(sockfd_, &msg, sizeof(msg), 0,
                   (struct sockaddr*)&esp_addr_, &addr_len);
  
  if (n == sizeof(msg) && validateChecksum(msg)) {
    return true;
  }
  return false;
}

uint8_t UDPBridge::calculateChecksum(const UDPMessage& msg)
{
  uint8_t checksum = 0;
  const uint8_t* bytes = reinterpret_cast<const uint8_t*>(&msg);
  for (size_t i = 0; i < sizeof(msg) - 1; i++) {
    checksum ^= bytes[i];
  }
  return checksum;
}

bool UDPBridge::validateChecksum(const UDPMessage& msg)
{
  uint8_t calculated = calculateChecksum(msg);
  return calculated == msg.checksum;
}

void UDPBridge::logPerformance()
{
  if (latencies_.empty()) return;
  
  double avg_latency = 0;
  double max_latency = 0;
  for (double lat : latencies_) {
    avg_latency += lat;
    if (lat > max_latency) max_latency = lat;
  }
  avg_latency /= latencies_.size();
  
  double packet_loss_rate = static_cast<double>(packet_loss_count_) / 
                           std::max(packet_count_, 1) * 100.0;
  
  RCLCPP_INFO(this->get_logger(),
    "HIL Metrics - Avg Latency: %.2f ms, Max: %.2f ms, Loss Rate: %.2f%%",
    avg_latency, max_latency, packet_loss_rate);
}

}  // namespace hil_embedded_platform

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(hil_embedded_platform::UDPBridge)
