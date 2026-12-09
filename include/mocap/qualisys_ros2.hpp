#pragma once

#include <atomic>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include <RTProtocol.h>

class QualisysNode : public rclcpp::Node
{
public:
  explicit QualisysNode(const rclcpp::NodeOptions& node_options = rclcpp::NodeOptions());
  ~QualisysNode();

private:
  // Connection / config
  bool connect();
  void disconnect();
  bool start_streaming();

  // Receive loop (runs on its own thread) and frame handling
  void run();
  void process_frame(CRTPacket* packet);

  CRTProtocol rtProtocol;
  std::thread worker;
  std::atomic<bool> running{true};

  std::string serverIP;
  int basePort{0};
  int udpPort{0};
  std::string global_frame;

  // ROS publishers, indexed like the 6DOF bodies in QTM's settings
  std::vector<rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr> RigidbodyPub;
};
