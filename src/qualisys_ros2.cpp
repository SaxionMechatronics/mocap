#include "mocap/qualisys_ros2.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cctype>
#include <cerrno>
#include <chrono>
#include <cmath>

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

namespace
{
// Receive timeout, so the loop notices shutdown [us].
constexpr int kReceiveTimeoutUs = 1000000;

// QTM allows names that are not valid ROS topic names (e.g. spaces).
std::string to_topic_name(const std::string& body_name)
{
  std::string out = body_name;
  for (char& c : out) {
    if (!std::isalnum(static_cast<unsigned char>(c)) && c != '_') {
      c = '_';
    }
  }
  if (out.empty() || std::isdigit(static_cast<unsigned char>(out.front()))) {
    out.insert(0, "_");
  }
  return out;
}
// The SDK's connect() blocks until the kernel gives up (minutes) when the server does not answer,
// which also holds up shutdown. Check that the port accepts a TCP connection first, with a timeout.
// Returns true for a hostname (not an IP): the SDK resolves and connects those itself.
bool tcp_reachable(const std::string& ip, int port, int timeout_ms)
{
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(static_cast<uint16_t>(port));
  if (inet_pton(AF_INET, ip.c_str(), &addr.sin_addr) != 1) {
    return true;
  }
  const int fd = socket(AF_INET, SOCK_STREAM, 0);
  if (fd < 0) {
    return true;
  }
  fcntl(fd, F_SETFL, fcntl(fd, F_GETFL, 0) | O_NONBLOCK);
  bool ok = ::connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0;
  if (!ok && errno == EINPROGRESS) {
    pollfd pfd{fd, POLLOUT, 0};
    int err = 0;
    socklen_t len = sizeof(err);
    ok = poll(&pfd, 1, timeout_ms) == 1 && getsockopt(fd, SOL_SOCKET, SO_ERROR, &err, &len) == 0 &&
         err == 0;
  }
  close(fd);
  return ok;
}
}  // namespace

// ----------------------------------------------------------------------------
// Node construction / destruction
// ----------------------------------------------------------------------------

QualisysNode::QualisysNode(const rclcpp::NodeOptions& node_options)
  : rclcpp::Node("qualisys_ros2_node", node_options)
{
  serverIP     = this->declare_parameter<std::string>("serverIP", "192.168.1.245");
  basePort     = this->declare_parameter<int>("basePort", 22222);
  udpPort      = this->declare_parameter<int>("udpPort", 6734);  // 0: stream over TCP
  global_frame = this->declare_parameter<std::string>("global_frame", "world");

  // Connecting and receiving block, so they run off the executor. The loop also
  // reconnects when QTM restarts or the connection drops.
  worker = std::thread(&QualisysNode::run, this);
}

QualisysNode::~QualisysNode()
{
  running = false;
  if (worker.joinable()) {
    worker.join();
  }
  disconnect();
}

bool QualisysNode::connect()
{
  if (!tcp_reachable(serverIP, basePort, 1000)) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000,
                         "QTM not reachable at %s:%d (is QTM running, RT server on?), retrying...",
                         serverIP.c_str(), basePort);
    return false;
  }

  const std::string transport = udpPort > 0 ? "UDP port " + std::to_string(udpPort) : "TCP";
  RCLCPP_INFO(get_logger(), "Connecting to QTM at %s:%d (frames over %s)...", serverIP.c_str(),
              basePort, transport.c_str());

  unsigned short port = static_cast<unsigned short>(udpPort);
  if (!rtProtocol.Connect(serverIP.c_str(), static_cast<unsigned short>(basePort),
                          udpPort > 0 ? &port : nullptr)) {
    RCLCPP_WARN(get_logger(), "Unable to connect to QTM: %s", rtProtocol.GetErrorString());
    return false;
  }

  std::string qtm_version;
  unsigned int major = 0, minor = 0;
  rtProtocol.GetQTMVersion(qtm_version);
  rtProtocol.GetVersion(major, minor);
  RCLCPP_INFO(get_logger(), "Connected to %s (RT protocol %u.%u)", qtm_version.c_str(), major,
              minor);
  return true;
}

void QualisysNode::disconnect()
{
  if (rtProtocol.Connected()) {
    rtProtocol.StreamFramesStop();
    rtProtocol.Disconnect();
  }
}

// ----------------------------------------------------------------------------
// Body settings / publishers
// ----------------------------------------------------------------------------

bool QualisysNode::start_streaming()
{
  bool data_available = false;
  if (!rtProtocol.Read6DOFSettings(data_available)) {
    RCLCPP_WARN(get_logger(), "Unable to read 6DOF settings: %s", rtProtocol.GetErrorString());
    return false;
  }

  // Create a PoseStamped publisher for each rigid body defined in QTM.
  RigidbodyPub.clear();
  const unsigned int count = rtProtocol.Get6DOFBodyCount();
  for (unsigned int i = 0; i < count; ++i) {
    const char* name = rtProtocol.Get6DOFBodyName(i);
    const std::string topic_name = to_topic_name(name ? name : "") + "/pose";
    RigidbodyPub.push_back(
      this->create_publisher<geometry_msgs::msg::PoseStamped>(topic_name, rclcpp::QoS(100)));
    RCLCPP_INFO(get_logger(), "Created PoseStamped publisher for rigid body '%s' on topic '%s'.",
                name ? name : "", topic_name.c_str());
  }
  if (count == 0) {
    RCLCPP_WARN(get_logger(), "QTM has no rigid bodies defined.");
  }

  if (!rtProtocol.StreamFrames(CRTProtocol::EStreamRate::RateAllFrames, 0,
                               static_cast<unsigned short>(udpPort), nullptr,
                               CRTProtocol::cComponent6d)) {
    RCLCPP_WARN(get_logger(), "Unable to start streaming: %s", rtProtocol.GetErrorString());
    return false;
  }
  return true;
}

// ----------------------------------------------------------------------------
// Receive loop / frame processing
// ----------------------------------------------------------------------------

void QualisysNode::run()
{
  bool streaming = false;
  auto last_reload = std::chrono::steady_clock::now();
  while (running && rclcpp::ok()) {
    if (!rtProtocol.Connected() || !streaming) {
      disconnect();
      streaming = connect() && start_streaming();
      if (!streaming) {
        std::this_thread::sleep_for(std::chrono::seconds(1));
      }
      continue;
    }

    CRTPacket::EPacketType type;
    const auto result = rtProtocol.Receive(type, true, kReceiveTimeoutUs);
    if (result == CNetwork::ResponseType::timeout) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "No frames from QTM (is it capturing or playing back?)");
      continue;
    }
    if (result != CNetwork::ResponseType::success) {
      RCLCPP_WARN(get_logger(), "Lost connection to QTM: %s", rtProtocol.GetErrorString());
      streaming = false;
      continue;
    }
    if (type != CRTPacket::PacketData) {
      continue;
    }

    CRTPacket* packet = rtProtocol.GetRTPacket();
    if (packet->Get6DOFBodyCount() != RigidbodyPub.size()) {
      // The rigid body definitions changed in QTM: read them again (at most every 2 s). Until
      // then the body indices can't be trusted, so the frame is dropped.
      const auto now = std::chrono::steady_clock::now();
      if (now - last_reload > std::chrono::seconds(2)) {
        last_reload = now;
        RCLCPP_INFO(get_logger(), "QTM rigid bodies changed, reloading.");
        rtProtocol.StreamFramesStop();
        streaming = start_streaming();
      }
      continue;
    }
    process_frame(packet);
  }
}

void QualisysNode::process_frame(CRTPacket* packet)
{
  const auto stamp = this->now();

  for (unsigned int i = 0; i < packet->Get6DOFBodyCount(); ++i) {
    float x, y, z;
    float r[9];
    if (!packet->Get6DOFBody(i, x, y, z, r)) {
      continue;
    }
    // QTM sends NaN for a body it is not tracking: publish nothing rather than a stale pose.
    if (std::isnan(x) || std::isnan(r[0])) {
      continue;
    }

    // Rotation matrix is column-major; position is in mm.
    const tf2::Matrix3x3 R(r[0], r[3], r[6],
                           r[1], r[4], r[7],
                           r[2], r[5], r[8]);
    tf2::Quaternion q;
    R.getRotation(q);
    q.normalize();

    geometry_msgs::msg::PoseStamped msg;
    msg.header.frame_id = global_frame;
    msg.header.stamp = stamp;

    msg.pose.position.x = x / 1000.0;
    msg.pose.position.y = y / 1000.0;
    msg.pose.position.z = z / 1000.0;

    msg.pose.orientation.x = q.x();
    msg.pose.orientation.y = q.y();
    msg.pose.orientation.z = q.z();
    msg.pose.orientation.w = q.w();

    RigidbodyPub[i]->publish(msg);
  }
}

// ----------------------------------------------------------------------------
// main
// ----------------------------------------------------------------------------

int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<QualisysNode>();
  rclcpp::spin(node);

  rclcpp::shutdown();
  return 0;
}
