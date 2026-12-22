#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <sys/socket.h>
#include <sys/un.h>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "imu_packet.hpp"

namespace
{

int64_t steady_now_ns() noexcept
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

rclcpp::QoS make_qos(const std::string & reliability, int64_t depth)
{
  if (depth < 1) {
    throw std::invalid_argument("qos_depth must be >= 1");
  }
  rclcpp::QoS qos(rclcpp::KeepLast(static_cast<std::size_t>(depth)));
  if (reliability == "best_effort") {
    qos.best_effort();
  } else if (reliability == "reliable") {
    qos.reliable();
  } else {
    throw std::invalid_argument("qos_reliability must be 'best_effort' or 'reliable'");
  }
  return qos;
}

}  // namespace

class ImuDdsRx : public rclcpp::Node
{
public:
  ImuDdsRx()
  : Node("olive_imu_dds_rx")
  {
    const auto input_topic = this->declare_parameter<std::string>(
      "input_topic", "/olive/olixSense/x1/id001/imu");
    socket_path_ = this->declare_parameter<std::string>(
      "socket_path",
      "/home/torque_control/experiment/OliveSensorJazzyBridge/olive_imu_bridge.sock");
    const auto reliability = this->declare_parameter<std::string>(
      "qos_reliability", "best_effort");
    const auto depth = this->declare_parameter<int64_t>("qos_depth", 10);

    if (socket_path_.empty() || socket_path_.size() >= sizeof(dest_.sun_path)) {
      throw std::invalid_argument("Invalid Unix socket_path length");
    }

    std::memset(&dest_, 0, sizeof(dest_));
    dest_.sun_family = AF_UNIX;
    std::snprintf(dest_.sun_path, sizeof(dest_.sun_path), "%s", socket_path_.c_str());
    addr_len_ = static_cast<socklen_t>(
      offsetof(sockaddr_un, sun_path) + socket_path_.size() + 1);

    fd_.reset(::socket(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0));
    if (!fd_.valid()) {
      throw std::runtime_error(
        std::string("socket() failed: ") + std::strerror(errno));
    }

    const auto qos = make_qos(reliability, depth);
    sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
      input_topic, qos,
      [this](const sensor_msgs::msg::Imu & msg) { on_imu(msg); });

    RCLCPP_INFO(
      this->get_logger(),
      "DDS RX ready: topic=%s reliability=%s depth=%ld -> unix://%s",
      input_topic.c_str(), reliability.c_str(), static_cast<long>(depth),
      socket_path_.c_str());
  }

private:
  void on_imu(const sensor_msgs::msg::Imu & msg)
  {
    olive_bridge::ImuPacket pkt{};
    pkt.magic = olive_bridge::kImuPacketMagic;
    pkt.version = olive_bridge::kImuPacketVersion;
    pkt.seq = next_seq_++;
    pkt.rx_mono_ns = steady_now_ns();
    pkt.stamp_sec = msg.header.stamp.sec;
    pkt.stamp_nanosec = msg.header.stamp.nanosec;
    std::snprintf(pkt.frame_id, sizeof(pkt.frame_id), "%s", msg.header.frame_id.c_str());

    pkt.orientation[0] = msg.orientation.x;
    pkt.orientation[1] = msg.orientation.y;
    pkt.orientation[2] = msg.orientation.z;
    pkt.orientation[3] = msg.orientation.w;
    std::copy(
      msg.orientation_covariance.begin(), msg.orientation_covariance.end(),
      pkt.orientation_covariance);

    pkt.angular_velocity[0] = msg.angular_velocity.x;
    pkt.angular_velocity[1] = msg.angular_velocity.y;
    pkt.angular_velocity[2] = msg.angular_velocity.z;
    std::copy(
      msg.angular_velocity_covariance.begin(), msg.angular_velocity_covariance.end(),
      pkt.angular_velocity_covariance);

    pkt.linear_acceleration[0] = msg.linear_acceleration.x;
    pkt.linear_acceleration[1] = msg.linear_acceleration.y;
    pkt.linear_acceleration[2] = msg.linear_acceleration.z;
    std::copy(
      msg.linear_acceleration_covariance.begin(), msg.linear_acceleration_covariance.end(),
      pkt.linear_acceleration_covariance);

    const ssize_t sent = ::sendto(
      fd_.get(), &pkt, sizeof(pkt), MSG_DONTWAIT,
      reinterpret_cast<const sockaddr *>(&dest_), addr_len_);

    if (sent != static_cast<ssize_t>(sizeof(pkt))) {
      const int err = errno;
      ++dropped_;
      if (err == ENOENT || err == ECONNREFUSED || err == EAGAIN || err == EWOULDBLOCK) {
        RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 5000,
          "TX peer unavailable/full (%s); total dropped=%lu",
          std::strerror(err), static_cast<unsigned long>(dropped_));
      } else {
        RCLCPP_ERROR_THROTTLE(
          this->get_logger(), *this->get_clock(), 5000,
          "sendto() failed (%s); total dropped=%lu",
          std::strerror(err), static_cast<unsigned long>(dropped_));
      }
    }
  }

  std::string socket_path_;
  sockaddr_un dest_{};
  socklen_t addr_len_{0};
  olive_bridge::UniqueFd fd_;
  uint64_t next_seq_{0};
  uint64_t dropped_{0};
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int exit_code = 0;
  try {
    auto node = std::make_shared<ImuDdsRx>();
    rclcpp::spin(node);
    node.reset();
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("olive_imu_dds_rx"), "%s", e.what());
    exit_code = 1;
  }
  rclcpp::shutdown();
  return exit_code;
}
