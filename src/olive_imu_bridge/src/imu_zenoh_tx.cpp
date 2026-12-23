#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <poll.h>
#include <stdexcept>
#include <string>
#include <sys/socket.h>
#include <sys/un.h>
#include <thread>
#include <unistd.h>
#include <vector>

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

int64_t system_now_ns() noexcept
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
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

class ImuZenohTx : public rclcpp::Node
{
public:
  ImuZenohTx()
  : Node("olive_imu_zenoh_tx")
  {
    const auto output_topic = this->declare_parameter<std::string>(
      "output_topic", "/olive/olixSense/x1/id001/imu");
    socket_path_ = this->declare_parameter<std::string>(
      "socket_path",
      "/home/torque_control/experiment/OliveSensorJazzyBridge/olive_imu_bridge.sock");
    const auto reliability = this->declare_parameter<std::string>(
      "qos_reliability", "reliable");
    const auto depth = this->declare_parameter<int64_t>("qos_depth", 10);
    restamp_ = this->declare_parameter<bool>("restamp", false);
    frame_id_override_ = this->declare_parameter<std::string>("frame_id_override", "");
    stats_period_sec_ = this->declare_parameter<double>("stats_period_sec", 5.0);

    if (socket_path_.empty() || socket_path_.size() >= sizeof(sockaddr_un::sun_path)) {
      throw std::invalid_argument("Invalid Unix socket_path length");
    }

    const auto qos = make_qos(reliability, depth);
    pub_ = this->create_publisher<sensor_msgs::msg::Imu>(output_topic, qos);

    fd_.reset(::socket(AF_UNIX, SOCK_DGRAM | SOCK_CLOEXEC, 0));
    if (!fd_.valid()) {
      throw std::runtime_error(
        std::string("socket() failed: ") + std::strerror(errno));
    }

    const int rcvbuf_bytes = 32 * 1024;  // kernel doubles on Linux (~64 KiB effective)
    ::setsockopt(fd_.get(), SOL_SOCKET, SO_RCVBUF, &rcvbuf_bytes, sizeof(rcvbuf_bytes));

    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    std::snprintf(addr.sun_path, sizeof(addr.sun_path), "%s", socket_path_.c_str());
    const auto addr_len = static_cast<socklen_t>(
      offsetof(sockaddr_un, sun_path) + socket_path_.size() + 1);

    ::unlink(socket_path_.c_str());
    if (::bind(fd_.get(), reinterpret_cast<const sockaddr *>(&addr), addr_len) < 0) {
      throw std::runtime_error(
        std::string("bind(") + socket_path_ + ") failed: " + std::strerror(errno));
    }

    samples_ns_.reserve(8192);
    stamp_age_ns_.reserve(8192);
    rx_thread_ = std::thread([this]() { receive_loop(); });

    RCLCPP_INFO(
      this->get_logger(),
      "Zenoh TX ready: unix://%s -> topic=%s reliability=%s depth=%ld restamp=%s",
      socket_path_.c_str(), output_topic.c_str(), reliability.c_str(),
      static_cast<long>(depth), restamp_ ? "true" : "false");
  }

  ~ImuZenohTx() override
  {
    running_.store(false, std::memory_order_relaxed);
    if (rx_thread_.joinable()) {
      rx_thread_.join();
    }
    ::unlink(socket_path_.c_str());
  }

private:
  void receive_loop()
  {
    olive_bridge::ImuPacket pkt{};
    sensor_msgs::msg::Imu msg{};
    msg.header.frame_id.reserve(64);

    pollfd pfd{fd_.get(), POLLIN, 0};
    int64_t window_start_ns = steady_now_ns();
    uint64_t window_count = 0;
    uint64_t seq_gaps = 0;
    uint64_t last_seq = 0;
    bool has_seq = false;

    while (running_.load(std::memory_order_relaxed) && rclcpp::ok()) {
      const int ready = ::poll(&pfd, 1, 100);
      if (ready < 0) {
        if (errno == EINTR) {
          continue;
        }
        RCLCPP_ERROR_THROTTLE(
          this->get_logger(), *this->get_clock(), 5000,
          "poll() failed: %s", std::strerror(errno));
        continue;
      }
      if (ready == 0 || !(pfd.revents & POLLIN)) {
        continue;
      }

      const ssize_t n = ::recv(fd_.get(), &pkt, sizeof(pkt), 0);
      if (n != static_cast<ssize_t>(sizeof(pkt)) ||
        pkt.magic != olive_bridge::kImuPacketMagic ||
        pkt.version != olive_bridge::kImuPacketVersion)
      {
        continue;
      }

      if (has_seq && pkt.seq > last_seq + 1) {
        seq_gaps += (pkt.seq - last_seq - 1);
      }
      last_seq = pkt.seq;
      has_seq = true;

      if (restamp_) {
        msg.header.stamp = this->get_clock()->now();
      } else {
        msg.header.stamp.sec = pkt.stamp_sec;
        msg.header.stamp.nanosec = pkt.stamp_nanosec;
      }

      if (!frame_id_override_.empty()) {
        msg.header.frame_id = frame_id_override_;
      } else {
        msg.header.frame_id.assign(
          pkt.frame_id, ::strnlen(pkt.frame_id, sizeof(pkt.frame_id)));
      }

      msg.orientation.x = pkt.orientation[0];
      msg.orientation.y = pkt.orientation[1];
      msg.orientation.z = pkt.orientation[2];
      msg.orientation.w = pkt.orientation[3];
      std::copy_n(pkt.orientation_covariance, 9, msg.orientation_covariance.begin());

      msg.angular_velocity.x = pkt.angular_velocity[0];
      msg.angular_velocity.y = pkt.angular_velocity[1];
      msg.angular_velocity.z = pkt.angular_velocity[2];
      std::copy_n(
        pkt.angular_velocity_covariance, 9, msg.angular_velocity_covariance.begin());

      msg.linear_acceleration.x = pkt.linear_acceleration[0];
      msg.linear_acceleration.y = pkt.linear_acceleration[1];
      msg.linear_acceleration.z = pkt.linear_acceleration[2];
      std::copy_n(
        pkt.linear_acceleration_covariance, 9, msg.linear_acceleration_covariance.begin());

      pub_->publish(msg);

      if (stats_period_sec_ > 0.0) {
        const int64_t now_ns = steady_now_ns();
        const int64_t wall_ns = system_now_ns();
        const int64_t pkt_stamp_ns =
          static_cast<int64_t>(pkt.stamp_sec) * 1000000000LL +
          static_cast<int64_t>(pkt.stamp_nanosec);
        if (samples_ns_.size() < 8192) {
          samples_ns_.push_back(now_ns - pkt.rx_mono_ns);
          stamp_age_ns_.push_back(wall_ns - pkt_stamp_ns);
        }
        ++window_count;
        const double elapsed_sec = static_cast<double>(now_ns - window_start_ns) * 1e-9;
        if (elapsed_sec >= stats_period_sec_ && !samples_ns_.empty()) {
          std::sort(samples_ns_.begin(), samples_ns_.end());
          std::sort(stamp_age_ns_.begin(), stamp_age_ns_.end());
          const std::size_t count = samples_ns_.size();
          const double p50_us =
            static_cast<double>(samples_ns_[(count - 1) * 50 / 100]) * 1e-3;
          const double p99_us =
            static_cast<double>(samples_ns_[(count - 1) * 99 / 100]) * 1e-3;
          const double max_us = static_cast<double>(samples_ns_.back()) * 1e-3;
          const double age_p50_ms =
            static_cast<double>(stamp_age_ns_[(count - 1) * 50 / 100]) * 1e-6;
          const double age_p99_ms =
            static_cast<double>(stamp_age_ns_[(count - 1) * 99 / 100]) * 1e-6;
          const double age_max_ms = static_cast<double>(stamp_age_ns_.back()) * 1e-6;
          const double hz = static_cast<double>(window_count) / elapsed_sec;

          RCLCPP_INFO(
            this->get_logger(),
            "rate=%.1f Hz | bridge hop p50=%.1f us p99=%.1f us max=%.1f us | "
            "stamp_age p50=%.2f ms p99=%.2f ms max=%.2f ms | seq_gaps=%lu",
            hz, p50_us, p99_us, max_us, age_p50_ms, age_p99_ms, age_max_ms,
            static_cast<unsigned long>(seq_gaps));

          samples_ns_.clear();
          stamp_age_ns_.clear();
          window_start_ns = now_ns;
          window_count = 0;
          seq_gaps = 0;
        }
      }
    }
  }

  std::string socket_path_;
  std::string frame_id_override_;
  bool restamp_{false};
  double stats_period_sec_{5.0};
  olive_bridge::UniqueFd fd_;
  std::atomic<bool> running_{true};
  std::vector<int64_t> samples_ns_;
  std::vector<int64_t> stamp_age_ns_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_;
  std::thread rx_thread_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int exit_code = 0;
  try {
    auto node = std::make_shared<ImuZenohTx>();
    rclcpp::spin(node);
    node.reset();  // join RX thread before shutting down rclcpp context
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("olive_imu_zenoh_tx"), "%s", e.what());
    exit_code = 1;
  }
  rclcpp::shutdown();
  return exit_code;
}
