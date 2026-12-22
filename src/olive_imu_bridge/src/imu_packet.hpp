#pragma once

#include <cstdint>
#include <type_traits>
#include <unistd.h>

namespace olive_bridge
{

constexpr uint32_t kImuPacketMagic = 0x4F4C4956u;  // "OLIV"
constexpr uint32_t kImuPacketVersion = 1u;

struct ImuPacket
{
  uint32_t magic;
  uint32_t version;
  uint64_t seq;
  int64_t rx_mono_ns;
  int32_t stamp_sec;
  uint32_t stamp_nanosec;
  char frame_id[64];
  double orientation[4];                  // x, y, z, w
  double orientation_covariance[9];
  double angular_velocity[3];             // x, y, z
  double angular_velocity_covariance[9];
  double linear_acceleration[3];          // x, y, z
  double linear_acceleration_covariance[9];
};

static_assert(std::is_trivially_copyable_v<ImuPacket>);
static_assert(sizeof(ImuPacket) == 392);

class UniqueFd
{
public:
  explicit UniqueFd(int fd = -1) noexcept : fd_(fd) {}
  ~UniqueFd() { reset(); }

  UniqueFd(const UniqueFd &) = delete;
  UniqueFd & operator=(const UniqueFd &) = delete;

  int get() const noexcept { return fd_; }
  bool valid() const noexcept { return fd_ >= 0; }

  void reset(int new_fd = -1) noexcept
  {
    if (fd_ >= 0) {
      ::close(fd_);
    }
    fd_ = new_fd;
  }

private:
  int fd_;
};

}  // namespace olive_bridge
