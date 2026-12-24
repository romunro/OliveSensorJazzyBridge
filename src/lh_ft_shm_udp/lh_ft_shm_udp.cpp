// Read-only HRP-5P shm_iob -> UDP forwarder for LeftHandForceSensor (sensorId 3).
//
// Reads iob_mem->state.force[sensor_id][6] from the System V shared memory
// created by isri-aist/hrp5p-iob (ftok("/etc/hosts", 'b'), updated every 1 kHz
// IOnet cycle) using SHM_RDONLY so it cannot affect io_main, hrpEC, or mc_rtc.
//
// Sends fixed 64-byte little-endian UDP datagrams matching scripts/log_sensors.py
// WRENCH_UDP_STRUCT ("<QQ6d"):
//   uint64_t frame;
//   uint64_t timestamp_ns;  // CLOCK_MONOTONIC nanoseconds
//   double   wrench[6];     // Fx, Fy, Fz [N], Mx, My, Mz [Nm]
//
// Build standalone (using embedded isri-aist/hrp5p-iob/iob/HRP5P/memmap.h layout):
//   g++ -O2 -std=c++17 -pthread -o lh_ft_shm_udp src/lh_ft_shm_udp/lh_ft_shm_udp.cpp
// Or against a local hrp5p-iob memmap.h on the robot PC:
//   g++ -O2 -std=c++17 -pthread -DUSE_EXTERNAL_MEMMAP -I/path/to/hrp5p-iob/iob/HRP5P -o lh_ft_shm_udp src/lh_ft_shm_udp/lh_ft_shm_udp.cpp

#include <arpa/inet.h>
#include <netinet/in.h>
#include <pthread.h>
#include <sys/ipc.h>
#include <sys/shm.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <string>
#include <thread>

#ifdef USE_EXTERNAL_MEMMAP
#  include "memmap.h"
#else
// Matches isri-aist/hrp5p-iob/iob/HRP5P/memmap.h
#  define SHM_PATH "/etc/hosts"
#  define SHM_PROJ 'b'
#  define DOF 53
#  define G_SENSOR_NO 1
#  define GYRO_SENSOR_NO 1
#  define FORCE_SENSOR_NO 4
#  define MAX_ELMO_DRIVES 47
#  define BATTERY_NO 2

typedef struct
{
  char name[8];
  unsigned int angle;
  unsigned int auxAngle;
  unsigned int speed;
  unsigned short torque;
  unsigned short status;
  unsigned short din;
  unsigned short ad;
  unsigned char mode;
  unsigned int command_angle;
  unsigned short command_torque;
  unsigned short control;
  unsigned short dout;
  unsigned short temperature;
  unsigned short ad1;
} elmo_status;

typedef struct
{
  unsigned clear_alarm : 1;
  unsigned control_mode : 2;
  unsigned power : 1;
  unsigned servo : 1;
  unsigned pad : 3;
} joint_command;

typedef struct
{
  unsigned servo : 1;
  unsigned power : 1;
  unsigned calib_done : 1;
  unsigned reserve : 13;
  unsigned short alarm;
  unsigned short driverTemp;
  unsigned short motorTemp;
} joint_status;

typedef struct
{
  char name[25];
  double gearRatio;
  double torqueConst;
  double ulimit;
  double llimit;
  double climit;
  double ratedTorque;
  double rotorResistor;
} joint_param;

typedef struct
{
  double voltage;
  double current;
  double level;
  unsigned char status;
} battery_status;

typedef struct
{
  char slaveId[6];
  unsigned char type;
  unsigned char ret;
  unsigned short index;
  unsigned short subindex;
  unsigned char data[4];
} sdo_command;

typedef struct
{
  int lock_owner;
  unsigned long long frame;
  int size;
  int com_error;
  int show_statistics;
  struct
  {
    joint_command joint[DOF];
    double angle[DOF];
    double speed[DOF];
    double pgain[DOF];
    double dgain[DOF];
    double torque[DOF];
  } command;
  struct
  {
    joint_status joint[DOF];
    double angle[DOF];
    double auxAngle[DOF];
    double speed[DOF];
    double force[FORCE_SENSOR_NO][6];
#ifdef GYRO_SENSOR_NO
    double rate[GYRO_SENSOR_NO][3];
#endif
#ifdef G_SENSOR_NO
    double accel[G_SENSOR_NO][3];
#endif
    double torque[DOF];
#ifdef TEMP_SENSOR_NO
    double temp[TEMP_SENSOR_NO];
#endif
    battery_status battery[BATTERY_NO];
    elmo_status elmo[MAX_ELMO_DRIVES];
    double voltage;
    double current;
  } state;
  struct
  {
    double angle[DOF];
    double angle_2pi[DOF];
    double auxAngle[DOF];
    double limit[DOF];
#ifdef GYRO_SENSOR_NO
    double gyro[GYRO_SENSOR_NO][3];
#endif
#ifdef G_SENSOR_NO
    double accel[G_SENSOR_NO][3];
#endif
#ifdef FORCE_SENSOR_NO
    double force[FORCE_SENSOR_NO][6];
#endif
  } offset;
  joint_param param[DOF];
  sdo_command sdo;
  pthread_cond_t cond;
  pthread_mutex_t mutex;
} shm_iob;

#  define IOB_MEM_SIZE (sizeof(shm_iob))
#endif

namespace
{

struct __attribute__((packed)) WrenchUdpPacket
{
  uint64_t frame;
  uint64_t timestamp_ns;
  double wrench[6];
};
static_assert(sizeof(WrenchUdpPacket) == 64, "WrenchUdpPacket must be 64 bytes (<QQ6d)");

std::atomic<bool> g_stop{false};

void handle_signal(int /*sig*/)
{
  g_stop.store(true);
}

uint64_t mono_now_ns()
{
  return static_cast<uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::steady_clock::now().time_since_epoch())
          .count());
}

void print_usage(const char * prog)
{
  std::cout
      << "Usage: " << prog << " [options]\n"
      << "  --dest HOST:PORT   UDP destination (default: 127.0.0.1:50002)\n"
      << "  --sensor-id N      shm_iob force sensor index 0..3 (default: 3 = LeftHandForceSensor)\n"
      << "  --rate-hz N        Fixed-rate sampling Hz when using timer mode (default: 1000)\n"
      << "  --on-frame         Wait for shm_iob->frame changes instead of fixed-rate timer\n"
      << "  --poll-us N        Poll sleep in microseconds in --on-frame mode (default: 200)\n"
      << "  --stats-sec N      Stats print period in seconds, 0=off (default: 5)\n"
      << "  --check            Attach read-only, verify size, print one sample, and exit\n"
      << "  -h, --help         Show this help\n";
}

bool parse_dest(const std::string & spec, std::string & host, int & port)
{
  const auto pos = spec.rfind(':');
  if(pos == std::string::npos || pos == 0 || pos + 1 >= spec.size())
  {
    return false;
  }
  host = spec.substr(0, pos);
  port = std::atoi(spec.substr(pos + 1).c_str());
  return port > 0 && port <= 65535;
}

} // namespace

int main(int argc, char ** argv)
{
  std::string dest = "127.0.0.1:50002";
  int sensor_id = 3;
  int rate_hz = 1000;
  bool on_frame = false;
  int poll_us = 200;
  double stats_sec = 5.0;
  bool check_only = false;

  for(int i = 1; i < argc; ++i)
  {
    const std::string arg = argv[i];
    if(arg == "-h" || arg == "--help")
    {
      print_usage(argv[0]);
      return 0;
    }
    if(arg == "--check")
    {
      check_only = true;
    }
    else if(arg == "--on-frame")
    {
      on_frame = true;
    }
    else if(arg == "--dest" && i + 1 < argc)
    {
      dest = argv[++i];
    }
    else if(arg == "--sensor-id" && i + 1 < argc)
    {
      sensor_id = std::atoi(argv[++i]);
    }
    else if(arg == "--rate-hz" && i + 1 < argc)
    {
      rate_hz = std::atoi(argv[++i]);
    }
    else if(arg == "--poll-us" && i + 1 < argc)
    {
      poll_us = std::atoi(argv[++i]);
    }
    else if(arg == "--stats-sec" && i + 1 < argc)
    {
      stats_sec = std::atof(argv[++i]);
    }
    else
    {
      std::cerr << "Unknown or incomplete argument: " << arg << "\n";
      print_usage(argv[0]);
      return 1;
    }
  }

  if(sensor_id < 0 || sensor_id >= FORCE_SENSOR_NO)
  {
    std::cerr << "Error: --sensor-id must be in [0, " << (FORCE_SENSOR_NO - 1) << "]\n";
    return 1;
  }
  if(rate_hz < 1 || rate_hz > 10000)
  {
    std::cerr << "Error: --rate-hz must be in [1, 10000]\n";
    return 1;
  }
  if(poll_us < 10)
  {
    poll_us = 10;
  }

  std::string host;
  int port = 0;
  if(!parse_dest(dest, host, port))
  {
    std::cerr << "Error: invalid --dest '" << dest << "' (expected HOST:PORT)\n";
    return 1;
  }

  const key_t key = ftok(SHM_PATH, SHM_PROJ);
  if(key == -1)
  {
    std::cerr << "ftok(" << SHM_PATH << ", '" << SHM_PROJ << "') failed: " << std::strerror(errno) << "\n";
    return 1;
  }
  const int shmid = shmget(key, IOB_MEM_SIZE, 0666);
  if(shmid == -1)
  {
    std::cerr << "shmget failed (is io_main running on this host?): " << std::strerror(errno) << "\n";
    return 1;
  }
  const void * raw = shmat(shmid, nullptr, SHM_RDONLY);
  if(raw == reinterpret_cast<void *>(-1))
  {
    std::cerr << "shmat(SHM_RDONLY) failed: " << std::strerror(errno) << "\n";
    return 1;
  }
  const auto * iob = static_cast<const volatile shm_iob *>(raw);

  if(iob->size != static_cast<int>(IOB_MEM_SIZE))
  {
    std::cerr << "Error: shm_iob size mismatch (actual=" << iob->size
              << ", compiled=" << IOB_MEM_SIZE
              << "). Rebuild with -DUSE_EXTERNAL_MEMMAP -I<hrp5p-iob/iob/HRP5P>.\n";
    shmdt(raw);
    return 2;
  }

  if(check_only)
  {
    const unsigned long long f = iob->frame;
    std::cout << "shm_iob OK (size=" << iob->size << ", frame=" << f
              << ", sensor_id=" << sensor_id << "): "
              << "F=[" << iob->state.force[sensor_id][0] << ", "
              << iob->state.force[sensor_id][1] << ", "
              << iob->state.force[sensor_id][2] << "] N, "
              << "M=[" << iob->state.force[sensor_id][3] << ", "
              << iob->state.force[sensor_id][4] << ", "
              << iob->state.force[sensor_id][5] << "] Nm\n";
    shmdt(raw);
    return 0;
  }

  const int sock = socket(AF_INET, SOCK_DGRAM, 0);
  if(sock < 0)
  {
    std::cerr << "socket() failed: " << std::strerror(errno) << "\n";
    shmdt(raw);
    return 1;
  }
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(static_cast<uint16_t>(port));
  if(inet_pton(AF_INET, host.c_str(), &addr.sin_addr) != 1)
  {
    std::cerr << "inet_pton failed for host '" << host << "'\n";
    close(sock);
    shmdt(raw);
    return 1;
  }

  std::signal(SIGINT, handle_signal);
  std::signal(SIGTERM, handle_signal);

  if(on_frame)
  {
    std::cout << "[lh_ft_shm_udp] Forwarding shm_iob state.force[" << sensor_id << "] -> "
              << host << ":" << port << " (64-byte <QQ6d, SHM_RDONLY, mode=on-frame, poll=" << poll_us << " us)\n"
              << std::flush;
  }
  else
  {
    std::cout << "[lh_ft_shm_udp] Forwarding shm_iob state.force[" << sensor_id << "] -> "
              << host << ":" << port << " (64-byte <QQ6d, SHM_RDONLY, mode=timer, rate=" << rate_hz << " Hz)\n"
              << std::flush;
  }

  uint64_t last_frame = iob->frame;
  uint64_t seq = 0;
  uint64_t sent_win = 0;
  uint64_t changed_win = 0;
  uint64_t missed_win = 0;
  uint64_t sent_total = 0;
  double prev_w[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  bool have_prev_w = false;
  const auto period = std::chrono::nanoseconds(1000000000LL / rate_hz);
  auto next_tick = std::chrono::steady_clock::now();
  auto last_stats = next_tick;

  while(!g_stop.load())
  {
    uint64_t pkt_frame = 0;
    if(on_frame)
    {
      const uint64_t cur_frame = iob->frame;
      if(cur_frame == last_frame)
      {
        std::this_thread::sleep_for(std::chrono::microseconds(poll_us));
        continue;
      }
      if(cur_frame > last_frame + 1)
      {
        missed_win += (cur_frame - last_frame - 1);
      }
      last_frame = cur_frame;
      pkt_frame = cur_frame;
    }
    else
    {
      next_tick += period;
      std::this_thread::sleep_until(next_tick);
      const auto now = std::chrono::steady_clock::now();
      if(now > next_tick + period * 5)
      {
        next_tick = now;
      }
      pkt_frame = ++seq;
    }

    WrenchUdpPacket pkt{};
    pkt.frame = pkt_frame;
    pkt.timestamp_ns = mono_now_ns();
    bool changed = false;
    for(int j = 0; j < 6; ++j)
    {
      pkt.wrench[j] = iob->state.force[sensor_id][j];
      if(!have_prev_w || pkt.wrench[j] != prev_w[j])
      {
        changed = true;
      }
      prev_w[j] = pkt.wrench[j];
    }
    have_prev_w = true;
    if(changed)
    {
      ++changed_win;
    }

    (void)sendto(sock, &pkt, sizeof(pkt), 0, reinterpret_cast<const sockaddr *>(&addr), sizeof(addr));
    ++sent_win;
    ++sent_total;

    if(stats_sec > 0.0)
    {
      const auto now = std::chrono::steady_clock::now();
      const double dt = std::chrono::duration<double>(now - last_stats).count();
      if(dt >= stats_sec)
      {
        const double rate = static_cast<double>(sent_win) / dt;
        const double unique_rate = static_cast<double>(changed_win) / dt;
        std::cout << "[lh_ft_shm_udp] rate=" << rate << " Hz | unique_hz=" << unique_rate
                  << " Hz | total=" << sent_total << " | missed_frames=" << missed_win << "\n"
                  << std::flush;
        sent_win = 0;
        changed_win = 0;
        missed_win = 0;
        last_stats = now;
      }
    }
  }

  close(sock);
  shmdt(raw);
  std::cout << "[lh_ft_shm_udp] Stopped (total sent: " << sent_total << ")\n";
  return 0;
}
