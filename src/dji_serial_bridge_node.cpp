// Copyright 2026 Thornbots
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// dji_serial_bridge_node.cpp
//
// ROS 2 node that bridges the Jetson-side DJI-framed UART protocol (MCB)
// with ROS topics, handling all seven message types defined in
// dji_protocol.hpp. Topics live in the node's private namespace
// (e.g. ~/nav_goal), so remap them in a launch file as needed.
// Parameters are in config/dji_bridge_params.yaml.
// see UART_PROTOCOL.md for the wire formats, README.md for parameters
#include <fcntl.h>
#include <poll.h>
#include <sys/stat.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cinttypes>
#include <cstdlib>
#include <cstring>
#include <chrono>
#include <deque>
#include <map>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <tuple>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <diagnostic_updater/diagnostic_updater.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <std_msgs/msg/header.hpp>

#include "dji_serial_bridge/msg/sim_frame_metadata.hpp"
#include "dji_serial_bridge/msg/sim_frame_ack.hpp"
#include "dji_serial_bridge/msg/cv_target.hpp"
#include "dji_serial_bridge/msg/target_state.hpp"
#include "dji_serial_bridge/msg/ping.hpp"
#include "dji_serial_bridge/msg/debug_blob.hpp"
#include "dji_serial_bridge/msg/robot_pose.hpp"
#include "dji_serial_bridge/msg/ref_sys_status.hpp"

#include "dji_serial_bridge/dji_protocol.hpp"
#include "dji_serial_bridge/crc_dji.hpp"
#include "dji_serial_bridge/cv_target_freshness.hpp"
#include "dji_serial_bridge/target_state_wire.hpp"
#include "dji_serial_bridge/tx_watchdog.hpp"

#ifdef __APPLE__
// macOS's termios.h stops at B230400, and its speed_t is the rate itself.
#define B460800 460800
#define B921600 921600
#define B2000000 2000000
#define B4000000 4000000
#endif

// ─────────────────────────────────────────────────────────────────────────────
// Helper: map an integer baud rate to a POSIX speed_t constant
// ─────────────────────────────────────────────────────────────────────────────
static speed_t baud_to_speed(int baud)
{
  switch (baud) {
    case 9600:
      return B9600;
    case 19200:
      return B19200;
    case 38400:
      return B38400;
    case 57600:
      return B57600;
    case 115200:
      return B115200;
    case 230400:
      return B230400;
    case 460800:
      return B460800;
    case 921600:
      return B921600;
    case 2000000:
      return B2000000;
    case 4000000:
      return B4000000;
    default:
      RCLCPP_WARN(rclcpp::get_logger("dji_serial_bridge"),
                    "Unsupported baudrate %d, falling back to 921600. A wrong "
                    "line speed shows up as CRC/framing errors, not as a port "
                    "error, so check this first if frames won't decode.",
                    baud);
      return B921600;
  }
}

// ─────────────────────────────────────────────────────────────────────────────

class DjiSerialBridge : public rclcpp::Node
{
public:
  explicit DjiSerialBridge(const rclcpp::NodeOptions & options)
  : rclcpp::Node("dji_serial_bridge", options)
  {
    // ── Parameters ────────────────────────────────────────────────────────
    declare_parameter<std::string>("device", "/dev/ttyTHS1");
    declare_parameter<int>("baudrate", 115200);
    declare_parameter<int>("read_poll_ms", 10);
    declare_parameter<bool>("enforce_crc", true);
    declare_parameter<int>("diag_interval_s", 5);
    declare_parameter<bool>("debug_log", true);
    declare_parameter<bool>("sim_frame_metadata", false);
    declare_parameter<int>("sim_frame_timeout_ms", 1000);
    declare_parameter<bool>("sim_tx_queue", false);
    coordinated_ = get_parameter("sim_frame_metadata").as_bool();
    timeout_ms_ = get_parameter("sim_frame_timeout_ms").as_int();
    if (coordinated_ && (!get_parameter("use_sim_time").as_bool() ||
      !get_parameter("enforce_crc").as_bool() || timeout_ms_ <= 0))
    {
      throw std::invalid_argument(
        "sim_frame_metadata requires use_sim_time, CRC and positive timeout");
    }

    const auto device = get_parameter("device").as_string();
    const auto baudrate = get_parameter("baudrate").as_int();
    // 8N1: 10 bits on the wire per byte.
    byte_wire_ns_ = 10 * 1000000000LL / std::max<int64_t>(baudrate, 1);
    device_ = device;
    baudrate_ = static_cast<int>(baudrate);
    tx_watchdog_ = dji_bridge::TxWatchdog(byte_wire_ns_);
    const auto poll_ms = static_cast<int>(get_parameter("read_poll_ms").as_int());
    enforce_crc_ = get_parameter("enforce_crc").as_bool();
    debug_log_ = get_parameter("debug_log").as_bool();
    const auto diag_s = get_parameter("diag_interval_s").as_int();
    if (diag_s < 0) {
      throw std::invalid_argument("diag_interval_s must be nonnegative (0 disables)");
    }

    // ── Pre-open device diagnostics ───────────────────────────────────────
    struct stat sb{};
    if (::stat(device.c_str(), &sb) != 0) {
      RCLCPP_FATAL(get_logger(),
                         "Device '%s' does not exist or cannot be stat'd: %s",
                         device.c_str(), strerror(errno));
      throw std::runtime_error("Serial device not found: " + device);
    }
    // Check it's a character device
    if (!S_ISCHR(sb.st_mode)) {
      RCLCPP_FATAL(get_logger(),
                         "Path '%s' exists but is NOT a character device (mode=0%o)",
                         device.c_str(), sb.st_mode);
      throw std::runtime_error("Not a character device: " + device);
    }
    // Warn if we don't have read+write permission
    if (::access(device.c_str(), R_OK | W_OK) != 0) {
      RCLCPP_WARN(get_logger(),
                        "Permission check on '%s' failed: %s  "
                        "(try: sudo chmod a+rw %s  OR  sudo usermod -aG dialout $USER)",
                        device.c_str(), strerror(errno), device.c_str());
    } else {
      RCLCPP_INFO(get_logger(),
                        "Device '%s' exists and is readable/writable", device.c_str());
    }

    // ── Serial port ───────────────────────────────────────────────────────
    serial_fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (serial_fd_ < 0) {
      throw std::runtime_error(
                "DjiSerialBridge: failed to open " + device + ": " + strerror(errno));
    }
    RCLCPP_INFO(get_logger(),
                    "Serial port '%s' opened (fd=%d)", device.c_str(), serial_fd_);

    if (!configure_serial(serial_fd_, static_cast<int>(baudrate))) {
      ::close(serial_fd_);
      throw std::runtime_error(
                "DjiSerialBridge: failed to configure serial port " + device);
    }
    RCLCPP_INFO(get_logger(),
                    "Serial port configured: %ld baud, 8N1, no flow control, raw mode",
                    baudrate);
    // Keep O_NONBLOCK: a validated decision must never wait in a blocking write.
    // poll() handles receive readiness; see UART_PROTOCOL.md#jetson--mcb-freshness.

    // ── Publishers  (MCB → Jetson) ────────────────────────────────────────
    pose_pub_ = create_publisher<dji_serial_bridge::msg::RobotPose>(
            "~/pose", rclcpp::SensorDataQoS());
    ref_sys_pub_ = create_publisher<dji_serial_bridge::msg::RefSysStatus>(
            "~/ref_sys", rclcpp::SensorDataQoS());
    debug_pub_ = create_publisher<dji_serial_bridge::msg::DebugBlob>(
            "~/debug", rclcpp::SensorDataQoS());
    ping_pub_ = create_publisher<dji_serial_bridge::msg::Ping>("~/ping_from_mcb", 10);

    RCLCPP_INFO(get_logger(),
                    "Publishers ready:  ~/pose  ~/ref_sys  ~/ping_from_mcb  ~/debug");

    if (coordinated_) {
      parameter_guard_ = add_on_set_parameters_callback(
        [](const std::vector<rclcpp::Parameter> & params) {
          rcl_interfaces::msg::SetParametersResult result;
          result.successful = true;
          for (const auto & param : params) {
            if (param.get_name() == "use_sim_time" && !param.as_bool()) {
              result.successful = false;
              result.reason = "coordinated input requires simulation time";
            }
          }
          return result;
        });
      ack_pub_ = create_publisher<dji_serial_bridge::msg::SimFrameAck>("~/sim_frame_ack", 32);
      // One Header per outgoing frame decision, sent or dropped, for the lockstep chains.
      for (const char * name : {"nav_goal", "cv_target", "target_state", "relocalize", "ping"}) {
        tx_ack_pubs_[name] = create_publisher<std_msgs::msg::Header>(
          std::string("~/tx_ack/") + name, rclcpp::QoS(100).reliable());
      }
      tx_queue_ = get_parameter("sim_tx_queue").as_bool();
      if (tx_queue_) {
        flushed_pub_ = create_publisher<std_msgs::msg::Header>(
          "~/sim_tx_flushed", rclcpp::QoS(100).reliable());
        flush_sub_ = create_subscription<std_msgs::msg::Header>(
          "~/sim_tx_flush", rclcpp::QoS(100).reliable(),
          [this](std_msgs::msg::Header::ConstSharedPtr msg) {flush_tx(*msg);});
      }
      ready_pub_ = create_publisher<std_msgs::msg::Header>(
        "~/sim_clock_ready", rclcpp::QoS(1).reliable().transient_local());
      observed_clock_pub_ = create_publisher<std_msgs::msg::Header>(
        "~/sim_clock_observed", rclcpp::QoS(1).reliable().transient_local());
      metadata_sub_ = create_subscription<dji_serial_bridge::msg::SimFrameMetadata>(
        "~/sim_frame_metadata", 32,
        [this](dji_serial_bridge::msg::SimFrameMetadata::SharedPtr msg) {
          std::lock_guard<std::mutex> lock(coord_mutex_);
          if (coord_failed_) {return;}
          if (msg->frame_id == 0 || msg->frame_id <= last_identity_ ||
          msg->header.stamp.sec < 0 || msg->header.stamp.nanosec >= 1000000000u ||
          msg->delivery_time.sec < 0 || msg->delivery_time.nanosec >= 1000000000u ||
          rclcpp::Time(msg->delivery_time).nanoseconds() <
          rclcpp::Time(msg->header.stamp).nanoseconds() ||
          msg->frame.size() < 9 || msg->frame.size() > 137 || metadata_.size() >= 32)
          {
            fail_coord(msg->frame_id, "invalid, out-of-order or overflowing metadata");
            return;
          }
          last_identity_ = msg->frame_id;
          metadata_.push_back({*msg, std::chrono::steady_clock::now()});
          match_frames();
        });
      rclcpp::SubscriptionOptions clock_options;
      clock_options.event_callbacks.matched_callback = [this](rclcpp::MatchedInfo & info) {
          std::lock_guard<std::mutex> lock(coord_mutex_);
          if (info.current_count > 0 && coord_clock_ns_ == 0 && !coord_failed_) {
            ready_pub_->publish(std_msgs::msg::Header{});
          }
        };
      coord_clock_sub_ = create_subscription<rosgraph_msgs::msg::Clock>(
        "/clock", rclcpp::ClockQoS(), [this](rosgraph_msgs::msg::Clock::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> lock(coord_mutex_);
          if (coord_failed_) {return;}
          const auto & stamp = msg->clock;
          if (stamp.sec < 0 || stamp.nanosec >= 1000000000u) {
            fail_coord(0, "invalid ROS clock");
            return;
          }
          const auto observed = rclcpp::Time(stamp, RCL_ROS_TIME).nanoseconds();
          if (observed < coord_clock_ns_) {
            fail_coord(0, "ROS clock moved backwards");
            return;
          }
          coord_clock_ns_ = observed;
          std_msgs::msg::Header observation;
          observation.stamp = stamp;
          observed_clock_pub_->publish(observation);
          if (observed > 0) {
            std_msgs::msg::Header ready;
            ready.stamp = stamp;
            ready_pub_->publish(ready);
          }
          match_frames();
        }, clock_options);
      coord_timer_ = create_wall_timer(std::chrono::milliseconds(10), [this]() {
            std::lock_guard<std::mutex> lock(coord_mutex_);
            if (coord_failed_) {return;}
            const auto deadline = std::chrono::steady_clock::now() -
            std::chrono::milliseconds(timeout_ms_);
            if (!metadata_.empty() && metadata_.front().second <= deadline) {
              fail_coord(metadata_.front().first.frame_id, "serial frame timeout");
            } else if (!frames_.empty() && frames_.front().second <= deadline) {
              fail_coord(0, "metadata timeout");
            }
        });
    }

    // ── Subscribers (Jetson → MCB) ────────────────────────────────────────
    using std::placeholders::_1;

    nav_goal_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
            "~/nav_goal", 10,
            std::bind(&DjiSerialBridge::nav_goal_callback, this, _1));

    cv_target_sub_ = create_subscription<dji_serial_bridge::msg::CVTarget>(
            "~/cv_target", rclcpp::SensorDataQoS(),
            std::bind(&DjiSerialBridge::cv_target_callback, this, _1));

    target_state_sub_ = create_subscription<dji_serial_bridge::msg::TargetState>(
            "~/target_state", rclcpp::SensorDataQoS(),
            std::bind(&DjiSerialBridge::target_state_callback, this, _1));

    relocalize_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
            "~/relocalize", 10,
            std::bind(&DjiSerialBridge::relocalize_callback, this, _1));

    ping_sub_ = create_subscription<dji_serial_bridge::msg::Ping>(
            "~/ping_to_mcb", 10,
            std::bind(&DjiSerialBridge::ping_callback, this, _1));

    RCLCPP_INFO(get_logger(),
                    "Subscribers ready: ~/nav_goal  ~/cv_target  ~/target_state  ~/relocalize  "
                    "~/ping_to_mcb");

    // ── Diagnostic timer ──────────────────────────────────────────────────
    // Fires every diag_interval_s seconds and prints a stats summary so you
    // can see at a glance whether bytes / frames are actually flowing.
    if (diag_s > 0) {
      diag_timer_ = create_wall_timer(
        std::chrono::seconds(diag_s),
        std::bind(&DjiSerialBridge::print_diagnostics, this));
      RCLCPP_INFO(get_logger(), "Diagnostic summary every %ld s", diag_s);
    } else {
      RCLCPP_INFO(get_logger(), "Diagnostic summary disabled");
    }

    updater_ = std::make_unique<diagnostic_updater::Updater>(this);
    updater_->setHardwareID(device);
    updater_->add("Serial link", this, &DjiSerialBridge::diagnose);

    // ── Read thread ───────────────────────────────────────────────────────
    running_.store(true);
    read_thread_ = std::thread(&DjiSerialBridge::read_loop, this, poll_ms);

    RCLCPP_INFO(get_logger(),
                    "═══════════════════════════════════════════════════════════\n"
                    "  MCB serial bridge READY\n"
                    "  device=%s  baud=%ld  enforce_crc=%s  poll_ms=%d\n"
                    "═══════════════════════════════════════════════════════════",
                    device.c_str(), baudrate,
                    enforce_crc_ ? "true" : "false",
                    poll_ms);
  }

  ~DjiSerialBridge() override
  {
    running_.store(false);
    if (read_thread_.joinable()) {
      read_thread_.join();
    }
    if (serial_fd_ >= 0) {
      ::close(serial_fd_);
    }
  }

private:
  // ═══════════════════════════════════════════════════════════════════════
  // Diagnostic stats
  // ═══════════════════════════════════════════════════════════════════════

  // All counters are relaxed-atomic so the read thread can increment them
  // without acquiring the write mutex, and the timer can read them safely.
  std::atomic<uint64_t> bytes_rx_{0};
  std::atomic<uint64_t> frames_rx_{0};
  std::atomic<uint64_t> crc8_errors_{0};
  std::atomic<uint64_t> crc16_errors_{0};
  std::atomic<uint64_t> debug_msgs_pub_{0};
  std::atomic<uint64_t> pose_msgs_pub_{0};
  std::atomic<uint64_t> ref_sys_msgs_pub_{0};
  std::atomic<uint64_t> nav_goal_msgs_tx_{0};
  std::atomic<uint64_t> cv_target_msgs_tx_{0};
  std::atomic<uint64_t> target_state_msgs_tx_{0};
  std::atomic<uint64_t> relocalize_msgs_tx_{0};
  std::atomic<uint64_t> ping_msgs_pub_{0};
  std::atomic<uint64_t> ping_msgs_tx_{0};
  std::atomic<uint64_t> tx_short_writes_{0};
  std::atomic<uint64_t> tx_reopens_{0};
  std::atomic<bool> tx_dead_{false};
  // Last raw-aim POSE x/y, cached so relocalize_callback can log it beside
  // the navigation fix (different frames once a navigation offset exists).
  // Written on the serial read thread, read on the executor thread: atomic.
  std::atomic<float> last_pose_x_{0.0f};
  std::atomic<float> last_pose_y_{0.0f};
  std::atomic<bool> have_pose_{false};
  // Last odom_status byte seen, so handle_pose logs transitions, not every frame.
  std::atomic<uint8_t> last_odom_status_{0};
  // Consecutive poll() calls that returned 0 (no data).
  // Resets to 0 the moment any byte arrives.
  std::atomic<uint64_t> silent_polls_{0};
  // Wire time of one byte at the configured baud; see frame_stamp().
  int64_t byte_wire_ns_{0};

  rclcpp::Clock log_clock_{RCL_STEADY_TIME};
  std::unique_ptr<diagnostic_updater::Updater> updater_;
  uint64_t previous_bytes_{0}, previous_frames_{0}, previous_crc_{0};

  void diagnose(diagnostic_updater::DiagnosticStatusWrapper & status)
  {
    using Status = diagnostic_msgs::msg::DiagnosticStatus;
    const auto bytes = bytes_rx_.load();
    const auto frames = frames_rx_.load();
    const auto crc = crc8_errors_.load() + crc16_errors_.load();
    if (coord_failed_.load()) {
      status.summary(Status::ERROR, "Simulation frame coordination failed");
    } else if (bytes == previous_bytes_) {
      status.summary(Status::ERROR, "No bytes received in interval");
    } else if (frames == previous_frames_) {
      status.summary(Status::ERROR, "Bytes received but no valid frames in interval");
    } else if (tx_dead_.load()) {
      status.summary(Status::ERROR, "UART TX not draining");
    } else if (crc > previous_crc_) {
      status.summary(Status::WARN, "CRC failures increased in interval");
    } else {
      status.summary(Status::OK, "Serial frames arriving");
    }
    status.add("bytes_rx", bytes);
    status.add("frames_rx", frames);
    status.add("crc8_errors", crc8_errors_.load());
    status.add("crc16_errors", crc16_errors_.load());
    status.add("debug_msgs_pub", debug_msgs_pub_.load());
    status.add("pose_msgs_pub", pose_msgs_pub_.load());
    status.add("ref_sys_msgs_pub", ref_sys_msgs_pub_.load());
    status.add("ping_msgs_pub", ping_msgs_pub_.load());
    status.add("nav_goal_msgs_tx", nav_goal_msgs_tx_.load());
    status.add("cv_target_msgs_tx", cv_target_msgs_tx_.load());
    status.add("target_state_msgs_tx", target_state_msgs_tx_.load());
    status.add("relocalize_msgs_tx", relocalize_msgs_tx_.load());
    status.add("ping_msgs_tx", ping_msgs_tx_.load());
    status.add("tx_short_writes", tx_short_writes_.load());
    status.add("tx_reopens", tx_reopens_.load());
    status.add("silent_polls", silent_polls_.load());
    previous_bytes_ = bytes;
    previous_frames_ = frames;
    previous_crc_ = crc;
  }

  void print_diagnostics()
  {
    const uint64_t brx = bytes_rx_.load(std::memory_order_relaxed);
    const uint64_t frx = frames_rx_.load(std::memory_order_relaxed);
    const uint64_t c8 = crc8_errors_.load(std::memory_order_relaxed);
    const uint64_t c16 = crc16_errors_.load(std::memory_order_relaxed);
    const uint64_t debug = debug_msgs_pub_.load(std::memory_order_relaxed);
    const uint64_t pose = pose_msgs_pub_.load(std::memory_order_relaxed);
    const uint64_t ref = ref_sys_msgs_pub_.load(std::memory_order_relaxed);
    const uint64_t ng = nav_goal_msgs_tx_.load(std::memory_order_relaxed);
    const uint64_t cv = cv_target_msgs_tx_.load(std::memory_order_relaxed);
    const uint64_t ts = target_state_msgs_tx_.load(std::memory_order_relaxed);
    const uint64_t rl = relocalize_msgs_tx_.load(std::memory_order_relaxed);
    const uint64_t ppub = ping_msgs_pub_.load(std::memory_order_relaxed);
    const uint64_t ptx = ping_msgs_tx_.load(std::memory_order_relaxed);
    const uint64_t sil = silent_polls_.load(std::memory_order_relaxed);

    // Pick a severity level depending on whether anything is flowing
    if (brx == 0 && frames_rx_.load() == 0) {
      RCLCPP_WARN(get_logger(),
                        "── DIAG ─────────────────────────────────────────────────\n"
                        "  ⚠  NO BYTES RECEIVED YET from MCB!\n"
                        "     Check: cable connected? MCB powered? baud rate matches?\n"
                        "     silent_polls=%lu  (each poll_ms timeout = no data arriving)\n"
                        "  RX  bytes=0  frames=0  crc8_err=0  crc16_err=0\n"
                        "  PUB pose=0  ref_sys=0  ping=0  debug=0\n"
                        "  TX  nav_goal=%lu  cv_target=%lu  target_state=%lu  relocalize=%lu\n"
                        "      ping=%lu\n"
                        "─────────────────────────────────────────────────────────",
                        sil, ng, cv, ts, rl, ptx);
    } else if (frx == 0 && brx > 0) {
      RCLCPP_WARN(get_logger(),
                        "── DIAG ─────────────────────────────────────────────────\n"
                        "  ⚠  BYTES arriving (%lu) but ZERO valid frames decoded!\n"
                        "     Check: baud rate, frame head (0xA5), CRC settings\n"
                        "     crc8_err=%lu  crc16_err=%lu\n"
                        "  RX  bytes=%lu  frames=0\n"
                        "  PUB pose=0  ref_sys=0  ping=0  debug=0\n"
                        "  TX  nav_goal=%lu  cv_target=%lu  target_state=%lu  relocalize=%lu\n"
                        "      ping=%lu\n"
                        "─────────────────────────────────────────────────────────",
                        brx, c8, c16, brx, ng, cv, ts, rl, ptx);
    } else {
      RCLCPP_INFO(get_logger(),
                        "── DIAG ─────────────────────────────────────────────────\n"
                        "  ✓ RX  bytes=%lu  frames=%lu  crc8_err=%lu  crc16_err=%lu\n"
                        "  ✓ PUB pose=%lu  ref_sys=%lu  ping=%lu  debug=%lu\n"
                        "    TX  nav_goal=%lu  cv_target=%lu  target_state=%lu  relocalize=%lu\n"
                        "        ping=%lu\n"
                        "─────────────────────────────────────────────────────────",
                        brx, frx, c8, c16, pose, ref, ppub, debug, ng, cv, ts, rl, ptx);
    }
  }

  // ═══════════════════════════════════════════════════════════════════════
  // Serial port helpers
  // ═══════════════════════════════════════════════════════════════════════

  bool configure_serial(int fd, int baudrate_hz)
  {
    struct termios tty;
    if (tcgetattr(fd, &tty) != 0) {
      RCLCPP_ERROR(get_logger(), "tcgetattr failed: %s", strerror(errno));
      return false;
    }

    speed_t speed = baud_to_speed(baudrate_hz);
    cfmakeraw(&tty);
    cfsetospeed(&tty, speed);
    cfsetispeed(&tty, speed);

    tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;
    tty.c_iflag &= ~IGNBRK;
    tty.c_lflag = 0;
    tty.c_oflag = 0;
    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 5;
    tty.c_iflag &= ~(IXON | IXOFF | IXANY);
    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~(PARENB | PARODD);
    tty.c_cflag &= ~CSTOPB;
    tty.c_cflag &= ~CRTSCTS;

    if (tcsetattr(fd, TCSANOW, &tty) != 0) {
      RCLCPP_ERROR(get_logger(), "tcsetattr failed: %s", strerror(errno));
      return false;
    }

    // Flush Tegra UART hardware FIFO after config — prevents stale DMA
    // bytes from before baud rate was set corrupting the first frame.
    tcflush(fd, TCIOFLUSH);
    return true;
  }

  static int64_t steady_ns()
  {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  // Read thread only: give up a port that reported an error or hangup. service_tx()
  // reopens it with the watchdog's backoff.
  void close_failed_port()
  {
    int old_fd;
    {
      std::lock_guard<std::mutex> lock(write_mutex_);
      old_fd = serial_fd_;
      serial_fd_ = -1;
    }
    tcflush(old_fd, TCOFLUSH);
    ::close(old_fd);
  }

  // Read thread only, which alone replaces serial_fd_. Writers see -1 and drop
  // their frame while the port is closed, so close/open never block them.
  // Returns true if the port was closed or reopened.
  bool service_tx()
  {
    // Coordinated simulation drains the PTY only at its own steps.
    if (coordinated_) {return false;}
    const int64_t now_ns = steady_ns();
    if (now_ns < next_tx_check_ns_) {return false;}
    next_tx_check_ns_ = now_ns + 50000000LL;

    int old_fd = -1;
    int pending = -1;
    int64_t stalled_ns = 0;
    {
      std::lock_guard<std::mutex> lock(write_mutex_);
      if (serial_fd_ < 0) {
        if (!tx_watchdog_.retry_due(now_ns)) {return false;}
      } else {
        if (::ioctl(serial_fd_, TIOCOUTQ, &pending) != 0) {pending = -1;}
        const bool reopen = tx_watchdog_.poll(pending, now_ns);
        const bool was_dead = tx_dead_.exchange(tx_watchdog_.dead());
        if (was_dead && !tx_watchdog_.dead()) {
          RCLCPP_INFO(get_logger(), "UART TX is accepting and draining bytes again");
        }
        if (!reopen) {return false;}
        stalled_ns = tx_watchdog_.stalled_ns();
        old_fd = serial_fd_;
        serial_fd_ = -1;
      }
    }
    if (old_fd >= 0) {
      RCLCPP_ERROR(get_logger(),
        "UART TX dead on '%s': no byte drained for %.1f s (queued=%d B, short writes=%" PRIu64
        ", reopen attempts=%" PRIu64 "); reopening the port",
        device_.c_str(), static_cast<double>(stalled_ns) * 1e-9, pending,
        tx_short_writes_.load(), tx_reopens_.load());
      // Without this, close() waits up to 30 s for the stuck output to drain.
      tcflush(old_fd, TCOFLUSH);
      ::close(old_fd);
    }
    int fd = ::open(device_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
      RCLCPP_ERROR(get_logger(), "Reopening '%s' failed: %s", device_.c_str(), strerror(errno));
    } else if (!configure_serial(fd, baudrate_)) {
      ::close(fd);
      fd = -1;
    }
    const uint64_t attempts = ++tx_reopens_;
    {
      std::lock_guard<std::mutex> lock(write_mutex_);
      serial_fd_ = fd;
      tx_watchdog_.on_reopen(steady_ns());
    }
    if (fd >= 0) {
      RCLCPP_WARN(get_logger(), "Serial port '%s' reopened (attempt %" PRIu64 ")",
        device_.c_str(), attempts);
    }
    return true;
  }

  // ═══════════════════════════════════════════════════════════════════════
  // Write path — called from subscriber callbacks (executor thread)
  // ═══════════════════════════════════════════════════════════════════════

  // Coordinated simulation with `sim_tx_queue`: frames wait here until the coordinator's
  // flush for a hold, then go out sorted by (type, stamp, arrival) and gated on the hold
  // time, so neither which producer won a race nor a clock this process has not received
  // yet decides what reaches the PTY, or its order. Otherwise a frame goes out at once.
  struct PendingTx
  {
    McbMsgType type;
    std::vector<uint8_t> payload;
    bool has_decision, has_detection;
    builtin_interfaces::msg::Time decision, detection;
    uint64_t arrival;
  };

  bool send_frame(
    McbMsgType msg_type,
    const uint8_t *payload,
    uint16_t payload_len,
    const builtin_interfaces::msg::Time * decision_stamp = nullptr,
    const builtin_interfaces::msg::Time * detection_stamp = nullptr)
  {
    if (coordinated_ && tx_queue_) {
      PendingTx item{msg_type, std::vector<uint8_t>(payload, payload + payload_len),
        decision_stamp != nullptr, detection_stamp != nullptr, {}, {}, 0};
      if (decision_stamp) {item.decision = *decision_stamp;}
      if (detection_stamp) {item.detection = *detection_stamp;}
      std::lock_guard<std::mutex> lock(tx_queue_mutex_);
      item.arrival = tx_arrivals_++;
      tx_pending_.push_back(std::move(item));
      return true;
    }
    return emit_frame(msg_type, payload, payload_len, decision_stamp, detection_stamp,
      -1);
  }

  void flush_tx(const std_msgs::msg::Header & flush)
  {
    std::vector<PendingTx> batch;
    {
      std::lock_guard<std::mutex> lock(tx_queue_mutex_);
      batch.swap(tx_pending_);
    }
    std::sort(batch.begin(), batch.end(), [](const PendingTx & a, const PendingTx & b) {
        const auto key = [](const PendingTx & x) {
          return std::make_tuple(
            static_cast<int>(x.type), x.has_decision ? rclcpp::Time(x.decision).nanoseconds() : 0,
            x.arrival);
        };
        return key(a) < key(b);
      });
    const int64_t at = rclcpp::Time(flush.stamp).nanoseconds();
    for (const auto & item : batch) {
      emit_frame(item.type, item.payload.data(), static_cast<uint16_t>(item.payload.size()),
        item.has_decision ? &item.decision : nullptr,
        item.has_detection ? &item.detection : nullptr, at);
    }
    flushed_pub_->publish(flush);
  }

  // A negative time samples the clock under the write lock; flushes carry their hold time.
  bool emit_frame(
    McbMsgType msg_type,
    const uint8_t *payload,
    uint16_t payload_len,
    const builtin_interfaces::msg::Time * decision_stamp,
    const builtin_interfaces::msg::Time * detection_stamp,
    int64_t now_ns)
  {
    std::lock_guard<std::mutex> lock(write_mutex_);
    if (serial_fd_ < 0) {return false;}  // service_tx() is reopening the port
    if (now_ns < 0) {now_ns = now().nanoseconds();}
    FrameHeader hdr{};
    hdr.head = FRAME_HEAD;
    hdr.dataLength = payload_len;
    hdr.seq = tx_seq_++;
    hdr.crc8 = 0;
    hdr.crc8 = calculateCRC8(
            reinterpret_cast<const uint8_t *>(&hdr), CRC8_COVERAGE);
    hdr.msgType = static_cast<uint16_t>(msg_type);

    std::vector<uint8_t> frame;
    frame.reserve(sizeof(FrameHeader) + payload_len + 2u);
    const uint8_t *hdr_bytes = reinterpret_cast<const uint8_t *>(&hdr);
    frame.insert(frame.end(), hdr_bytes, hdr_bytes + sizeof(FrameHeader));
    frame.insert(frame.end(), payload, payload + payload_len);

    uint16_t crc16 = calculateCRC16(frame.data(), frame.size());
    frame.push_back(static_cast<uint8_t>(crc16 & 0xFF));
    frame.push_back(static_cast<uint8_t>((crc16 >> 8) & 0xFF));

    if (msg_type == McbMsgType::CV_TARGET || msg_type == McbMsgType::TARGET_STATE) {
      // No software TX backlog may sit ahead of a stamped wire decision.
      // Coordinated simulation models that backlog on the simulation clock
      // (the relay drains the PTY only at its own steps, so TIOCOUTQ would
      // reflect scheduling, not the 8N1 wire).
      bool ok = decision_stamp != nullptr;
      if (ok && coordinated_) {
        ok = now_ns >= tx_wire_free_ns_;
      } else if (ok) {
        int pending = 0;
        ok = ::ioctl(serial_fd_, TIOCOUTQ, &pending) == 0 && pending == 0;
      }
      if (ok) {
        // One clock value serves the freshness gate and both wire ages.
        int64_t state_age_ns = 0;
        int64_t detection_age_ns = 0;
        ok = dji_bridge::stamp_age_ns(
          decision_stamp->sec, decision_stamp->nanosec, now_ns, &state_age_ns) &&
          state_age_ns < 200000000LL;
        if (ok && msg_type == McbMsgType::TARGET_STATE) {
          ok = payload_len == sizeof(TargetStatePayload);
          const bool clear = ok && (payload[offsetof(TargetStatePayload, flags)] & 0x04) != 0;
          ok = ok && (clear || (detection_stamp != nullptr && dji_bridge::stamp_age_ns(
            detection_stamp->sec, detection_stamp->nanosec, now_ns, &detection_age_ns)));
          if (ok) {
            const uint16_t ages[2] = {
              dji_bridge::age_ms_saturated(state_age_ns),
              dji_bridge::age_ms_saturated(detection_age_ns)};
            std::memcpy(frame.data() + sizeof(FrameHeader) +
              offsetof(TargetStatePayload, state_age_ms), ages, sizeof(ages));
            crc16 = calculateCRC16(frame.data(), frame.size() - 2u);
            frame[frame.size() - 2u] = static_cast<uint8_t>(crc16 & 0xFF);
            frame[frame.size() - 1u] = static_cast<uint8_t>((crc16 >> 8) & 0xFF);
          }
        }
      }
      if (!ok) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
          "Dropping expired/invalid CV_TARGET/TARGET_STATE or busy/unavailable serial TX queue");
        return false;
      }
    }
    ssize_t written = ::write(serial_fd_, frame.data(), frame.size());
    const int write_errno = errno;
    const bool complete = written == static_cast<ssize_t>(frame.size());
    if (written >= 0 || write_errno == EAGAIN) {
      tx_watchdog_.on_write(written > 0 ? static_cast<size_t>(written) : 0, complete, steady_ns());
    }
    if (!complete) {
      // Never retried: a partial frame's CRC fails at the MCB, which resyncs.
      ++tx_short_writes_;
      RCLCPP_ERROR_THROTTLE(get_logger(), log_clock_, 1000,
        "send_frame: short write for msg_type=%u (%zd/%zu): %s (%" PRIu64 " total)",
        static_cast<unsigned>(msg_type), written, frame.size(),
        written < 0 ? strerror(write_errno) : "output queue full", tx_short_writes_.load());
      return false;
    }
    if (coordinated_) {
      // The wire is busy until this frame's last byte has been sent.
      tx_wire_free_ns_ = std::max(tx_wire_free_ns_, now_ns) +
        static_cast<int64_t>(frame.size()) * byte_wire_ns_;
    }
    RCLCPP_DEBUG(get_logger(),
                     "send_frame: msg_type=%u  seq=%u  payload=%u B  frame=%zu B  OK",
                     static_cast<unsigned>(msg_type), hdr.seq, payload_len, frame.size());
    return true;
  }

  // ═══════════════════════════════════════════════════════════════════════
  // Read path — dedicated thread
  // ═══════════════════════════════════════════════════════════════════════

  void read_loop(int poll_ms)
  {
    RCLCPP_DEBUG(get_logger(), "read_loop: thread started (poll_ms=%d)", poll_ms);

    pollfd pfd{};
    pfd.events = POLLIN;

    std::vector<uint8_t> rx_buf;
    rx_buf.reserve(512);
    std::vector<int64_t> rx_read_ns;  // latest arrival time of each byte in rx_buf
    rx_read_ns.reserve(512);
    uint8_t chunk[256];

    // We log a "still no data" warning after this many consecutive silent polls.
    // With poll_ms=10 this fires after ~1 second of silence.
    static constexpr uint64_t SILENCE_WARN_POLLS = 100;

    while (running_.load()) {
      if (service_tx()) {
        // A frame cut by the reopen must not swallow the next one.
        rx_buf.clear();
        rx_read_ns.clear();
      }
      pfd.fd = serial_fd_;  // -1 while a reopen is pending: poll() just waits
      int ret = poll(&pfd, 1, poll_ms);
      if (ret < 0) {
        if (errno == EINTR) {
          continue;
        }
        RCLCPP_ERROR(get_logger(), "poll() error: %s", strerror(errno));
        break;
      }
      if (ret == 0) {
        // poll timed out — no data this interval
        const uint64_t sil = ++silent_polls_;
        // Emit a one-time notice on the first prolonged silence so the
        // user knows bytes are simply not arriving.
        if (sil == SILENCE_WARN_POLLS) {
          RCLCPP_WARN(
            get_logger(),
            "read_loop: NO DATA from MCB for ~%" PRIu64 " ms  "
            "(poll_ms=%d × %" PRIu64 " polls).  "
            "Is the MCB powered/connected and transmitting?",
            static_cast<uint64_t>(poll_ms) * SILENCE_WARN_POLLS,
            poll_ms, static_cast<uint64_t>(SILENCE_WARN_POLLS));
        }
        continue;
      }

      bool failed = false;
      if (pfd.revents & POLLIN) {
        ssize_t n = ::read(serial_fd_, chunk, sizeof(chunk));
        if (n > 0) {
          const uint64_t prev = bytes_rx_.fetch_add(
                        static_cast<uint64_t>(n), std::memory_order_relaxed);
          // Log first byte arrival and then periodically every 1 KB
          if (prev == 0) {
            RCLCPP_INFO(get_logger(),
                                    "read_loop: first bytes received from MCB! (%zd B)", n);
          } else if ((prev / 1024) != ((prev + static_cast<uint64_t>(n)) / 1024)) {
            RCLCPP_DEBUG(get_logger(),
                                     "read_loop: %lu bytes total rx (latest chunk %zd B)",
                                     prev + static_cast<uint64_t>(n), n);
          }
          silent_polls_.store(0, std::memory_order_relaxed);
          rx_buf.insert(rx_buf.end(), chunk, chunk + n);
          // Bytes behind this one in the chunk crossed the wire after it did.
          const int64_t read_ns = now().nanoseconds();
          for (ssize_t behind = n - 1; behind >= 0; --behind) {
            rx_read_ns.push_back(read_ns - behind * byte_wire_ns_);
          }
        } else if (n < 0 && errno != EAGAIN && errno != EINTR) {
          RCLCPP_ERROR(get_logger(), "read() error: %s", strerror(errno));
          failed = true;
        }
      }

      if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
        RCLCPP_ERROR(get_logger(),
                             "read_loop: poll() returned error event 0x%x on fd — "
                             "serial device disconnected?",
                             pfd.revents);
        failed = true;
      }

      process_rx_buffer(rx_buf, rx_read_ns);
      if (failed) {
        if (coordinated_) {break;}  // a simulation session never reconnects
        close_failed_port();
        rx_buf.clear();
        rx_read_ns.clear();
      }
    }

    RCLCPP_INFO(get_logger(),
                    "read_loop: thread exiting  (bytes_rx=%lu  frames_rx=%lu)",
                    bytes_rx_.load(), frames_rx_.load());
  }

  // Scan rx_buf for complete, CRC-validated DJI frames and dispatch them.
  // read_ns runs parallel to buf: the latest each byte can have arrived.
  void process_rx_buffer(std::vector<uint8_t> & buf, std::vector<int64_t> & read_ns)
  {
    static constexpr size_t MIN_FRAME = sizeof(FrameHeader) + 2u;
    auto drop = [&](size_t n) {
        buf.erase(buf.begin(), buf.begin() + static_cast<std::ptrdiff_t>(n));
        read_ns.erase(read_ns.begin(), read_ns.begin() + static_cast<std::ptrdiff_t>(n));
      };

    while (buf.size() >= MIN_FRAME) {
      // ── 1. Hunt for frame head ──────────────────────────────────────
      if (buf[0] != FRAME_HEAD) {
        RCLCPP_DEBUG(get_logger(),
                             "process_rx_buffer: skipping byte 0x%02x (not FRAME_HEAD 0xA5)",
                             buf[0]);
        drop(1);
        continue;
      }

      // ── 2. Parse and CRC8-validate the header ──────────────────────
      FrameHeader hdr;
      std::memcpy(&hdr, buf.data(), sizeof(FrameHeader));

      uint8_t expected_crc8 = calculateCRC8(buf.data(), CRC8_COVERAGE);
      if (expected_crc8 != hdr.crc8 && enforce_crc_) {
        crc8_errors_.fetch_add(1, std::memory_order_relaxed);
        RCLCPP_WARN_THROTTLE(get_logger(), log_clock_, 5000,
                            "CRC8 mismatch (seq=%u, got=0x%02x expected=0x%02x) — dropping byte",
                            hdr.seq, hdr.crc8, expected_crc8);
        drop(1);
        continue;
      }

      // DEBUG is the longest message. A longer length is a false head that passed the
      // 8-bit CRC; waiting for up to 65535 bytes would silence the link for 20 s.
      if (hdr.dataLength > DEBUG_MAX_PAYLOAD) {
        drop(1);
        continue;
      }

      // ── 3. Wait until the full frame has arrived ────────────────────
      size_t total_len = sizeof(FrameHeader) + hdr.dataLength + 2u;
      if (buf.size() < total_len) {
        RCLCPP_DEBUG(get_logger(),
                             "process_rx_buffer: partial frame (have %zu B, need %zu B) — waiting",
                             buf.size(), total_len);
        break;
      }

      // ── 4. Validate CRC16 over header + payload ─────────────────────
      size_t crc16_idx = sizeof(FrameHeader) + hdr.dataLength;
      uint16_t recv_crc16 = static_cast<uint16_t>(buf[crc16_idx]) |
        (static_cast<uint16_t>(buf[crc16_idx + 1]) << 8);
      uint16_t calc_crc16 = calculateCRC16(buf.data(), crc16_idx);

      if (recv_crc16 != calc_crc16 && enforce_crc_) {
        crc16_errors_.fetch_add(1, std::memory_order_relaxed);
        RCLCPP_WARN_THROTTLE(get_logger(), log_clock_, 5000,
                            "CRC16 mismatch (seq=%u, msgType=%u, dataLen=%u, "
                            "got=0x%04x expected=0x%04x) — dropping byte",
                            hdr.seq, hdr.msgType, hdr.dataLength, recv_crc16, calc_crc16);
        drop(1);
        continue;
      }

      // ── 5. Dispatch ─────────────────────────────────────────────────
      const uint8_t *payload = buf.data() + sizeof(FrameHeader);
      RCLCPP_DEBUG(get_logger(),
                         "process_rx_buffer: valid frame  seq=%u  msgType=%u  dataLen=%u",
                         hdr.seq, hdr.msgType, hdr.dataLength);
      frames_rx_.fetch_add(1, std::memory_order_relaxed);
      if (coordinated_) {
        enqueue_frame(buf, total_len);
      } else {
        const int64_t start_ns = read_ns[total_len - 1] -
          static_cast<int64_t>(total_len) * byte_wire_ns_;
        if (start_ns < 0) {
          RCLCPP_WARN(get_logger(), "Dropping frame msgType=%u: send start precedes clock zero",
            hdr.msgType);
        } else {
          dispatch_incoming(hdr.msgType, payload, hdr.dataLength, frame_stamp(start_ns));
        }
      }

      // ── 6. Consume the frame ────────────────────────────────────────
      drop(total_len);
    }
  }

  void enqueue_frame(const std::vector<uint8_t> & buf, size_t total_len)
  {
    std::lock_guard<std::mutex> lock(coord_mutex_);
    if (coord_failed_) {return;}
    if (frames_.size() >= 32 || total_len > 137) {
      fail_coord(0, "serial frame queue overflow or oversized frame");
    } else {
      frames_.push_back({std::vector<uint8_t>(buf.begin(), buf.begin() +
        static_cast<std::ptrdiff_t>(total_len)), std::chrono::steady_clock::now()});
      match_frames();
    }
  }

  void fail_coord(uint64_t id, const std::string & reason)
  {
    coord_failed_.store(true);
    RCLCPP_ERROR(get_logger(), "Simulation frame coordination failed: %s", reason.c_str());
    dji_serial_bridge::msg::SimFrameAck ack;
    ack.header.stamp = now();
    ack.frame_id = id;
    ack.published = false;
    ack.reason = reason;
    ack_pub_->publish(ack);
    frames_.clear();
    metadata_.clear();
  }

  void match_frames()
  {
    while (!frames_.empty() && !metadata_.empty() && !coord_failed_) {
      const auto deadline = std::chrono::steady_clock::now() -
        std::chrono::milliseconds(timeout_ms_);
      if (frames_.front().second <= deadline || metadata_.front().second <= deadline) {
        fail_coord(metadata_.front().first.frame_id, "frame pairing timeout");
        return;
      }
      const auto & bytes = frames_.front().first;
      const auto & meta = metadata_.front().first;
      FrameHeader hdr{};
      std::memcpy(&hdr, bytes.data(), sizeof(hdr));
      const bool supported =
        (hdr.msgType == static_cast<uint16_t>(McbMsgType::POSE) &&
        hdr.dataLength == sizeof(PosePayload)) ||
        (hdr.msgType == static_cast<uint16_t>(McbMsgType::REF_SYS) &&
        hdr.dataLength == sizeof(RefSysPayload)) ||
        (hdr.msgType == static_cast<uint16_t>(McbMsgType::PING) &&
        hdr.dataLength == sizeof(PingPayload)) ||
        (hdr.msgType == static_cast<uint16_t>(McbMsgType::DEBUG) &&
        hdr.dataLength <= DEBUG_MAX_PAYLOAD);
      if (bytes != meta.frame || !supported) {
        fail_coord(meta.frame_id, "frame mismatch or unsupported payload");
        return;
      }
      const auto delivery = rclcpp::Time(meta.delivery_time, RCL_ROS_TIME).nanoseconds();
      if (coord_clock_ns_ < delivery) {return;}
      if (coord_clock_ns_ > delivery) {
        fail_coord(meta.frame_id, "ROS clock overshot frame delivery");
        return;
      }
      dispatch_incoming(hdr.msgType, bytes.data() + sizeof(hdr), hdr.dataLength,
        rclcpp::Time(meta.header.stamp, get_clock()->get_clock_type()));
      dji_serial_bridge::msg::SimFrameAck ack;
      ack.header.stamp = meta.delivery_time;
      ack.frame_id = meta.frame_id;
      ack.published = true;
      ack_pub_->publish(ack);
      frames_.pop_front();
      metadata_.pop_front();
    }
  }

  // When the MCB started sending a frame: the read time of its last byte,
  // less the whole frame's wire time. USB-serial latency is not taken off
  // (see UART_PROTOCOL.md, the MCB-to-Jetson section).
  rclcpp::Time frame_stamp(int64_t send_start_ns) const
  {
    return rclcpp::Time(send_start_ns, get_clock()->get_clock_type());
  }

  void dispatch_incoming(
    uint16_t msg_type, const uint8_t *payload, uint16_t len, const rclcpp::Time & stamp)
  {
    switch (static_cast<McbMsgType>(msg_type)) {
      case McbMsgType::POSE:
        handle_pose(payload, len, stamp);
        break;
      case McbMsgType::REF_SYS:
        handle_ref_sys(payload, len, stamp);
        break;
      case McbMsgType::DEBUG:
        handle_debug(payload, len, stamp);
        break;
      case McbMsgType::PING:
        handle_ping(payload, len, stamp);
        break;
      default:
        RCLCPP_WARN(get_logger(),
                        "Unexpected inbound msgType=%u (len=%u) — ignoring", msg_type, len);
        break;
    }
  }

  // ═══════════════════════════════════════════════════════════════════════
  // Incoming message handlers  (MCB → Jetson)
  // ═══════════════════════════════════════════════════════════════════════

  // Names for PosePayload::odom_status, for logs only.
  static const char * odom_status_name(uint8_t s)
  {
    switch (s) {
      case 0: return "odometry pods";
      case 1: return "drivetrain odometry";
      case 2: return "i2c dead, no data";
      case 3: return "i2c dead, drivetrain odometry";
      default: return "undefined code";
    }
  }

  void handle_pose(const uint8_t *payload, uint16_t len, const rclcpp::Time & stamp)
  {
    if (len != sizeof(PosePayload)) {
      RCLCPP_WARN(get_logger(),
                        "POSE: unexpected payload length %u (expected %zu)",
                        len, sizeof(PosePayload));
      return;
    }

    PosePayload raw{};
    std::memcpy(&raw, payload, sizeof(raw));

    // Cache raw POSE coordinates for diagnostics; RELOCALIZE does not overwrite them.
    last_pose_x_.store(raw.x, std::memory_order_relaxed);
    last_pose_y_.store(raw.y, std::memory_order_relaxed);
    have_pose_.store(true, std::memory_order_relaxed);

    auto msg = dji_serial_bridge::msg::RobotPose{};
    msg.header.stamp = stamp;
    msg.header.frame_id = "odom";
    msg.x = raw.x;
    msg.y = raw.y;
    msg.vel_x = raw.vel_x;
    msg.vel_y = raw.vel_y;
    msg.head_pitch = raw.head_pitch;
    msg.head_yaw = raw.head_yaw;
    // chassis_yaw/_rate stay 0 until POSE carries them (UART_PROTOCOL.md).
    msg.odom_status = raw.odom_status;

    // Pose arrives at 90 Hz, so log the status byte only when it moves.
    const uint8_t prev_status =
      last_odom_status_.exchange(raw.odom_status, std::memory_order_relaxed);
    if (raw.odom_status != prev_status) {
      if (raw.odom_status == 0) {
        RCLCPP_INFO(get_logger(),
                            "odom_status: back on odometry pods (was %u, %s)",
                            prev_status, odom_status_name(prev_status));
      } else if (raw.odom_status == 2) {
        RCLCPP_ERROR(get_logger(),
                             "odom_status: 2 (%s) — MCB x/y/vel have no source",
                             odom_status_name(raw.odom_status));
      } else {
        RCLCPP_WARN(get_logger(),
                            "odom_status: %u (%s) — MCB x/y/vel degraded by wheel slip",
                            raw.odom_status, odom_status_name(raw.odom_status));
      }
    }

    const uint64_t count =
      pose_msgs_pub_.fetch_add(1, std::memory_order_relaxed) + 1;
    if (count == 1) {
      RCLCPP_INFO(get_logger(),
                        "handle_pose: FIRST pose message published! "
                        "x=%.3f y=%.3f vel_x=%.3f vel_y=%.3f pitch=%.3f yaw=%.3f "
                        "odom_status=%u (%s)",
                        raw.x, raw.y, raw.vel_x, raw.vel_y, raw.head_pitch, raw.head_yaw,
                        raw.odom_status, odom_status_name(raw.odom_status));
    } else {
      RCLCPP_DEBUG(get_logger(),
                         "handle_pose #%lu: x=%.3f y=%.3f vel_x=%.3f vel_y=%.3f",
                         count, raw.x, raw.y, raw.vel_x, raw.vel_y);
    }
    pose_pub_->publish(msg);
  }

  void handle_ref_sys(const uint8_t *payload, uint16_t len, const rclcpp::Time & stamp)
  {
    if (len != sizeof(RefSysPayload)) {
      RCLCPP_WARN(get_logger(),
                        "REF_SYS: unexpected payload length %u (expected %zu)",
                        len, sizeof(RefSysPayload));
      return;
    }

    RefSysPayload raw{};
    std::memcpy(&raw, payload, sizeof(raw));

    auto msg = dji_serial_bridge::msg::RefSysStatus{};
    msg.header.stamp = stamp;
    msg.game_stage = raw.game_stage;
    msg.stage_time_remaining = raw.stage_time_remaining;
    msg.robot_hp = raw.robot_hp;
    msg.robot_id = raw.robot_id;
    msg.delta_angle_got_hit_in = raw.delta_angle_got_hit_in;

    const uint8_t b = raw.booleans;
    msg.is_on_blue_team = (b >> 7) & 1u;
    msg.is_healing = (b >> 6) & 1u;
    msg.is_in_reload_zone = (b >> 5) & 1u;
    msg.is_in_center_zone = (b >> 4) & 1u;
    msg.team_occupies_center = (b >> 3) & 1u;
    msg.opponent_occupies_center = (b >> 2) & 1u;
    msg.chassis_has_power = (b >> 1) & 1u;
    msg.gimbal_has_power = (b >> 0) & 1u;

    const uint64_t count =
      ref_sys_msgs_pub_.fetch_add(1, std::memory_order_relaxed) + 1;

    // Sample ref_sys logs every five seconds. debug_log_ is cached from the
    // parameter at construction -- this runs on the serial read thread at
    // 10 Hz, so don't do a parameter lookup per frame.
    if (debug_log_) {
      RCLCPP_INFO_THROTTLE(get_logger(), log_clock_, 5000,
                        "[ref_sys RX #%lu] stage=%u time_rem=%u hp=%u robot_id=%u "
                        "blue=%u healing=%u reload=%u center=%u "
                        "team_center=%u opp_center=%u "
                        "chassis_pwr=%u gimbal_pwr=%u delta_angle=%.1f",
                        count, raw.game_stage, raw.stage_time_remaining, raw.robot_hp,
                        raw.robot_id,
        (b >> 7) & 1u, (b >> 6) & 1u, (b >> 5) & 1u, (b >> 4) & 1u,
        (b >> 3) & 1u, (b >> 2) & 1u,
        (b >> 1) & 1u, b & 1u, raw.delta_angle_got_hit_in);
    }
    ref_sys_pub_->publish(msg);
  }

  void handle_debug(const uint8_t *payload, uint16_t len, const rclcpp::Time & stamp)
  {
    if (len > DEBUG_MAX_PAYLOAD) {
      return;
    }
    auto msg = dji_serial_bridge::msg::DebugBlob{};
    msg.header.stamp = stamp;
    msg.data.assign(payload, payload + len);
    debug_pub_->publish(msg);
    debug_msgs_pub_.fetch_add(1, std::memory_order_relaxed);
  }

  void handle_ping(const uint8_t *payload, uint16_t len, const rclcpp::Time & stamp)
  {
    if (len != sizeof(PingPayload)) {
      RCLCPP_WARN(get_logger(),
                        "PING: unexpected payload length %u (expected %zu)",
                        len, sizeof(PingPayload));
      return;
    }

    auto msg = dji_serial_bridge::msg::Ping{};
    msg.header.stamp = stamp;
    msg.number = payload[0];
    ping_msgs_pub_.fetch_add(1, std::memory_order_relaxed);
    if (debug_log_) {
      RCLCPP_INFO(get_logger(), "[ping RX] 0x%02x (%u)", msg.number,
        msg.number);
    }
    ping_pub_->publish(msg);
  }

  // ═══════════════════════════════════════════════════════════════════════
  // Subscriber callbacks  (Jetson → MCB)
  // ═══════════════════════════════════════════════════════════════════════

  // Coordinated simulation only: echo the decision stamp after write/drop or queue
  // handoff. With sim_tx_queue, sim_tx_flushed separately marks batch processing.
  void tx_ack(const char * name, const builtin_interfaces::msg::Time * stamp)
  {
    if (!coordinated_) {return;}
    std_msgs::msg::Header h;
    if (stamp) {h.stamp = *stamp;} else {h.stamp = now();}
    tx_ack_pubs_.at(name)->publish(h);
  }

  // The wire carries no stamp, so the header stops here.
  void nav_goal_callback(const geometry_msgs::msg::PointStamped::SharedPtr msg)
  {
    NavGoalPayload p{};
    p.x = static_cast<float>(msg->point.x);
    p.y = static_cast<float>(msg->point.y);

    const bool ok = send_frame(McbMsgType::NAV_GOAL,
                                   reinterpret_cast<const uint8_t *>(&p), sizeof(p));
    tx_ack("nav_goal", &msg->header.stamp);
    if (ok) {
      nav_goal_msgs_tx_.fetch_add(1, std::memory_order_relaxed);
    } else {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000,
                                  "Failed to send NAV_GOAL");
    }
  }

  void cv_target_callback(const dji_serial_bridge::msg::CVTarget::SharedPtr msg)
  {
    CvTargetPayload p{};
    p.x = msg->x;
    p.y = msg->y;
    p.z = msg->z;
    p.flags = (msg->type_c_based_patrol ? 0x02 : 0x00) | (msg->turn_to_hit ? 0x04 : 0x00);

    const bool ok = send_frame(McbMsgType::CV_TARGET,
                                   reinterpret_cast<const uint8_t *>(&p), sizeof(p),
      &msg->header.stamp);
    tx_ack("cv_target", &msg->header.stamp);
    if (ok) {
      cv_target_msgs_tx_.fetch_add(1, std::memory_order_relaxed);
    } else {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000,
                                  "Failed to send CV_TARGET");
    }
  }

  void target_state_callback(const dji_serial_bridge::msg::TargetState::SharedPtr msg)
  {
    const TargetStatePayload p = dji_bridge::pack_target_state(*msg);

    const bool ok = send_frame(McbMsgType::TARGET_STATE,
                                   reinterpret_cast<const uint8_t *>(&p), sizeof(p),
      &msg->header.stamp, &msg->detection_stamp);
    tx_ack("target_state", &msg->header.stamp);
    if (ok) {
      target_state_msgs_tx_.fetch_add(1, std::memory_order_relaxed);
    } else {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000,
                                  "Failed to send TARGET_STATE");
    }
  }

  void relocalize_callback(const geometry_msgs::msg::PointStamped::SharedPtr msg)
  {
    RelocalizePayload p{};
    p.x = static_cast<float>(msg->point.x);
    p.y = static_cast<float>(msg->point.y);

    const bool ok = send_frame(McbMsgType::RELOCALIZE,
                                   reinterpret_cast<const uint8_t *>(&p), sizeof(p));
    tx_ack("relocalize", nullptr);
    if (ok) {
      const uint64_t count = relocalize_msgs_tx_.fetch_add(1, std::memory_order_relaxed) + 1;
      // Raw aim pose and corrected navigation position are different frames.
      if (have_pose_.load(std::memory_order_relaxed)) {
        RCLCPP_INFO(get_logger(),
                            "[relocalize TX #%lu] raw aim pose (last received): "
                            "x=%.3f y=%.3f  ->  navigation fix: x=%.3f y=%.3f",
                            count,
                            last_pose_x_.load(std::memory_order_relaxed),
                            last_pose_y_.load(std::memory_order_relaxed),
                            msg->point.x, msg->point.y);
      } else {
        RCLCPP_INFO(get_logger(),
                            "[relocalize TX #%lu] raw aim pose: N/A "
                            "(no ~/pose received yet)  ->  navigation fix: x=%.3f y=%.3f",
                            count, msg->point.x, msg->point.y);
      }
    } else {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000,
                                  "Failed to send RELOCALIZE");
    }
  }

  // The wire carries no stamp, so the header stops here.
  void ping_callback(const dji_serial_bridge::msg::Ping::SharedPtr msg)
  {
    PingPayload p{};
    p.number = msg->number;

    const bool ok = send_frame(McbMsgType::PING,
                                   reinterpret_cast<const uint8_t *>(&p), sizeof(p));
    tx_ack("ping", nullptr);
    if (ok) {
      ping_msgs_tx_.fetch_add(1, std::memory_order_relaxed);
      if (debug_log_) {
        RCLCPP_INFO(get_logger(), "[ping TX] 0x%02x (%u)", p.number,
          p.number);
      }
    } else {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000,
                                  "Failed to send PING");
    }
  }

  // ═══════════════════════════════════════════════════════════════════════
  // Member variables
  // ═══════════════════════════════════════════════════════════════════════

  using SteadyTime = std::chrono::steady_clock::time_point;
  bool coordinated_{false};
  int timeout_ms_{1000};
  std::atomic<bool> coord_failed_{false};
  std::mutex coord_mutex_;
  uint64_t last_identity_{0};
  std::deque<std::pair<std::vector<uint8_t>, SteadyTime>> frames_;
  std::deque<std::pair<dji_serial_bridge::msg::SimFrameMetadata, SteadyTime>> metadata_;
  int64_t tx_wire_free_ns_ = 0;  // guarded by write_mutex_; coordinated simulation only
  bool tx_queue_{false};
  std::mutex tx_queue_mutex_;
  std::vector<PendingTx> tx_pending_;  // guarded by tx_queue_mutex_
  uint64_t tx_arrivals_{0};            // guarded by tx_queue_mutex_
  rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr flushed_pub_;
  rclcpp::Subscription<std_msgs::msg::Header>::SharedPtr flush_sub_;
  rclcpp::Publisher<dji_serial_bridge::msg::SimFrameAck>::SharedPtr ack_pub_;
  std::map<std::string, rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr> tx_ack_pubs_;
  rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr ready_pub_;
  rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr observed_clock_pub_;
  rclcpp::Subscription<dji_serial_bridge::msg::SimFrameMetadata>::SharedPtr metadata_sub_;
  rclcpp::Subscription<rosgraph_msgs::msg::Clock>::SharedPtr coord_clock_sub_;
  int64_t coord_clock_ns_{0};
  rclcpp::TimerBase::SharedPtr coord_timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_guard_;
  std::string device_;
  int baudrate_{0};
  // Replaced only by the read thread, under write_mutex_ once it runs.
  int serial_fd_{-1};
  dji_bridge::TxWatchdog tx_watchdog_{0};  // guarded by write_mutex_
  int64_t next_tx_check_ns_{0};            // read thread only
  uint8_t tx_seq_{0};
  std::mutex write_mutex_;
  bool enforce_crc_{true};
  bool debug_log_{true};
  std::atomic<bool> running_{false};
  std::thread read_thread_;

  rclcpp::TimerBase::SharedPtr diag_timer_;

  rclcpp::Publisher<dji_serial_bridge::msg::RobotPose>::SharedPtr pose_pub_;
  rclcpp::Publisher<dji_serial_bridge::msg::RefSysStatus>::SharedPtr ref_sys_pub_;
  rclcpp::Publisher<dji_serial_bridge::msg::Ping>::SharedPtr ping_pub_;
  rclcpp::Publisher<dji_serial_bridge::msg::DebugBlob>::SharedPtr debug_pub_;

  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr nav_goal_sub_;
  rclcpp::Subscription<dji_serial_bridge::msg::CVTarget>::SharedPtr cv_target_sub_;
  rclcpp::Subscription<dji_serial_bridge::msg::TargetState>::SharedPtr target_state_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr relocalize_sub_;
  rclcpp::Subscription<dji_serial_bridge::msg::Ping>::SharedPtr ping_sub_;
};

// ─────────────────────────────────────────────────────────────────────────────

int main(int argc, char *argv[])
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<DjiSerialBridge>(rclcpp::NodeOptions{}));
  } catch (const std::exception & ex) {
    RCLCPP_FATAL(rclcpp::get_logger("dji_serial_bridge"), "Bridge failed: %s", ex.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
