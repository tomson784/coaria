// COARIA SIM bridge, C++ ROS front-end. EXPERIMENTAL, opt-in (--frontend cpp).
//
// Started by the Python physics host (src/coaria/adapters/ros2/shm_host.py) as its child. This
// process owns everything on ROS: the command subscription, the lockstep step service and the
// feedback / clock / joint_states / bridge_status publishers. The physics (backend) and all
// command validation stay in the Python host; the two talk through one POSIX shared-memory
// segment (layout: src/coaria/adapters/ros2/shm.py, checked at attach time) and two
// AF_UNIX SOCK_SEQPACKET doorbell sockets inherited from the host (rpc: lockstep steps;
// evt: start-up, feedback-ready, failure, quit).
//
// Ownership / lifetime: the host creates the segment and unlinks its name right after this
// process reports b"A" (attached). This process never creates or unlinks it; the mapping goes
// away with the process. End of file on a doorbell socket means the host is gone: the
// front-end stops. SIGINT is ignored (the host orchestrates the shutdown with b"Q").
//
// SIM domain: the same rules as coaria.adapters.ros2.config.check_sim_domain are applied
// before any ROS context exists (exit code 2 on refusal).

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/prctl.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <list>
#include <memory>
#include <mutex>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "coaria_msgs/msg/machine_command.hpp"
#include "coaria_msgs/msg/machine_feedback.hpp"
#include "coaria_msgs/srv/step.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rmw/rmw.h"
#include "rosgraph_msgs/msg/clock.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "sim_domain.hpp"

namespace
{
// ---------------------------------------------------------------- shared-memory layout
// Must match src/coaria/adapters/ros2/shm.py (sizes are checked at attach time, offsets by
// tests/test_ros2_cpp_frontend.py through --print-layout).
constexpr uint64_t kMagic = 0x3148534149524F43ULL;
constexpr uint32_t kVersion = 2;  // 2: joint_states map after the VERSION 1 header
// The host writes VERSION 1 when the joint_states map is empty (wheel loader, readable by the
// VERSION 1 front-ends of older images); accepted here with n_joint_states == 0 only.
constexpr uint32_t kVersionV1 = 1;
constexpr int kMaxCh = 16;
constexpr int kNameLen = 32;
constexpr int kSchemaLen = 64;
constexpr int kDomainLen = 16;
constexpr int kTextLen = 256;
constexpr int kRmwLen = 64;
constexpr uint32_t kModeRealtime = 0;
constexpr uint32_t kModeLockstep = 1;
constexpr uint32_t kFlagOversize = 1;
constexpr uint32_t kFlagNul = 2;  // a string field contains a NUL byte (cut in the slot)

struct CmdSlot
{
  int64_t stamp_ns;
  uint64_t sequence;
  int64_t valid_until_ns;
  uint32_t epoch;
  uint32_t n_values;
  uint32_t n_names;
  uint32_t flags;
  char clock_domain[kDomainLen];
  char schema_id[kSchemaLen];
  double values[kMaxCh];
  char names[kMaxCh][kNameLen];
};
static_assert(sizeof(CmdSlot) == 760, "CmdSlot layout");
static_assert(offsetof(CmdSlot, values) == 120, "CmdSlot layout");

struct Feedback
{
  uint64_t seq;  // seqlock, odd while the host writes
  int64_t stamp_ns;
  int64_t last_sequence;
  uint32_t epoch;
  uint32_t command_state;
  uint32_t n_values;
  uint32_t n_applied;
  char clock_domain[kDomainLen];
  char schema_id[kSchemaLen];
  double values[kMaxCh];
  double applied[kMaxCh];
  double joints[3];  // articulation, boom, bucket
  uint64_t received;  // host side: commands that reached the host
  uint64_t rejected;  // host side: conversion / validation rejections
  uint64_t overwritten;
  uint64_t ticks;
  uint64_t overruns;
  uint64_t resyncs;
  uint64_t step_ticks;
  double step_s_sum;
  double step_s_max;
  double connect_s;
  uint32_t failed;
  uint32_t pad;
  char last_reject_reason[kTextLen];
  char failed_msg[kTextLen];
};
static_assert(sizeof(Feedback) == 1000, "Feedback layout");
static_assert(offsetof(Feedback, received) == 400, "Feedback layout");
static_assert(offsetof(Feedback, last_reject_reason) == 488, "Feedback layout");

struct LatestCmd
{
  uint64_t seq;  // seqlock, odd while this process writes
  uint64_t wcount;  // number of commands written
  CmdSlot cmd;
};
static_assert(sizeof(LatestCmd) == 776, "LatestCmd layout");

struct StepRequestHead
{
  uint64_t call_id;
  uint32_t ticks;
  uint32_t n_queued;
  uint32_t with_command;
  uint32_t pad;
  // CmdSlot command; CmdSlot queued[queue_capacity] follow
};
static_assert(sizeof(StepRequestHead) == 24, "StepRequestHead layout");

struct StepReply
{
  uint64_t call_id;
  uint32_t success;
  uint32_t stepped;
  char message[kTextLen];
};
static_assert(sizeof(StepReply) == 272, "StepReply layout");

struct Header
{
  uint64_t magic;
  uint32_t version;
  uint32_t mode;
  uint64_t total_size;
  uint32_t queue_capacity;
  uint32_t n_inputs;
  uint32_t n_outputs;
  uint32_t sizeof_cmd;
  uint32_t sizeof_fb;
  uint32_t sizeof_req_head;
  uint64_t off_fb;
  uint64_t off_latest;
  uint64_t off_req;
  uint64_t off_reply;
  int64_t tick_ns;
  char schema_id[kSchemaLen];
  char input_names[kMaxCh][kNameLen];
  char output_names[kMaxCh][kNameLen];
  char rmw[kRmwLen];  // written by this process
  uint32_t attached;
  uint32_t pad;
  // VERSION 2: joint_states map. 0 joints: the wheel loader's
  // articulation / boom / bucket from Feedback::joints (as VERSION 1). Otherwise (site
  // machines) the work joints: position = values[js_pos_idx[i]], velocity =
  // values[js_vel_idx[i]] of the feedback (fixed for the segment's life).
  uint32_t n_joint_states;
  uint32_t pad2;
  char js_names[kMaxCh][kNameLen];
  int32_t js_pos_idx[kMaxCh];
  int32_t js_vel_idx[kMaxCh];
};
static_assert(sizeof(Header) == 1896, "Header layout");
static_assert(offsetof(Header, rmw) == 1176, "Header layout");
static_assert(offsetof(Header, n_joint_states) == 1248, "Header layout");

void print_layout()
{
  std::printf(
    "{\"sizeof_cmd\": %zu, \"sizeof_fb\": %zu, \"sizeof_header\": %zu, "
    "\"sizeof_req_head\": %zu, \"sizeof_reply\": %zu, \"sizeof_latest_head\": %zu, "
    "\"fb_off_received\": %zu, \"fb_off_reason\": %zu, \"header_off_rmw\": %zu, "
    "\"cmd_off_values\": %zu, \"cmd_off_names\": %zu, \"header_off_js\": %zu}\n",
    sizeof(CmdSlot), sizeof(Feedback), sizeof(Header), sizeof(StepRequestHead),
    sizeof(StepReply), offsetof(LatestCmd, cmd), offsetof(Feedback, received),
    offsetof(Feedback, last_reject_reason), offsetof(Header, rmw), offsetof(CmdSlot, values),
    offsetof(CmdSlot, names), offsetof(Header, n_joint_states));
}

// joint_states map of the header: at most kMaxCh joints, NUL-terminated names, indices into
// the feedback values the host fills (n_outputs).
bool js_map_ok(const Header & h)
{
  if (h.n_joint_states > kMaxCh) {
    return false;
  }
  for (uint32_t i = 0; i < h.n_joint_states; ++i) {
    if (strnlen(h.js_names[i], kNameLen) >= static_cast<size_t>(kNameLen) ||
      h.js_pos_idx[i] < 0 || static_cast<uint32_t>(h.js_pos_idx[i]) >= h.n_outputs ||
      h.js_vel_idx[i] < 0 || static_cast<uint32_t>(h.js_vel_idx[i]) >= h.n_outputs)
    {
      return false;
    }
  }
  return true;
}

// ---------------------------------------------------------------- SIM domain guard
// sim_domain.hpp: the same rules as coaria.adapters.ros2.config.check_sim_domain.
using coaria_sim::check_sim_domain;
using coaria_sim::env_or;

// ---------------------------------------------------------------- helpers
int64_t now_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

std::string cstr(const char * p, size_t n)
{
  return std::string(p, strnlen(p, n));
}

bool put_str(char * dst, size_t n, const std::string & s)
{
  size_t k = std::min(s.size(), n - 1);
  std::memcpy(dst, s.data(), k);
  dst[k] = '\0';
  return s.size() < n;
}

builtin_interfaces::msg::Time ns_to_time(int64_t ns)
{
  builtin_interfaces::msg::Time t;
  int64_t sec = ns / 1000000000LL;
  int64_t rem = ns % 1000000000LL;
  if (rem < 0) {
    rem += 1000000000LL;
    sec -= 1;
  }
  t.sec = static_cast<int32_t>(sec);
  t.nanosec = static_cast<uint32_t>(rem);
  return t;
}

// Encode a command message into a slot. Values are not checked here (the host validates);
// a command that does not fit, or has a NUL byte in a string, is flagged and rejected by the
// host.
void encode(const coaria_msgs::msg::MachineCommand & m, CmdSlot & s)
{
  bool fits = true;
  s.stamp_ns = m.stamp_ns;
  s.sequence = m.sequence;
  s.valid_until_ns = m.valid_until_ns;
  s.epoch = m.epoch;
  fits &= put_str(s.clock_domain, kDomainLen, m.clock_domain);
  fits &= put_str(s.schema_id, kSchemaLen, m.schema_id);
  size_t nv = std::min<size_t>(m.values.size(), kMaxCh);
  size_t nn = std::min<size_t>(m.names.size(), kMaxCh);
  fits &= m.values.size() <= kMaxCh && m.names.size() <= kMaxCh;
  s.n_values = static_cast<uint32_t>(nv);
  s.n_names = static_cast<uint32_t>(nn);
  std::memcpy(s.values, m.values.data(), nv * sizeof(double));
  auto has_nul = [](const std::string & t) {return t.find('\0') != std::string::npos;};
  bool nul = has_nul(m.clock_domain) || has_nul(m.schema_id);
  for (size_t i = 0; i < nn; ++i) {
    fits &= put_str(s.names[i], kNameLen, m.names[i]);
    nul |= has_nul(m.names[i]);
  }
  // the host rejects both (the rclpy path rejects such strings as unknown schema / domain /
  // channel; here a NUL would cut the string to something valid)
  s.flags = (fits ? 0 : kFlagOversize) | (nul ? kFlagNul : 0);
}

ssize_t recv_code(int fd, char & code)
{
  char buf[16];
  ssize_t n;
  do {
    n = ::recv(fd, buf, sizeof(buf), 0);
  } while (n < 0 && errno == EINTR);
  if (n > 0) {
    code = buf[0];
  }
  return n;
}

bool send_code(int fd, char code, int flags = 0)
{
  ssize_t n;
  do {
    n = ::send(fd, &code, 1, flags | MSG_NOSIGNAL);
  } while (n < 0 && errno == EINTR);
  return n == 1;
}

struct Args
{
  std::string shm, machine = "wheel_loader", backend = "mock", model;
  int rpc_fd = -1, evt_fd = -1;
  long host_pid = 0;  // the physics host (parent): this process gets SIGTERM when it dies
  double status_period = 1.0;
  double spin_us = 0.0;  // lockstep: poll for the reply before blocking
  bool clock = true, joint_states = true, print_layout = false;
};

Args parse_args(int argc, char ** argv)
{
  Args a;
  for (int i = 1; i < argc; ++i) {
    std::string k = argv[i];
    auto val = [&]() -> std::string {
        if (i + 1 >= argc) {
          throw std::runtime_error("missing value for " + k);
        }
        return argv[++i];
      };
    if (k == "--print-layout") {
      a.print_layout = true;
    } else if (k == "--shm") {
      a.shm = val();
    } else if (k == "--rpc-fd") {
      a.rpc_fd = std::stoi(val());
    } else if (k == "--evt-fd") {
      a.evt_fd = std::stoi(val());
    } else if (k == "--host-pid") {
      a.host_pid = std::stol(val());
    } else if (k == "--machine") {
      a.machine = val();
    } else if (k == "--status-period") {
      a.status_period = std::stod(val());
    } else if (k == "--spin-us") {
      a.spin_us = std::stod(val());
    } else if (k == "--backend") {
      a.backend = val();
    } else if (k == "--model") {
      a.model = val();
    } else if (k == "--clock") {
      a.clock = val() == "1";
    } else if (k == "--joint-states") {
      a.joint_states = val() == "1";
    } else if (k == "--ros-args") {
      break;
    } else {
      throw std::runtime_error("unknown argument " + k);
    }
  }
  return a;
}

// ---------------------------------------------------------------- the front-end node
using MachineCommandMsg = coaria_msgs::msg::MachineCommand;
using MachineFeedbackMsg = coaria_msgs::msg::MachineFeedback;
using StepSrv = coaria_msgs::srv::Step;
using DiagnosticStatus = diagnostic_msgs::msg::DiagnosticStatus;

class Frontend
{
public:
  Frontend(const Args & a, uint8_t * base)
  : a_(a), base_(base), hdr_(reinterpret_cast<Header *>(base)),
    fb_(reinterpret_cast<Feedback *>(base + hdr_->off_fb)),
    latest_(reinterpret_cast<LatestCmd *>(base + hdr_->off_latest)),
    req_(reinterpret_cast<StepRequestHead *>(base + hdr_->off_req)),
    req_cmd_(reinterpret_cast<CmdSlot *>(base + hdr_->off_req + sizeof(StepRequestHead))),
    reply_(reinterpret_cast<StepReply *>(base + hdr_->off_reply)),
    lockstep_(hdr_->mode == kModeLockstep), capacity_(hdr_->queue_capacity)
  {
    for (uint32_t i = 0; i < hdr_->n_outputs; ++i) {
      output_names_.push_back(cstr(hdr_->output_names[i], kNameLen));
    }
    schema_id_ = cstr(hdr_->schema_id, kSchemaLen);
    for (uint32_t i = 0; i < hdr_->n_joint_states; ++i) {  // checked at attach time
      js_names_.push_back(cstr(hdr_->js_names[i], kNameLen));
      js_pos_idx_.push_back(hdr_->js_pos_idx[i]);
      js_vel_idx_.push_back(hdr_->js_vel_idx[i]);
    }
    trace_path_ = env_or("COARIA_CPP_TRACE", "");
    trace_ = !trace_path_.empty();
    spin_ns_ = static_cast<int64_t>(a_.spin_us * 1e3);
  }

  void start()
  {
    const std::string ns = "/" + a_.machine + "/";
    node_ = std::make_shared<rclcpp::Node>("coaria_sim_bridge_" + a_.machine);
    rclcpp::QoS fb_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    fb_pub_ = node_->create_publisher<MachineFeedbackMsg>(ns + "feedback", fb_qos);
    status_pub_ = node_->create_publisher<DiagnosticStatus>(ns + "bridge_status", fb_qos);
    if (a_.clock) {
      clock_pub_ = node_->create_publisher<rosgraph_msgs::msg::Clock>(
        "/clock", rclcpp::QoS(rclcpp::KeepLast(1)).best_effort());
    }
    if (a_.joint_states) {
      js_pub_ = node_->create_publisher<sensor_msgs::msg::JointState>(ns + "joint_states", 10);
    }
    rclcpp::QoS cmd_qos = lockstep_ ? rclcpp::QoS(rclcpp::KeepAll()).reliable() :
      rclcpp::QoS(rclcpp::KeepLast(10)).reliable();
    cmd_sub_ = node_->create_subscription<MachineCommandMsg>(
      ns + "command", cmd_qos,
      [this](MachineCommandMsg::ConstSharedPtr m) {on_command(*m);});
    if (lockstep_) {
      step_srv_ = node_->create_service<StepSrv>(
        ns + "step",
        [this](std::shared_ptr<rmw_request_id_t> h, std::shared_ptr<StepSrv::Request> r) {
          on_step(std::move(h), std::move(r));
        });
    }
    status_timer_ = node_->create_wall_timer(
      std::chrono::duration<double>(a_.status_period), [this]() {publish_status("");});
    win_wall_ = std::chrono::steady_clock::now();
    Feedback f;
    if (!read_feedback(f)) {
      throw std::runtime_error("initial feedback unreadable (shared-memory seqlock stays odd)");
    }
    publish_topics(f);  // initial feedback (epoch, stamp) for clients
    publish_status("ready");
  }

  rclcpp::Node::SharedPtr node() {return node_;}
  bool stopping() const {return stopping_;}

  // evt socket: feedback-ready (realtime), failure, quit, end of file. Own thread.
  void control_loop(rclcpp::Executor & exec)
  {
    uint64_t last_seq = 0;
    while (true) {
      char code = 0;
      ssize_t n = recv_code(a_.evt_fd, code);
      if (n <= 0 || code == 'Q') {
        if (n <= 0 && !stopping_) {
          std::fprintf(stderr, "coaria_bridge_cpp: physics host gone (evt socket closed)\n");
        }
        stopping_ = true;
        ::shutdown(a_.rpc_fd, SHUT_RDWR);  // answers a step in flight (host will not reply)
        exec.cancel();
        return;
      }
      if (code == 'F') {
        Feedback f;
        if (read_feedback(f) && f.seq != last_seq) {  // latest wins: a burst publishes once
          last_seq = f.seq;
          publish_topics(f);
        }  // unreadable: skip (the next bell, or the end of file, follows)
      } else if (code == 'X') {
        Feedback f;
        mark_failed(read_feedback(f) ? cstr(f.failed_msg, kTextLen) :
          std::string("physics host failed (feedback unreadable)"));
      }
    }
  }

  // After the executor stopped: answer parked steps, final status.
  void finish()
  {
    if (trace_) {  // profiling (COARIA_CPP_TRACE=<file>): per step, CLOCK_MONOTONIC ns
      if (FILE * fp = std::fopen(trace_path_.c_str(), "w")) {
        std::fprintf(fp, "entry,request,reply,response,published\n");
        for (auto & r : trace_rows_) {
          std::fprintf(fp, "%ld,%ld,%ld,%ld,%ld\n", static_cast<long>(r[0]),
            static_cast<long>(r[1]), static_cast<long>(r[2]), static_cast<long>(r[3]),
            static_cast<long>(r[4]));
        }
        std::fclose(fp);
      }
    }
    for (auto & p : parked_) {
      StepSrv::Response res;
      res.success = false;
      res.message = "bridge stopping";
      step_srv_->send_response(*p.header, res);
    }
    parked_.clear();
    publish_status("stopped");
  }

private:
  struct Parked
  {
    uint64_t id;
    std::shared_ptr<rmw_request_id_t> header;
    std::shared_ptr<StepSrv::Request> req;
    rclcpp::TimerBase::SharedPtr timer;
  };

  // seqlock read of the feedback region (written by the host). Bounded: if the sequence stays
  // odd (the host died or stalls in the middle of a write) for kFeedbackReadNs, give up and
  // return false, so that this process can still see the end of file on its sockets and stop.
  static constexpr int64_t kFeedbackReadNs = 50000000;  // 50 ms
  bool read_feedback(Feedback & out) const
  {
    auto * seqp = &fb_->seq;
    int64_t end = 0;
    for (uint32_t i = 1;; ++i) {
      uint64_t s1 = __atomic_load_n(seqp, __ATOMIC_ACQUIRE);
      if (!(s1 & 1U)) {
        std::memcpy(&out, fb_, sizeof(Feedback));
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        if (__atomic_load_n(seqp, __ATOMIC_RELAXED) == s1) {
          out.seq = s1;
          return true;
        }
      }
      if ((i & 255U) == 0) {
        int64_t t = now_ns();
        if (end == 0) {
          end = t + kFeedbackReadNs;
        } else if (t > end) {
          return false;
        }
      }
    }
  }

  void count_received(uint64_t n = 1)
  {
    std::lock_guard<std::mutex> lk(counters_mu_);
    received_ += n;
  }

  void refuse(const std::string & reason)
  {
    std::lock_guard<std::mutex> lk(counters_mu_);
    rejected_ += 1;
    reason_ = reason;
    reason_is_host_ = false;
  }

  std::string failed_message()
  {
    std::lock_guard<std::mutex> lk(counters_mu_);
    return failed_msg_;
  }

  void mark_failed(const std::string & msg)
  {
    {
      std::lock_guard<std::mutex> lk(counters_mu_);
      if (failed_) {
        return;
      }
      failed_ = true;
      failed_msg_ = msg;
    }
    RCLCPP_ERROR(node_->get_logger(), "bridge failed: %s", msg.c_str());
    publish_status("");
  }

  // ------------------------------------------------------------ commands
  void on_command(const MachineCommandMsg & m)
  {
    count_received();
    if (failed_) {
      refuse("seq " + std::to_string(m.sequence) + ": bridge failed (" + failed_message() + ")");
      if (lockstep_) {
        see(m.sequence);
      }
      return;
    }
    if (!lockstep_) {
      // latest-wins slot (seqlock); the host takes it once per tick without waiting
      uint64_t s = __atomic_load_n(&latest_->seq, __ATOMIC_RELAXED);
      __atomic_store_n(&latest_->seq, s + 1, __ATOMIC_RELAXED);
      __atomic_thread_fence(__ATOMIC_RELEASE);
      encode(m, latest_->cmd);
      latest_->wcount += 1;
      __atomic_store_n(&latest_->seq, s + 2, __ATOMIC_RELEASE);
      return;
    }
    if (queue_.size() >= capacity_) {
      refuse("seq " + std::to_string(m.sequence) + ": lockstep queue full (" +
        std::to_string(capacity_) + ")");
    } else {
      queue_.emplace_back();
      encode(m, queue_.back());
    }
    see(m.sequence);
  }

  void see(uint64_t sequence)
  {
    if (max_seen_ < 0 || sequence > static_cast<uint64_t>(max_seen_)) {
      max_seen_ = static_cast<int64_t>(sequence);
    }
    run_parked();
  }

  bool seen(uint64_t sequence) const
  {
    return max_seen_ >= 0 && static_cast<uint64_t>(max_seen_) >= sequence;
  }

  // ------------------------------------------------------------ lockstep
  void on_step(std::shared_ptr<rmw_request_id_t> h, std::shared_ptr<StepSrv::Request> req)
  {
    t_entry_ = now_ns();
    dead_timers_.clear();
    StepSrv::Response res;
    if (req->ticks < 1) {
      res.success = false;
      res.message = "ticks must be >= 1";
      step_srv_->send_response(*h, res);
      return;
    }
    if (failed_) {
      res.success = false;
      res.message = "bridge failed: " + failed_message();
      step_srv_->send_response(*h, res);
      return;
    }
    if (req->wait && !seen(req->wait_sequence)) {
      double timeout = req->wait_timeout_s > 0 ? req->wait_timeout_s : 1.0;
      uint64_t id = ++park_id_;
      auto timer = node_->create_wall_timer(
        std::chrono::duration<double>(timeout), [this, id]() {on_wait_timeout(id);});
      parked_.push_back(Parked{id, std::move(h), std::move(req), timer});
      return;
    }
    do_step(*h, *req);
  }

  void on_wait_timeout(uint64_t id)
  {
    for (auto it = parked_.begin(); it != parked_.end(); ++it) {
      if (it->id == id) {
        it->timer->cancel();
        dead_timers_.push_back(it->timer);  // not destroyed inside its own callback
        StepSrv::Response res;
        res.success = false;
        res.message = "timeout waiting for command sequence " +
          std::to_string(it->req->wait_sequence);
        step_srv_->send_response(*it->header, res);
        parked_.erase(it);
        return;
      }
    }
  }

  void run_parked()
  {
    for (auto it = parked_.begin(); it != parked_.end(); ) {
      if (seen(it->req->wait_sequence)) {
        it->timer->cancel();
        dead_timers_.push_back(it->timer);
        auto p = std::move(*it);
        it = parked_.erase(it);
        if (failed_) {
          StepSrv::Response res;
          res.success = false;
          res.message = "bridge failed: " + failed_message();
          step_srv_->send_response(*p.header, res);
        } else {
          do_step(*p.header, *p.req);
        }
      } else {
        ++it;
      }
    }
  }

  // One step through the host: request -> b"S" -> host steps -> b"R" -> response, then the
  // topics (after the response, so publishing does not delay the reply).
  void do_step(rmw_request_id_t & h, const StepSrv::Request & req)
  {
    StepSrv::Response res;
    if (stopping_) {
      res.success = false;
      res.message = "bridge stopping";
      step_srv_->send_response(h, res);
      return;
    }
    // doorbells of earlier replies that were seen by polling (never blocks)
    char stale[16];
    while (::recv(a_.rpc_fd, stale, sizeof(stale), MSG_DONTWAIT) > 0) {
    }
    uint64_t call = ++call_id_;
    req_->ticks = req.ticks;
    req_->with_command = req.with_command ? 1U : 0U;
    if (req.with_command) {
      count_received();
      encode(req.command, *req_cmd_);
    }
    uint32_t n = 0;
    for (auto & c : queue_) {
      req_cmd_[1 + n] = c;
      ++n;
    }
    queue_.clear();
    req_->n_queued = n;
    __atomic_store_n(&req_->call_id, call, __ATOMIC_RELEASE);  // last: the host may poll it
    int64_t t_req = now_ns();
    bool ok = send_code(a_.rpc_fd, 'S');
    if (ok && spin_ns_ > 0) {
      // poll the reply's call id (written last by the host) before blocking on the doorbell
      auto end = std::chrono::steady_clock::now() + std::chrono::nanoseconds(spin_ns_);
      while (__atomic_load_n(&reply_->call_id, __ATOMIC_ACQUIRE) != call &&
        std::chrono::steady_clock::now() < end)
      {
      }
    }
    char code = 0;
    while (ok && __atomic_load_n(&reply_->call_id, __ATOMIC_ACQUIRE) != call) {
      ok = recv_code(a_.rpc_fd, code) > 0;  // b"R" (possibly of an earlier, polled reply)
    }
    if (!ok) {
      res.success = false;
      res.message = stopping_ ? "bridge stopping" : "physics host gone";
      step_srv_->send_response(h, res);
      if (!stopping_) {
        mark_failed("physics host gone (rpc socket closed)");
      }
      return;
    }
    int64_t t_reply = now_ns();
    Feedback f;
    if (!read_feedback(f)) {
      res.success = false;
      res.message = "bridge failed: feedback unreadable (physics host stalled or died)";
      step_srv_->send_response(h, res);
      mark_failed("feedback unreadable (shared-memory seqlock stays odd)");
      return;
    }
    res.success = reply_->success != 0;
    res.message = cstr(reply_->message, kTextLen);
    res.feedback = feedback_msg(f);
    step_srv_->send_response(h, res);
    int64_t t_resp = now_ns();
    if (reply_->stepped) {
      publish_topics(f, &res.feedback);
    }
    if (trace_) {
      trace_rows_.push_back({t_entry_, t_req, t_reply, t_resp, now_ns()});
    }
    if (f.failed) {
      mark_failed(cstr(f.failed_msg, kTextLen));
    }
  }

  // ------------------------------------------------------------ output
  MachineFeedbackMsg feedback_msg(const Feedback & f)
  {
    MachineFeedbackMsg m;
    m.header.stamp = ns_to_time(f.stamp_ns);
    m.header.frame_id = a_.machine;
    m.stamp_ns = f.stamp_ns;
    m.clock_domain = cstr(f.clock_domain, kDomainLen);
    m.epoch = f.epoch;
    m.schema_id = cstr(f.schema_id, kSchemaLen);
    uint32_t nv = std::min<uint32_t>(f.n_values, kMaxCh);
    uint32_t na = std::min<uint32_t>(f.n_applied, kMaxCh);
    m.names.assign(output_names_.begin(),
      output_names_.begin() + std::min<size_t>(nv, output_names_.size()));
    m.values.assign(f.values, f.values + nv);
    m.command_state = static_cast<uint8_t>(f.command_state);
    m.last_sequence = f.last_sequence;
    m.applied_inputs.assign(f.applied, f.applied + na);
    std::lock_guard<std::mutex> lk(counters_mu_);
    if (f.rejected > host_rejected_seen_) {  // the host rejected something since: its reason
      host_rejected_seen_ = f.rejected;
      reason_is_host_ = true;
    }
    m.commands_received = received_;
    m.commands_rejected = f.rejected + rejected_;
    m.commands_overwritten = f.overwritten;
    m.last_reject_reason = reason_is_host_ ? cstr(f.last_reject_reason, kTextLen) : reason_;
    return m;
  }

  void publish_topics(const Feedback & f, const MachineFeedbackMsg * msg = nullptr)
  {
    if (msg) {
      fb_pub_->publish(*msg);
    } else {
      fb_pub_->publish(feedback_msg(f));
    }
    auto t = ns_to_time(f.stamp_ns);
    if (clock_pub_) {
      rosgraph_msgs::msg::Clock c;
      c.clock = t;
      clock_pub_->publish(c);
    }
    if (js_pub_ && js_names_.empty()) {  // wheel loader (unchanged)
      sensor_msgs::msg::JointState js;
      js.header.stamp = t;
      js.name = {"articulation", "boom", "bucket"};
      js.position.assign(f.joints, f.joints + 3);
      js_pub_->publish(js);
    } else if (js_pub_) {  // site machines: work joints, position and velocity (rclpy bridge)
      sensor_msgs::msg::JointState js;
      js.header.stamp = t;
      js.name = js_names_;
      js.position.resize(js_names_.size());
      js.velocity.resize(js_names_.size());
      for (size_t i = 0; i < js_names_.size(); ++i) {
        js.position[i] = f.values[js_pos_idx_[i]];
        js.velocity[i] = f.values[js_vel_idx_[i]];
      }
      js_pub_->publish(js);
    }
  }

  void publish_status(const std::string & state)
  {
    std::lock_guard<std::mutex> lk(status_mu_);
    Feedback f;
    if (!read_feedback(f)) {  // no numbers: report the state only
      DiagnosticStatus msg;
      msg.level = DiagnosticStatus::ERROR;
      msg.message = failed_ ? "failed: " + failed_message() : "feedback unreadable";
      msg.name = "coaria_sim_bridge/" + a_.machine;
      msg.hardware_id = "simulation";
      status_pub_->publish(msg);
      return;
    }
    auto now = std::chrono::steady_clock::now();
    double dt = std::chrono::duration<double>(now - win_wall_).count();
    double rtf = dt > 0 ?
      static_cast<double>(f.ticks - win_ticks_) * static_cast<double>(hdr_->tick_ns) / 1e9 / dt :
      0.0;
    uint64_t dn = f.step_ticks - win_step_ticks_;
    double win_mean = dn ? 1e3 * (f.step_s_sum - win_step_sum_) / static_cast<double>(dn) : 0.0;
    uint64_t over = f.overruns - win_overruns_;
    win_wall_ = now;
    win_ticks_ = f.ticks;
    win_step_ticks_ = f.step_ticks;
    win_step_sum_ = f.step_s_sum;
    win_overruns_ = f.overruns;
    DiagnosticStatus msg;
    if (failed_) {
      msg.level = DiagnosticStatus::ERROR;
      msg.message = "failed: " + failed_message();
    } else if (state == "stopped") {
      msg.level = DiagnosticStatus::STALE;
      msg.message = "stopped";
    } else if (!lockstep_ && over > 0) {
      msg.level = DiagnosticStatus::WARN;
      msg.message = std::to_string(over) + " overruns in the last window";
    } else {
      msg.level = DiagnosticStatus::OK;
      msg.message = state.empty() ? "running" : state;
    }
    msg.name = "coaria_sim_bridge/" + a_.machine;
    msg.hardware_id = "simulation";
    uint64_t received, rejected;
    {
      std::lock_guard<std::mutex> lk2(counters_mu_);
      received = received_;
      rejected = rejected_ + f.rejected;
    }
    auto kv = [&](const std::string & k, const std::string & v) {
        diagnostic_msgs::msg::KeyValue x;
        x.key = k;
        x.value = v;
        msg.values.push_back(x);
      };
    auto num = [](double v) {
        char b[64];
        std::snprintf(b, sizeof(b), "%.3f", v);
        return std::string(b);
      };
    uint64_t n = f.step_ticks;
    kv("backend", a_.backend);
    kv("mode", lockstep_ ? "ros2_lockstep" : "ros2_realtime");
    kv("frontend", "cpp");
    kv("model", a_.model);
    kv("ticks", std::to_string(f.ticks));
    kv("overruns", std::to_string(f.overruns));
    kv("resyncs", std::to_string(f.resyncs));
    kv("window_s", num(dt));
    kv("window_rtf", num(rtf));
    kv("window_step_ms_mean", num(win_mean));
    kv("step_ms_mean", num(n ? 1e3 * f.step_s_sum / static_cast<double>(n) : 0.0));
    kv("step_ms_max", num(1e3 * f.step_s_max));
    kv("connect_s", num(f.connect_s));
    kv("commands_received", std::to_string(received));
    kv("commands_rejected", std::to_string(rejected));
    status_pub_->publish(msg);
  }

  Args a_;
  uint8_t * base_;
  Header * hdr_;
  Feedback * fb_;
  LatestCmd * latest_;
  StepRequestHead * req_;
  CmdSlot * req_cmd_;  // [0]: request command, [1..]: queued topic commands
  StepReply * reply_;
  bool lockstep_;
  uint32_t capacity_;
  std::vector<std::string> output_names_;
  std::string schema_id_;
  std::vector<std::string> js_names_;  // empty: the wheel loader's fixed joints
  std::vector<int32_t> js_pos_idx_, js_vel_idx_;

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<MachineFeedbackMsg>::SharedPtr fb_pub_;
  rclcpp::Publisher<DiagnosticStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr js_pub_;
  rclcpp::Subscription<MachineCommandMsg>::SharedPtr cmd_sub_;
  rclcpp::Service<StepSrv>::SharedPtr step_srv_;
  rclcpp::TimerBase::SharedPtr status_timer_;

  // executor thread only
  std::deque<CmdSlot> queue_;
  int64_t max_seen_ = -1;
  std::list<Parked> parked_;
  std::vector<rclcpp::TimerBase::SharedPtr> dead_timers_;
  uint64_t park_id_ = 0;
  uint64_t call_id_ = 0;
  int64_t spin_ns_ = 0;
  bool trace_ = false;
  std::string trace_path_;
  int64_t t_entry_ = 0;
  std::vector<std::array<int64_t, 5>> trace_rows_;  // lockstep: poll for the reply before blocking (0: block at once)

  // shared between the executor and the control thread
  std::mutex counters_mu_;
  uint64_t received_ = 0;
  uint64_t rejected_ = 0;
  std::string reason_;
  bool reason_is_host_ = true;
  uint64_t host_rejected_seen_ = 0;
  std::atomic<bool> failed_{false};
  std::string failed_msg_;
  std::atomic<bool> stopping_{false};

  std::mutex status_mu_;
  std::chrono::steady_clock::time_point win_wall_;
  uint64_t win_ticks_ = 0, win_step_ticks_ = 0, win_overruns_ = 0;
  double win_step_sum_ = 0.0;
};

int run(const Args & a, int argc, char ** argv)
{
  // attach the segment created by the host (never created or unlinked here)
  int fd = shm_open(("/" + a.shm).c_str(), O_RDWR, 0);
  if (fd < 0) {
    std::fprintf(stderr, "coaria_bridge_cpp: shm_open(%s): %s\n", a.shm.c_str(),
      std::strerror(errno));
    return 3;
  }
  struct stat st{};
  if (fstat(fd, &st) != 0 || static_cast<size_t>(st.st_size) < sizeof(Header)) {
    std::fprintf(stderr, "coaria_bridge_cpp: shared memory too small\n");
    close(fd);
    return 3;
  }
  size_t size = static_cast<size_t>(st.st_size);
  void * p = mmap(nullptr, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
  close(fd);
  if (p == MAP_FAILED) {
    std::fprintf(stderr, "coaria_bridge_cpp: mmap: %s\n", std::strerror(errno));
    return 3;
  }
  auto * base = static_cast<uint8_t *>(p);
  auto * h = reinterpret_cast<Header *>(base);
  size_t req_end = h->off_req + sizeof(StepRequestHead) +
    sizeof(CmdSlot) * (1 + static_cast<size_t>(h->queue_capacity));
  bool version_ok = h->version == kVersion ||
    (h->version == kVersionV1 && h->n_joint_states == 0);
  if (h->magic != kMagic || !version_ok || h->total_size != size ||
    h->sizeof_cmd != sizeof(CmdSlot) || h->sizeof_fb != sizeof(Feedback) ||
    h->sizeof_req_head != sizeof(StepRequestHead) || h->n_outputs > kMaxCh ||
    h->n_inputs > kMaxCh || h->off_fb + sizeof(Feedback) > size ||
    h->off_latest + sizeof(LatestCmd) > size || h->off_reply + sizeof(StepReply) > size ||
    req_end > size || (h->mode != kModeRealtime && h->mode != kModeLockstep) ||
    h->queue_capacity < 1 || h->off_fb < sizeof(Header) || !js_map_ok(*h))
  {
    std::fprintf(stderr, "coaria_bridge_cpp: shared-memory layout mismatch (host and "
      "front-end built from different versions?)\n");
    munmap(p, size);
    return 3;
  }
  h->attached = 1;
  char code = 0;
  if (!send_code(a.evt_fd, 'A') || recv_code(a.evt_fd, code) <= 0 || code != 'I') {
    munmap(p, size);
    return 1;  // the host stopped during start-up
  }
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  int rc = 0;
  {
    Frontend fe(a, base);
    fe.start();
    put_str(h->rmw, kRmwLen, rmw_get_implementation_identifier());
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(fe.node());
    if (!send_code(a.evt_fd, 'Y')) {
      rc = 1;
    } else {
      std::thread control([&]() {fe.control_loop(exec);});
      // spin_once in a loop: a quit that arrives before spinning starts is not lost
      while (rclcpp::ok() && !fe.stopping()) {
        exec.spin_once(std::chrono::milliseconds(100));
      }
      ::shutdown(a.evt_fd, SHUT_RDWR);  // the control thread returns if it has not yet
      control.join();
      fe.finish();
    }
    exec.remove_node(fe.node());
  }
  rclcpp::shutdown();
  munmap(p, size);
  return rc;
}
}  // namespace

int main(int argc, char ** argv)
{
  Args a;
  try {
    a = parse_args(argc, argv);
  } catch (const std::exception & e) {
    std::fprintf(stderr, "coaria_bridge_cpp: %s\n", e.what());
    return 64;
  }
  if (a.print_layout) {
    print_layout();
    return 0;
  }
  std::signal(SIGINT, SIG_IGN);  // the host stops this process (b"Q" or end of file)
  if (a.host_pid > 0) {
    // also stop when the host dies without closing the sockets cleanly (SIGKILL). The signal
    // follows the host thread that started this process (ShmHost.start), see docs/ros2_internals.md §13.8.
    if (prctl(PR_SET_PDEATHSIG, SIGTERM) != 0 || getppid() != a.host_pid) {
      std::fprintf(stderr, "coaria_bridge_cpp: physics host %ld is gone\n", a.host_pid);
      return 1;
    }
  }
  try {
    long domain = check_sim_domain();
    (void)domain;
  } catch (const std::exception & e) {
    std::fprintf(stderr, "coaria_bridge_cpp refused to start: %s\n", e.what());
    return 2;
  }
  if (a.shm.empty() || a.rpc_fd < 0 || a.evt_fd < 0) {
    std::fprintf(stderr, "coaria_bridge_cpp: started by the physics host only "
      "(python -m coaria.adapters.ros2.bridge --frontend cpp)\n");
    return 64;
  }
  return run(a, argc, argv);
}
