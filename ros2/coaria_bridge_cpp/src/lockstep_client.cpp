// Lockstep benchmark client in C++. EXPERIMENTAL measurement tool, not part of the
// bridge. Like the lockstep client of scripts/bench_ros2_genesis_rtf.py: the step service with
// the command in the request, back to back, the fixed lever script
// (`lever_values`), a feedback topic subscription kept during the run. Difference: the command
// names only the 4 channels the script moves (the Python client sends every input name), so
// the message is smaller. It shows the lockstep overhead without the Python (rclpy) client's
// cost (the DDS round trip and this client are still in it). Prints one JSON line, with the
// wall time of each step (request to response) as step_wall_ms_mean / p50 / p99 (the Python
// client's definition).
//
// Site machines: `--ns backhoe --site <w0>:<hi0>,<w1>:<hi1>`
// sends the fixed site signal of scripts/bench_site_signals.py (`site_values`: vehicle_speed
// and yaw_rate 0, w0 at 0.25 * hi0 switching sign every 100 commands starting negative, w1 at
// 0.25 * hi1 every 50 starting positive; only these 4 names) and reports the positions
// `<w>_position` (w without "_rate") as boom / bucket (null when absent). Without --site the
// wheel loader as before.
//
// SIM only: the same SIM-domain guard as the front-end (sim_domain.hpp, rules of
// coaria.adapters.ros2.config.check_sim_domain), before any ROS context.

#include <algorithm>
#include <chrono>
#include <stdexcept>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "coaria_msgs/msg/machine_feedback.hpp"
#include "coaria_msgs/srv/step.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sim_domain.hpp"

namespace
{
// q-quantile, nearest rank below (pctl of scripts/bench_ros2_genesis_rtf.py)
double pctl(std::vector<double> v, double q)
{
  std::sort(v.begin(), v.end());
  size_t i = std::min(v.size() - 1, static_cast<size_t>(q * static_cast<double>(v.size())));
  return v[i];
}

struct SiteChannel
{
  std::string name;  // <work joint>_rate
  double hi;
};

std::vector<SiteChannel> parse_site(const std::string & text)
{
  std::vector<SiteChannel> out;
  std::stringstream ss(text);
  std::string part;
  while (std::getline(ss, part, ',')) {
    auto c = part.rfind(':');
    if (c == std::string::npos) {
      throw std::runtime_error("--site expects name:hi[,name:hi]");
    }
    out.push_back({part.substr(0, c), std::stod(part.substr(c + 1))});
  }
  if (out.empty() || out.size() > 2) {
    throw std::runtime_error("--site expects one or two name:hi pairs");
  }
  return out;
}
}  // namespace

int main(int argc, char ** argv)
{
  long ticks = 3000, tpc = 1;
  double startup_s = 600.0;
  std::string ns = "wheel_loader";
  std::vector<SiteChannel> site;
  for (int i = 1; i + 1 < argc; i += 2) {
    std::string k = argv[i];
    if (k == "--ticks") {
      ticks = std::atol(argv[i + 1]);
    } else if (k == "--ticks-per-command") {
      tpc = std::atol(argv[i + 1]);
    } else if (k == "--startup-s") {
      startup_s = std::atof(argv[i + 1]);
    } else if (k == "--ns") {
      ns = argv[i + 1];
    } else if (k == "--site") {
      try {
        site = parse_site(argv[i + 1]);
      } catch (const std::exception & e) {
        std::fprintf(stderr, "coaria_lockstep_client: %s\n", e.what());
        return 64;
      }
    }
  }
  try {
    coaria_sim::check_sim_domain();  // same rules as the front-end and the Python clients
  } catch (const std::exception & e) {
    std::fprintf(stderr, "coaria_lockstep_client refused to start: %s\n", e.what());
    return 2;
  }
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  auto node = std::make_shared<rclcpp::Node>("coaria_rtf_client_cpp");
  using Fb = coaria_msgs::msg::MachineFeedback;
  using Step = coaria_msgs::srv::Step;
  Fb::SharedPtr first;
  auto sub = node->create_subscription<Fb>(
    "/" + ns + "/feedback", rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(),
    [&first](Fb::SharedPtr m) {if (!first) {first = m;}});
  auto cli = node->create_client<Step>("/" + ns + "/step");
  rclcpp::executors::SingleThreadedExecutor ex;
  ex.add_node(node);
  auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(startup_s);
  while (!cli->wait_for_service(std::chrono::milliseconds(500))) {
    if (std::chrono::steady_clock::now() > end) {
      std::fprintf(stderr, "step service not available\n");
      return 1;
    }
  }
  // requests of 0 ticks (refused, nothing steps) until one is answered: a request sent before the
  // bridge has discovered this client is lost (coaria/adapters/ros2/first_call.py)
  for (bool answered = false; !answered; ) {
    if (std::chrono::steady_clock::now() > end) {
      std::fprintf(stderr, "step service does not answer\n");
      return 1;
    }
    auto fut = cli->async_send_request(std::make_shared<Step::Request>());
    answered = ex.spin_until_future_complete(fut, std::chrono::milliseconds(500)) ==
      rclcpp::FutureReturnCode::SUCCESS;
    if (!answered) {
      cli->remove_pending_request(fut);
    }
  }
  while (!first) {
    ex.spin_once(std::chrono::milliseconds(10));
    if (std::chrono::steady_clock::now() > end) {
      std::fprintf(stderr, "no feedback from the bridge\n");
      return 1;
    }
  }
  Fb fb = *first;
  const int64_t stamp0 = fb.stamp_ns;
  long n_cmd = ticks / tpc, rejected = 0;
  std::vector<double> step_ms;
  step_ms.reserve(static_cast<size_t>(std::max(0L, n_cmd)));
  auto w0 = std::chrono::steady_clock::now();
  for (long k = 0; k < n_cmd; ++k) {
    auto it0 = std::chrono::steady_clock::now();
    auto req = std::make_shared<Step::Request>();
    req->ticks = static_cast<uint32_t>(tpc);
    req->with_command = true;
    auto & c = req->command;
    c.header.stamp.sec = static_cast<int32_t>(fb.stamp_ns / 1000000000LL);
    c.header.stamp.nanosec = static_cast<uint32_t>(fb.stamp_ns % 1000000000LL);
    c.stamp_ns = fb.stamp_ns;
    c.clock_domain = fb.clock_domain;
    c.epoch = fb.epoch;
    c.sequence = static_cast<uint64_t>(k);
    c.valid_until_ns = fb.stamp_ns + 100000000LL;  // 100 ms, as the Python client
    c.schema_id = fb.schema_id;
    if (site.empty()) {
      // lever_values(k) of scripts/bench_ros2_genesis_rtf.py; other channels: released value
      c.names = {"accelerator", "service_brake", "boom_lever", "bucket_lever"};
      c.values = {0.5, 1.0, (k / 100) % 2 == 0 ? 0.6 : -0.6, (k / 50) % 2 == 0 ? 0.5 : -0.5};
    } else {
      // site_values(k) of scripts/bench_site_signals.py; other channels: fallback value
      c.names = {"vehicle_speed", "yaw_rate", site[0].name};
      c.values = {0.0, 0.0, 0.25 * site[0].hi * ((k / 100) % 2 == 0 ? -1.0 : 1.0)};
      if (site.size() > 1) {
        c.names.push_back(site[1].name);
        c.values.push_back(0.25 * site[1].hi * ((k / 50) % 2 == 0 ? 1.0 : -1.0));
      }
    }
    auto fut = cli->async_send_request(req);
    if (ex.spin_until_future_complete(fut, std::chrono::seconds(30)) !=
      rclcpp::FutureReturnCode::SUCCESS)
    {
      std::fprintf(stderr, "step %ld timed out\n", k);
      return 1;
    }
    auto res = fut.get();
    rejected += res->success ? 0 : 1;
    fb = res->feedback;
    step_ms.push_back(
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - it0).count());
  }
  double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - w0).count();
  // boom_angle / bucket_angle by name (schema order); site: the work joints' positions
  std::string out_names[2] = {"boom_angle", "bucket_angle"};
  if (!site.empty()) {
    for (size_t j = 0; j < 2; ++j) {
      std::string w = j < site.size() ? site[j].name : "";
      const std::string suffix = "_rate";
      if (w.size() > suffix.size() &&
        w.compare(w.size() - suffix.size(), suffix.size(), suffix) == 0)
      {
        w.resize(w.size() - suffix.size());
      }
      out_names[j] = w.empty() ? "" : w + "_position";
    }
  }
  std::string outv[2] = {"null", "null"};
  for (size_t i = 0; i < fb.names.size() && i < fb.values.size(); ++i) {
    for (size_t j = 0; j < 2; ++j) {
      if (!out_names[j].empty() && fb.names[i] == out_names[j]) {
        char b[64];
        std::snprintf(b, sizeof(b), "%.17g", fb.values[i]);
        outv[j] = b;
      }
    }
  }
  if (site.empty()) {  // as before: 0 when a name is absent
    for (auto & v : outv) {
      if (v == "null") {
        v = "0";
      }
    }
  }
  double mean = 0.0;
  for (double x : step_ms) {
    mean += x;
  }
  mean = step_ms.empty() ? 0.0 : mean / static_cast<double>(step_ms.size());
  std::printf("{\"ticks\": %ld, \"commands\": %ld, \"wall_s\": %.6f, \"rejected\": %ld, "
    "\"boom\": %s, \"bucket\": %s, \"step_wall_ms_mean\": %.4f, \"step_wall_ms_p50\": %.4f, "
    "\"step_wall_ms_p99\": %.4f}\n",
    static_cast<long>((fb.stamp_ns - stamp0) / 10000000LL), n_cmd, wall, rejected,
    outv[0].c_str(), outv[1].c_str(), mean, step_ms.empty() ? 0.0 : pctl(step_ms, 0.5),
    step_ms.empty() ? 0.0 : pctl(step_ms, 0.99));
  std::fflush(stdout);
  std::_Exit(0);  // skip DDS teardown, as the Python bench client
}
