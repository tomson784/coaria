// SIM-domain guard shared by the C++ front-end and the C++ lockstep measurement client.
// Same rules as coaria.adapters.ros2.config.check_sim_domain: an explicit
// ROS_DOMAIN_ID in COARIA_SIM_DOMAIN_IDS (default 42) and not in COARIA_DENIED_DOMAIN_IDS
// (default 0), ROS_AUTOMATIC_DISCOVERY_RANGE LOCALHOST (set when empty), no ROS_STATIC_PEERS.
// Call before any ROS context exists; throws std::runtime_error on refusal.
#ifndef COARIA_BRIDGE_CPP__SIM_DOMAIN_HPP_
#define COARIA_BRIDGE_CPP__SIM_DOMAIN_HPP_

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cstdlib>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>

namespace coaria_sim
{
inline std::string trim(const std::string & s)
{
  const char * ws = " \t\r\n";
  auto a = s.find_first_not_of(ws);
  if (a == std::string::npos) {
    return "";
  }
  return s.substr(a, s.find_last_not_of(ws) - a + 1);
}

inline bool parse_int(const std::string & text, long & out)
{
  std::string t = trim(text);
  if (t.empty()) {
    return false;
  }
  char * end = nullptr;
  errno = 0;
  out = std::strtol(t.c_str(), &end, 10);
  return errno == 0 && end && *end == '\0';
}

inline std::set<long> parse_id_set(const std::string & text)
{
  std::set<long> out;
  std::string s;
  for (char c : text) {
    if (c != ' ') {
      s += c;
    }
  }
  std::stringstream ss(s);
  std::string part;
  while (std::getline(ss, part, ',')) {
    if (part.empty()) {
      continue;
    }
    auto dash = part.find('-');
    long a = 0, b = 0;
    bool ok = dash == std::string::npos ?
      parse_int(part, a) && (b = a, true) :
      parse_int(part.substr(0, dash), a) && parse_int(part.substr(dash + 1), b);
    if (!ok) {
      throw std::runtime_error("invalid domain id range '" + part + "'");
    }
    if (!(0 <= a && a <= b && b <= 232)) {
      throw std::runtime_error("domain id range '" + part + "' outside 0..232");
    }
    for (long i = a; i <= b; ++i) {
      out.insert(i);
    }
  }
  return out;
}

inline std::string env_or(const char * name, const char * dflt)
{
  const char * v = std::getenv(name);
  return v ? std::string(v) : std::string(dflt);
}

inline long check_sim_domain()
{
  const char * raw = std::getenv("ROS_DOMAIN_ID");
  if (!raw || trim(raw).empty()) {
    throw std::runtime_error("ROS_DOMAIN_ID is not set: set an explicit SIM domain");
  }
  long domain = 0;
  if (!parse_int(raw, domain)) {
    throw std::runtime_error(std::string("ROS_DOMAIN_ID='") + raw + "' is not an integer");
  }
  auto allowed = parse_id_set(env_or("COARIA_SIM_DOMAIN_IDS", "42"));
  auto denied = parse_id_set(env_or("COARIA_DENIED_DOMAIN_IDS", "0"));
  if (denied.count(domain)) {
    throw std::runtime_error(
            "ROS_DOMAIN_ID=" + std::to_string(domain) + " is a denied (real-machine) domain");
  }
  if (!allowed.count(domain)) {
    throw std::runtime_error(
            "ROS_DOMAIN_ID=" + std::to_string(domain) + " is not an allowed SIM domain");
  }
  std::string rng = trim(env_or("ROS_AUTOMATIC_DISCOVERY_RANGE", ""));
  if (rng.empty()) {
    setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST", 1);
  } else {
    std::string up = rng;
    std::transform(up.begin(), up.end(), up.begin(), ::toupper);
    if (up != "LOCALHOST") {
      throw std::runtime_error(
              "ROS_AUTOMATIC_DISCOVERY_RANGE='" + rng + "': the SIM bridge requires LOCALHOST");
    }
  }
  if (!trim(env_or("ROS_STATIC_PEERS", "")).empty()) {
    throw std::runtime_error("ROS_STATIC_PEERS is set: the SIM bridge allows no remote peers");
  }
  return domain;
}
}  // namespace coaria_sim

#endif  // COARIA_BRIDGE_CPP__SIM_DOMAIN_HPP_
