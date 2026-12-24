#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <climits>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fcntl.h>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <mutex>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <sys/file.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>
#include <utility>
#include <vector>

#include <geometry_msgs/Point.h>
#include <geometry_msgs/PoseStamped.h>
#include <mapmsgs/mapodom.h>
#include <mavros_msgs/State.h>
#include <nav_msgs/Odometry.h>
#include <ros/master.h>
#include <ros/ros.h>
#include <ros/xmlrpc_manager.h>
#include <std_msgs/Int32.h>
#include <visualization_msgs/Marker.h>
#include <xmlrpcpp/XmlRpcClient.h>
#include <xmlrpcpp/XmlRpcValue.h>

namespace ljt {

inline constexpr const char* kGoal = "/move_base_simple/goal";
inline constexpr const char* kAltGoal = "/move_base_simple/from_odom_goal";
inline constexpr const char* kPoint = "/cur_tar_pt";
inline constexpr const char* kMarker = "/preview_goal_marker";
inline constexpr const char* kOdom = "/Odometry_imu";
inline constexpr const char* kState = "/mavros/state";
inline constexpr const char* kMap = "/tobe_grid/grid_map/mapodom";
inline constexpr const char* kCtrl = "/ctrl_state";
inline constexpr const char* kPlan = "/planner_state";
inline constexpr const char* kErr = "/error_occurred";
inline constexpr const char* kTraj = "/planning/traj";
inline constexpr const char* kCmd = "/setpoints_cmd";
inline constexpr const char* kOut = "/mavros/setpoint_raw/local";

inline constexpr const char* kPlanner = "/global_planning_node";
inline constexpr const char* kPos = "/posctrl_node";
inline constexpr const char* kRc = "/goal_rc_node";
inline constexpr const char* kTrajs = "/traj_server_node";
inline constexpr const char* kGrid = "/tobe_grid";
inline constexpr const char* kPred = "/odom_frequency_conversion";
inline constexpr const char* kMavros = "/mavros";
inline constexpr const char* kLaser = "/laserMapping";
inline constexpr const char* kRcBinary = "/home/fast/Rofly_Software2/devel/lib/goal_rc/goal_rc_node";

inline constexpr double kMinDistance = 0.5;
inline constexpr double kMaxDistance = 1.0;  // 2.0m cancelled; short-range <= 1.0m only
inline constexpr double kDefaultDistance = 1.0;
inline constexpr double kLegTimeoutSec = 15.0;
inline constexpr double kMaxAltitudeDev = 0.40;
inline constexpr double kPi = 3.14159265358979323846;

inline volatile std::sig_atomic_t g_sigint = 0;

inline void sigint_handler(int) {
  g_sigint = 1;
}

inline void install_sigint_handler() {
  struct sigaction sa;
  std::memset(&sa, 0, sizeof(sa));
  sa.sa_handler = sigint_handler;
  sigemptyset(&sa.sa_mask);
  sa.sa_flags = 0;  // No SA_RESTART so blocking stdin/sleep wakes immediately
  sigaction(SIGINT, &sa, nullptr);
}

inline double mono_now() {
  using Clock = std::chrono::steady_clock;
  return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
}

inline void sleep_sec(double sec) {
  if (sec <= 0.0) return;
  std::this_thread::sleep_for(std::chrono::duration<double>(sec));
}

inline void check(bool ok, const std::string& msg) {
  if (!ok) {
    throw std::runtime_error(msg);
  }
}

inline std::string results_root() {
  const char* env = std::getenv("LJT_SHUTTLE_RESULTS");
  if (env && env[0] != '\0') return std::string(env);
  const char* home = std::getenv("HOME");
  std::string base = (home && home[0] != '\0') ? std::string(home) : "/home/fast";
  return base + "/LJT_software/results";
}

inline void mkdir_p(const std::string& path) {
  std::string cur;
  for (size_t i = 0; i < path.size(); ++i) {
    cur.push_back(path[i]);
    if (path[i] == '/' && cur.size() > 1) {
      ::mkdir(cur.c_str(), 0755);
    }
  }
  if (!cur.empty()) {
    ::mkdir(cur.c_str(), 0755);
  }
}

inline bool path_exists(const std::string& path) {
  struct stat st;
  return ::stat(path.c_str(), &st) == 0;
}

inline std::string resolve_realpath(const std::string& path) {
  char buf[PATH_MAX];
  char* res = ::realpath(path.c_str(), buf);
  if (!res) return "";
  return std::string(res);
}

class ExclusiveLock {
 public:
  ExclusiveLock() {
    std::string root = results_root();
    mkdir_p(root);
    std::string lock_path = root + "/switch.lock";
    fd_ = ::open(lock_path.c_str(), O_CREAT | O_RDWR, 0644);
    check(fd_ >= 0, "无法打开会话锁文件: " + lock_path);
    if (::flock(fd_, LOCK_EX | LOCK_NB) != 0) {
      ::close(fd_);
      fd_ = -1;
      throw std::runtime_error("另一终端已占用会话，请先退出原终端");
    }
  }
  ~ExclusiveLock() {
    if (fd_ >= 0) {
      ::flock(fd_, LOCK_UN);
      ::close(fd_);
    }
  }
  ExclusiveLock(const ExclusiveLock&) = delete;
  ExclusiveLock& operator=(const ExclusiveLock&) = delete;

 private:
  int fd_ = -1;
};

struct Vec3 {
  double x = std::numeric_limits<double>::quiet_NaN();
  double y = std::numeric_limits<double>::quiet_NaN();
  double z = std::numeric_limits<double>::quiet_NaN();
};

inline double dist3(const Vec3& a, const Vec3& b) {
  return std::sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) + (a.z - b.z) * (a.z - b.z));
}

inline double dist2(const Vec3& a, const Vec3& b) {
  return std::hypot(a.x - b.x, a.y - b.y);
}

inline std::string planner_mode_name(int m) {
  static const char* kModes[] = {
      "INIT", "IDLE", "PLANNING", "ODOMPLANNING",
      "CHANGING_GOAL", "REPLAN", "ERROR_REPLAN", "EMERGENCY_STOP"};
  if (m >= 0 && m < 8) return kModes[m];
  return std::to_string(m);
}

inline std::string error_name(int code) {
  if (code == 1) return "机体位于膨胀障碍内";
  if (code == 2) return "目标点位于障碍内";
  return "规划错误 " + std::to_string(code);
}

inline std::string format_vec_str(const std::vector<std::string>& v) {
  std::ostringstream oss;
  oss << "[";
  for (size_t i = 0; i < v.size(); ++i) {
    if (i > 0) oss << ", ";
    oss << "'" << v[i] << "'";
  }
  oss << "]";
  return oss.str();
}

struct GraphState {
  std::map<std::string, std::vector<std::string>> pubs;
  std::map<std::string, std::vector<std::string>> subs;
};

inline GraphState query_graph() {
  XmlRpc::XmlRpcValue args, result, payload;
  args[0] = ros::this_node::getName();
  check(ros::master::execute("getSystemState", args, result, payload, false),
        "无法从 ROS Master 获取节点拓扑");
  check(payload.getType() == XmlRpc::XmlRpcValue::TypeArray && payload.size() >= 2,
        "ROS Master getSystemState 返回格式异常");

  GraphState g;
  auto extract = [](XmlRpc::XmlRpcValue& arr, std::map<std::string, std::vector<std::string>>& out) {
    if (arr.getType() != XmlRpc::XmlRpcValue::TypeArray) return;
    for (int i = 0; i < arr.size(); ++i) {
      XmlRpc::XmlRpcValue& entry = arr[i];
      if (entry.size() < 2) continue;
      std::string topic = static_cast<std::string>(entry[0]);
      XmlRpc::XmlRpcValue& nodes = entry[1];
      std::vector<std::string> list;
      list.reserve(nodes.size());
      for (int j = 0; j < nodes.size(); ++j) {
        list.push_back(static_cast<std::string>(nodes[j]));
      }
      out[topic] = std::move(list);
    }
  };
  extract(payload[0], g.pubs);
  extract(payload[1], g.subs);
  return g;
}

inline std::string lookup_node_uri(const std::string& node_name) {
  XmlRpc::XmlRpcValue args, result, payload;
  args[0] = ros::this_node::getName();
  args[1] = node_name;
  if (!ros::master::execute("lookupNode", args, result, payload, false)) {
    return "";
  }
  if (payload.getType() != XmlRpc::XmlRpcValue::TypeString) return "";
  return static_cast<std::string>(payload);
}

inline bool parse_http_uri(const std::string& uri, std::string& host, int& port) {
  const std::string prefix = "http://";
  if (uri.rfind(prefix, 0) != 0) return false;
  std::string rest = uri.substr(prefix.size());
  size_t slash = rest.find('/');
  if (slash != std::string::npos) rest = rest.substr(0, slash);
  size_t colon = rest.rfind(':');
  if (colon == std::string::npos) return false;
  host = rest.substr(0, colon);
  try {
    port = std::stoi(rest.substr(colon + 1));
  } catch (...) {
    return false;
  }
  return !host.empty() && port > 0;
}

struct ChainRule {
  std::string topic;
  std::string source;
  std::vector<std::string> receivers;
};

inline const std::vector<ChainRule>& core_chain() {
  static const std::vector<ChainRule> kChain = {
      {"/Odometry", kLaser, {kPred}},
      {"/cloud_registered", kLaser, {kGrid}},
      {kOdom, kPred, {kPlanner, kTrajs, kPos, kGrid}},
      {kMap, kGrid, {kPlanner}},
      {kTraj, kPlanner, {kTrajs}},
      {kCmd, kTrajs, {kPos}},
      {kPlan, kPlanner, {kPos}},
      {kErr, kPlanner, {}},
      {kCtrl, kPos, {}},
      {kOut, kPos, {kMavros}},
      {kState, kMavros, {kPos}},
  };
  return kChain;
}

inline const std::vector<std::string>& core_nodes() {
  static const std::vector<std::string> kNodes = {
      kPlanner, kLaser, kMavros, kPred, kPos, kGrid, kTrajs};
  return kNodes;
}

inline bool vec_contains(const std::vector<std::string>& v, const std::string& item) {
  return std::find(v.begin(), v.end(), item) != v.end();
}

inline GraphState check_chain(const GraphState* existing = nullptr) {
  GraphState g = existing ? *existing : query_graph();
  for (const auto& rule : core_chain()) {
    auto it = g.pubs.find(rule.topic);
    std::vector<std::string> pubs = (it != g.pubs.end()) ? it->second : std::vector<std::string>{};
    check(pubs.size() == 1 && pubs[0] == rule.source,
          rule.topic + " 应仅由 " + rule.source + " 发布，实测 " + format_vec_str(pubs));

    auto sit = g.subs.find(rule.topic);
    std::vector<std::string> subs = (sit != g.subs.end()) ? sit->second : std::vector<std::string>{};
    std::vector<std::string> missing;
    for (const auto& r : rule.receivers) {
      if (!vec_contains(subs, r)) missing.push_back(r);
    }
    check(missing.empty(), rule.topic + " 缺少订阅 " + format_vec_str(missing));
  }
  auto gsit = g.subs.find(kGoal);
  check(gsit != g.subs.end() && vec_contains(gsit->second, kPlanner), "规划器未订阅目标点");
  auto ait = g.pubs.find(kAltGoal);
  check(ait == g.pubs.end() || ait->second.empty(),
        "另一规划入口已有发布者 " + (ait != g.pubs.end() ? format_vec_str(ait->second) : "[]"));
  return g;
}

inline bool rc_online(const GraphState* existing = nullptr) {
  GraphState g = existing ? *existing : query_graph();
  for (const auto& kv : g.pubs) {
    if (vec_contains(kv.second, kRc)) return true;
  }
  for (const auto& kv : g.subs) {
    if (vec_contains(kv.second, kRc)) return true;
  }
  return false;
}

inline void check_graph(const std::string& owner) {
  GraphState g = check_chain();
  std::vector<std::string> expected;
  if (!owner.empty()) expected.push_back(owner);

  // Allow silent stock /mavros (guided_target plugin) to coexist on /move_base_simple/goal.
  std::vector<std::string> all_goal_pubs = g.pubs.count(kGoal) ? g.pubs.at(kGoal) : std::vector<std::string>{};
  std::vector<std::string> filtered_goal_pubs;
  for (const auto& n : all_goal_pubs) {
    if (n != kMavros) filtered_goal_pubs.push_back(n);
  }
  check(filtered_goal_pubs == expected,
        std::string(kGoal) + " 存在冲突发布者 " + format_vec_str(all_goal_pubs) +
            "，期望 " + format_vec_str(expected) + "（允许静默 /mavros）");

  for (const char* topic : {kPoint, kMarker}) {
    std::vector<std::string> pubs = g.pubs.count(topic) ? g.pubs.at(topic) : std::vector<std::string>{};
    check(pubs == expected,
          std::string(topic) + " 发布者冲突或缺失 " + format_vec_str(pubs) +
              "，期望 " + format_vec_str(expected));
  }
  if (owner != kRc) {
    check(!rc_online(&g), "原厂设点节点 /goal_rc_node 仍在线");
  }
}

inline std::map<std::string, std::string> snapshot_core_uris() {
  std::map<std::string, std::string> uris;
  for (const auto& n : core_nodes()) {
    std::string uri = lookup_node_uri(n);
    check(!uri.empty(), "原厂核心节点离线: " + n);
    uris[n] = uri;
  }
  return uris;
}

inline void verify_core_uris(const std::map<std::string, std::string>& uris) {
  for (const auto& kv : uris) {
    if (lookup_node_uri(kv.first) != kv.second) {
      throw std::runtime_error("原厂核心节点发生重启或掉线，已停止后续目标");
    }
  }
}

struct Options {
  double distance = kDefaultDistance;  // default 1.0 m
  int cycles = 1;
  std::string frame = "body";
  double pause = 1.5;
  double heading_deg = 0.0;
  std::string yaw_mode = "hold";
};

inline Options validate_options(const Options& opt) {
  check(std::isfinite(opt.distance) && opt.distance >= kMinDistance && opt.distance <= kMaxDistance,
        "距离必须在 0.5~1.0 m 之间（已取消 2.0 m 规划，仅允许短距 <= 1.0 m）");
  check(opt.cycles >= 1 && opt.cycles <= 10, "往复次数必须在 1~10 之间");
  check(std::isfinite(opt.pause) && opt.pause >= 0.5 && opt.pause <= 5.0, "停顿时间必须在 0.5~5.0 s 之间");
  check(opt.frame == "body" || opt.frame == "world", "坐标系仅支持 body 或 world");
  check(opt.yaw_mode == "hold" || opt.yaw_mode == "toward_goal", "偏航模式仅支持 hold 或 toward_goal");
  check(std::isfinite(opt.heading_deg), "偏角数值异常");
  return opt;
}

struct GoalTarget {
  Vec3 pos;
  double yaw = 0.0;
};

inline std::pair<GoalTarget, GoalTarget> compute_endpoints(const Vec3& p, double yaw, const Options& opt) {
  double theta = (opt.frame == "body" ? yaw : 0.0) + opt.heading_deg * (kPi / 180.0);
  Vec3 b{p.x + opt.distance * std::cos(theta), p.y + opt.distance * std::sin(theta), p.z};
  GoalTarget leg_b{b, opt.yaw_mode == "hold" ? yaw : theta};
  GoalTarget leg_a{p, opt.yaw_mode == "hold" ? yaw : theta + kPi};
  return {leg_b, leg_a};
}

inline geometry_msgs::PoseStamped make_goal_msg(const Vec3& p, double yaw) {
  geometry_msgs::PoseStamped m;
  m.header.frame_id = "world";
  m.header.stamp = ros::Time::now();
  m.pose.position.x = p.x;
  m.pose.position.y = p.y;
  m.pose.position.z = p.z;
  m.pose.orientation.x = 0.0;
  m.pose.orientation.y = 0.0;
  m.pose.orientation.z = std::sin(yaw * 0.5);
  m.pose.orientation.w = std::cos(yaw * 0.5);
  return m;
}

struct GoalSig {
  int64_t stamp_100us = 0;
  int64_t x_mm = 0;
  int64_t y_mm = 0;
  int64_t z_mm = 0;
  bool operator==(const GoalSig& o) const {
    return stamp_100us == o.stamp_100us && x_mm == o.x_mm && y_mm == o.y_mm && z_mm == o.z_mm;
  }
};

inline GoalSig goal_signature(const geometry_msgs::PoseStamped& m) {
  GoalSig s;
  s.stamp_100us = static_cast<int64_t>(std::llround(m.header.stamp.toSec() * 10000.0));
  s.x_mm = static_cast<int64_t>(std::llround(m.pose.position.x * 1000.0));
  s.y_mm = static_cast<int64_t>(std::llround(m.pose.position.y * 1000.0));
  s.z_mm = static_cast<int64_t>(std::llround(m.pose.position.z * 1000.0));
  return s;
}

enum class FlightReq {
  GuidedArmed,
  DisarmedAcro,
  ConnectedOnly
};

struct Snapshot {
  Vec3 pos;
  double yaw = 0.0;
  double speed = 0.0;
  bool connected = false;
  bool armed = false;
  std::string mode;
  int ctrl = -1;
  int planner = -1;
  bool has_err = false;
  int err = 0;
  uint64_t map_points = 0;
};

class Feed {
 public:
  explicit Feed(ros::NodeHandle& nh) {
    auto hints = ros::TransportHints().tcpNoDelay();
    // queue_size=1 on high-rate odom and heavy pointcloud mapodom for minimal RAM/CPU
    sub_odom_ = nh.subscribe<nav_msgs::Odometry>(kOdom, 1, &Feed::on_odom, this, hints);
    sub_map_ = nh.subscribe<mapmsgs::mapodom>(kMap, 1, &Feed::on_map, this, hints);
    sub_state_ = nh.subscribe<mavros_msgs::State>(kState, 8, &Feed::on_state, this, hints);
    sub_ctrl_ = nh.subscribe<std_msgs::Int32>(kCtrl, 8, &Feed::on_ctrl, this, hints);
    sub_plan_ = nh.subscribe<std_msgs::Int32>(kPlan, 8, &Feed::on_plan, this, hints);
    sub_err_ = nh.subscribe<std_msgs::Int32>(kErr, 8, &Feed::on_err, this, hints);
  }

  void set_armed_check(bool enabled, double start_z = 0.0) {
    std::lock_guard<std::recursive_mutex> lk(mtx_);
    armed_check_ = enabled;
    if (enabled) start_z_ = start_z;
  }

  void update_start_z(double start_z) {
    std::lock_guard<std::recursive_mutex> lk(mtx_);
    start_z_ = start_z;
  }

  void clear_fault() {
    std::lock_guard<std::recursive_mutex> lk(mtx_);
    fault_.clear();
    last_warn_.clear();
    has_err_ = false;
    err_val_ = 0;
  }

  void report_external_fault(const std::string& reason) {
    std::lock_guard<std::recursive_mutex> lk(mtx_);
    if (armed_check_) {
      if (fault_.empty()) fault_ = reason;
    } else {
      last_warn_ = reason;
    }
  }

  std::string fault() const {
    std::lock_guard<std::recursive_mutex> lk(mtx_);
    return fault_;
  }

  std::string last_warn() const {
    std::lock_guard<std::recursive_mutex> lk(mtx_);
    return last_warn_;
  }

  std::pair<uint64_t, uint64_t> counters() const {
    std::lock_guard<std::recursive_mutex> lk(mtx_);
    return {ack_count_, tracking_count_};
  }

  bool wait_ready(double timeout_sec = 3.0) {
    double deadline = mono_now() + timeout_sec;
    while (mono_now() < deadline && ros::ok() && !g_sigint) {
      {
        std::lock_guard<std::recursive_mutex> lk(mtx_);
        double t = mono_now();
        bool ok = has_odom_ && (t - t_odom_ < 0.2) &&
                  has_ctrl_ && (t - t_ctrl_ < 0.2) &&
                  has_plan_ && (t - t_plan_ < 0.5) &&
                  has_state_ && (t - t_state_ < 2.5) &&
                  has_map_ && (t - t_map_ < 1.0) &&
                  map_times_.size() >= 2 &&
                  (map_times_.back() - map_times_[map_times_.size() - 2] < 1.0);
        if (ok) return true;
      }
      sleep_sec(0.05);
    }
    return false;
  }

  bool get_valid_odom(Vec3& p, double& yaw, double& speed) const {
    std::lock_guard<std::recursive_mutex> lk(mtx_);
    if (!has_odom_ || (mono_now() - t_odom_ >= 0.2)) return false;
    p = pos_;
    yaw = yaw_;
    speed = speed_;
    return true;
  }

  Snapshot snapshot(FlightReq req) const {
    std::lock_guard<std::recursive_mutex> lk(mtx_);
    check(fault_.empty(), fault_);
    double t = mono_now();
    check(has_odom_ && t - t_odom_ < 0.2, std::string("话题过期或缺失 ") + kOdom);
    check(has_ctrl_ && t - t_ctrl_ < 0.2, std::string("话题过期或缺失 ") + kCtrl);
    check(has_plan_ && t - t_plan_ < 0.5, std::string("话题过期或缺失 ") + kPlan);
    check(has_state_ && t - t_state_ < 2.5, std::string("话题过期或缺失 ") + kState);
    check(has_map_ && t - t_map_ < 1.0, std::string("话题过期或缺失 ") + kMap);
    check(map_times_.size() >= 2 && (map_times_.back() - map_times_[map_times_.size() - 2] < 1.0),
          "等待连续有效地图");

    if (req == FlightReq::GuidedArmed) {
      check(connected_ && armed_ && mode_ == "GUIDED", "需已解锁并处于 GUIDED 自动模式");
      check(ctrl_ == 1 || ctrl_ == 2, "控制状态不符 " + std::to_string(ctrl_));
    } else if (req == FlightReq::DisarmedAcro) {
      check(connected_ && !armed_ && mode_ == "ACRO", "需已落地、上锁、ACRO");
      check(ctrl_ == 0, "控制状态不符 " + std::to_string(ctrl_));
    } else {
      check(connected_, "飞控未连接");
    }
    check(!has_err_ || err_val_ == 0, error_name(err_val_));
    check(plan_ == 1 || plan_ == 2 || plan_ == 4 || plan_ == 5,
          "规划器状态异常 " + std::to_string(plan_));

    Snapshot s;
    s.pos = pos_;
    s.yaw = yaw_;
    s.speed = speed_;
    s.connected = connected_;
    s.armed = armed_;
    s.mode = mode_;
    s.ctrl = ctrl_;
    s.planner = plan_;
    s.has_err = has_err_;
    s.err = err_val_;
    s.map_points = map_points_;
    return s;
  }

  std::string status_string() const {
    std::lock_guard<std::recursive_mutex> lk(mtx_);
    double t = mono_now();
    double hz = 0.0;
    if (map_times_.size() > 1 && (t - map_times_.back() < 1.0)) {
      hz = static_cast<double>(map_times_.size() - 1) / std::max(0.001, map_times_.back() - map_times_.front());
    }
    std::vector<std::string> stale;
    if (!has_odom_ || t - t_odom_ >= 0.2) stale.push_back(kOdom);
    if (!has_ctrl_ || t - t_ctrl_ >= 0.2) stale.push_back(kCtrl);
    if (!has_plan_ || t - t_plan_ >= 0.5) stale.push_back(kPlan);
    if (!has_map_ || t - t_map_ >= 1.0) stale.push_back(kMap);
    if (!has_state_ || t - t_state_ >= 2.5) stale.push_back(kState);

    std::ostringstream oss;
    oss << (has_state_ ? mode_ : "?")
        << " connected=" << (has_state_ ? (connected_ ? "True" : "False") : "?")
        << " armed=" << (has_state_ ? (armed_ ? "True" : "False") : "?")
        << " ctrl=" << (has_ctrl_ ? std::to_string(ctrl_) : "None")
        << " planner=" << (has_plan_ ? planner_mode_name(plan_) : "-1")
        << " error=" << (has_err_ ? std::to_string(err_val_) : "暂无事件")
        << std::fixed << std::setprecision(1) << " map=" << hz << "Hz"
        << " points=" << (has_map_ ? map_points_ : 0);
    if (has_odom_) {
      oss << std::fixed << std::setprecision(3)
          << " XYZ=(" << pos_.x << ", " << pos_.y << ", " << pos_.z << ")"
          << std::setprecision(1) << " yaw=" << (yaw_ * 180.0 / kPi) << "°"
          << std::setprecision(3) << " v=" << speed_ << "m/s";
    } else {
      oss << " XYZ=(nan, nan, nan) yaw=nan° v=nanm/s";
    }
    oss << " 过期=" << format_vec_str(stale)
        << " fault=" << (fault_.empty() ? "None" : fault_)
        << " warn=" << (last_warn_.empty() ? "None" : last_warn_);
    return oss.str();
  }

  std::recursive_mutex& mutex() { return mtx_; }

  // Raw accessors for test assertions
  bool raw_plan(int& out) const {
    std::lock_guard<std::recursive_mutex> lk(mtx_);
    if (!has_plan_) return false;
    out = plan_;
    return true;
  }
  bool raw_ctrl(int& out) const {
    std::lock_guard<std::recursive_mutex> lk(mtx_);
    if (!has_ctrl_) return false;
    out = ctrl_;
    return true;
  }
  bool raw_map_points(uint64_t& out) const {
    std::lock_guard<std::recursive_mutex> lk(mtx_);
    if (!has_map_) return false;
    out = map_points_;
    return true;
  }

 private:
  void record_error(const std::string& msg) {
    if (armed_check_) {
      if (fault_.empty()) fault_ = msg;
    } else {
      last_warn_ = msg;
    }
  }

  void on_odom(const nav_msgs::Odometry::ConstPtr& m) {
    std::lock_guard<std::recursive_mutex> lk(mtx_);
    double t = mono_now();
    try {
      check(m->header.frame_id == "world", "里程计坐标系不是 world");
      Vec3 p{m->pose.pose.position.x, m->pose.pose.position.y, m->pose.pose.position.z};
      Vec3 v{m->twist.twist.linear.x, m->twist.twist.linear.y, m->twist.twist.linear.z};
      auto ok_num = [](double x) { return std::isfinite(x) && std::abs(x) < 1e4; };
      check(ok_num(p.x) && ok_num(p.y) && ok_num(p.z) && ok_num(v.x) && ok_num(v.y) && ok_num(v.z),
            "位置或速度异常");
      const auto& q = m->pose.pose.orientation;
      double qnorm2 = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
      check(std::isfinite(qnorm2) && std::abs(qnorm2 - 1.0) < 0.02, "四元数异常");
      double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
      double speed = std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
      double stamp = m->header.stamp.toSec();
      if (armed_check_) {
        check(std::abs(p.z - start_z_) <= kMaxAltitudeDev, "高度偏离起点超过 0.40 m");
      }
      if (has_odom_) {
        double dt = stamp - odom_stamp_;
        check(dt > 0.0 && dt < 0.2, "里程计时间不连续");
      }
      double age = ros::Time::now().toSec() - stamp;
      check(age > -0.05 && age < 0.2, "里程计时间戳过期");

      t_odom_ = t;
      odom_stamp_ = stamp;
      pos_ = p;
      yaw_ = yaw;
      speed_ = speed;
      has_odom_ = true;
    } catch (const std::exception& e) {
      has_odom_ = false;
      record_error(e.what());
    }
  }

  void on_map(const mapmsgs::mapodom::ConstPtr& m) {
    std::lock_guard<std::recursive_mutex> lk(mtx_);
    double t = mono_now();
    try {
      if (has_map_ && armed_check_) {
        check(t - t_map_ < 1.0, std::string("话题超时 ") + kMap);
      }
      const auto& pc = m->pointcloud;
      uint64_t pts = static_cast<uint64_t>(pc.width) * static_cast<uint64_t>(pc.height);
      check(pts > 0 && pc.point_step >= 12 && pc.data.size() >= pts * pc.point_step,
            "地图点云为空或不完整");
      t_map_ = t;
      map_points_ = pts;
      has_map_ = true;
      map_times_.push_back(t);
      if (map_times_.size() > 21) map_times_.pop_front();
    } catch (const std::exception& e) {
      has_map_ = false;
      record_error(e.what());
    }
  }

  void on_state(const mavros_msgs::State::ConstPtr& m) {
    std::lock_guard<std::recursive_mutex> lk(mtx_);
    double t = mono_now();
    try {
      if (has_state_ && armed_check_) {
        check(t - t_state_ < 2.5, std::string("话题超时 ") + kState);
      }
      t_state_ = t;
      connected_ = m->connected;
      armed_ = m->armed;
      mode_ = m->mode;
      has_state_ = true;
      if (armed_check_) {
        check(connected_ && armed_ && mode_ == "GUIDED", "退出 GUIDED 或失去飞控连接");
      }
    } catch (const std::exception& e) {
      has_state_ = false;
      record_error(e.what());
    }
  }

  void on_ctrl(const std_msgs::Int32::ConstPtr& m) {
    std::lock_guard<std::recursive_mutex> lk(mtx_);
    double t = mono_now();
    try {
      if (has_ctrl_ && armed_check_) {
        check(t - t_ctrl_ < 0.2, std::string("话题超时 ") + kCtrl);
      }
      t_ctrl_ = t;
      ctrl_ = m->data;
      has_ctrl_ = true;
      if (ctrl_ == 2) ++tracking_count_;
      if (armed_check_) {
        check(ctrl_ == 1 || ctrl_ == 2, "退出自动控制");
      }
    } catch (const std::exception& e) {
      has_ctrl_ = false;
      record_error(e.what());
    }
  }

  void on_plan(const std_msgs::Int32::ConstPtr& m) {
    std::lock_guard<std::recursive_mutex> lk(mtx_);
    double t = mono_now();
    try {
      if (has_plan_ && armed_check_) {
        check(t - t_plan_ < 0.5, std::string("话题超时 ") + kPlan);
      }
      t_plan_ = t;
      plan_ = m->data;
      has_plan_ = true;
      if (plan_ == 2 || plan_ == 5) ++ack_count_;
      if (armed_check_) {
        check(plan_ == 1 || plan_ == 2 || plan_ == 4 || plan_ == 5,
              "规划器异常 " + std::to_string(plan_));
      }
    } catch (const std::exception& e) {
      has_plan_ = false;
      record_error(e.what());
    }
  }

  void on_err(const std_msgs::Int32::ConstPtr& m) {
    std::lock_guard<std::recursive_mutex> lk(mtx_);
    t_err_ = mono_now();
    err_val_ = m->data;
    has_err_ = true;
    if (armed_check_ && err_val_ != 0) {
      record_error(error_name(err_val_));
    }
  }

  mutable std::recursive_mutex mtx_;
  ros::Subscriber sub_odom_, sub_map_, sub_state_, sub_ctrl_, sub_plan_, sub_err_;
  bool armed_check_ = false;
  double start_z_ = 0.0;
  std::string fault_;
  std::string last_warn_;
  uint64_t ack_count_ = 0;
  uint64_t tracking_count_ = 0;

  bool has_odom_ = false;
  double t_odom_ = 0.0, odom_stamp_ = 0.0;
  Vec3 pos_;
  double yaw_ = 0.0, speed_ = 0.0;

  bool has_map_ = false;
  double t_map_ = 0.0;
  uint64_t map_points_ = 0;
  std::deque<double> map_times_;

  bool has_state_ = false;
  double t_state_ = 0.0;
  bool connected_ = false, armed_ = false;
  std::string mode_;

  bool has_ctrl_ = false;
  double t_ctrl_ = 0.0;
  int ctrl_ = -1;

  bool has_plan_ = false;
  double t_plan_ = 0.0;
  int plan_ = -1;

  bool has_err_ = false;
  double t_err_ = 0.0;
  int err_val_ = 0;
};

inline bool stop_goal_rc_if_running(Feed* feed = nullptr) {
  GraphState g = check_chain();
  if (!rc_online(&g)) return false;
  if (feed != nullptr) {
    Snapshot s = feed->snapshot(FlightReq::ConnectedOnly);
    check(s.planner == 1 && (s.ctrl == 0 || s.ctrl == 1),
          "规划器/控制器正忙 (planner=" + std::to_string(s.planner) +
              ", ctrl=" + std::to_string(s.ctrl) + ")，请在悬停或地面空闲时再停用遥控设点");
  }
  std::string uri = lookup_node_uri(kRc);
  check(!uri.empty(), "无法查询 /goal_rc_node 地址");
  std::string host;
  int port = 0;
  check(parse_http_uri(uri, host, port), "无法解析 /goal_rc_node URI: " + uri);

  XmlRpc::XmlRpcClient client(host.c_str(), port);
  XmlRpc::XmlRpcValue params, resp;
  params[0] = ros::this_node::getName();
  check(client.execute("getPid", params, resp) && resp.size() >= 3 && static_cast<int>(resp[0]) == 1,
        "无法获取 /goal_rc_node PID");
  int pid = static_cast<int>(resp[2]);
  std::string proc_dir = "/proc/" + std::to_string(pid);
  std::string exe_real = resolve_realpath(proc_dir + "/exe");
  std::string expected_real = resolve_realpath(kRcBinary);
  check(!exe_real.empty() && exe_real == expected_real,
        "原厂 /goal_rc_node 进程路径不匹配: " + exe_real);

  XmlRpc::XmlRpcValue shut_params, shut_resp;
  shut_params[0] = ros::this_node::getName();
  shut_params[1] = std::string("C++ terminal shuttle took over goal publishing");
  client.execute("shutdown", shut_params, shut_resp);
  client.close();

  for (int i = 0; i < 60; ++i) {
    sleep_sec(0.08);
    if (!path_exists(proc_dir) && !rc_online()) {
      std::cout << "[已自动停用 /goal_rc_node，原厂其余全部节点保持原样运行]" << std::endl;
      return true;
    }
  }
  throw std::runtime_error("/goal_rc_node 未完全退出，已取消执行");
}

inline void restore_goal_rc(Feed& feed) {
  if (rc_online()) {
    std::cout << "原厂遥控设点 /goal_rc_node 已在线，无需恢复。" << std::endl;
    return;
  }
  feed.snapshot(FlightReq::DisarmedAcro);
  check_graph("");

  std::string root = results_root();
  mkdir_p(root);
  std::string log_tpl = root + "/restore_rc_XXXXXX";
  std::vector<char> buf(log_tpl.begin(), log_tpl.end());
  buf.push_back('\0');
  int log_fd = ::mkstemp(buf.data());
  check(log_fd >= 0, "无法创建恢复日志文件");
  std::string log_path(buf.data());

  pid_t pid = ::fork();
  check(pid >= 0, "fork 失败，无法启动 goal_rc");
  if (pid == 0) {
    ::setsid();
    int devnull = ::open("/dev/null", O_RDONLY);
    if (devnull >= 0) {
      ::dup2(devnull, STDIN_FILENO);
      ::close(devnull);
    }
    ::dup2(log_fd, STDOUT_FILENO);
    ::dup2(log_fd, STDERR_FILENO);
    ::close(log_fd);
    ::execlp("roslaunch", "roslaunch", "goal_rc", "goal_rc.launch", static_cast<char*>(nullptr));
    ::_exit(127);
  }
  ::close(log_fd);

  for (int i = 0; i < 80; ++i) {
    int status = 0;
    pid_t done = ::waitpid(pid, &status, WNOHANG);
    check(done == 0, "恢复失败，请检查 " + log_path);
    sleep_sec(0.1);
    try {
      check_graph(kRc);
      std::cout << "RC RESTORED | 已恢复原厂遥控设点 /goal_rc_node。" << std::endl;
      return;
    } catch (const std::exception&) {
      continue;
    }
  }
  throw std::runtime_error("未确认遥控设点恢复，请检查 " + log_path);
}

class Shuttle {
 public:
  Shuttle(ros::NodeHandle& nh, Feed& feed) : feed_(feed) {
    core_uris_ = snapshot_core_uris();
    check_graph("");
    dest_ = nh.advertise<geometry_msgs::PoseStamped>(kGoal, 1, false);
    point_ = nh.advertise<geometry_msgs::Point>(kPoint, 1, false);
    marker_ = nh.advertise<visualization_msgs::Marker>(kMarker, 1, false);
    goal_watch_ = nh.subscribe<geometry_msgs::PoseStamped>(
        kGoal, 8, &Shuttle::on_goal_seen, this, ros::TransportHints().tcpNoDelay());
    owner_ = ros::this_node::getName();

    double deadline = mono_now() + 3.0;
    while (mono_now() < deadline && ros::ok() && !g_sigint && !planner_connected()) {
      sleep_sec(0.05);
    }
    audit();
  }

  ~Shuttle() { close(); }

  void close() {
    if (closed_) return;
    closed_ = true;
    goal_watch_.shutdown();
    dest_.shutdown();
    point_.shutdown();
    marker_.shutdown();
  }

  bool planner_connected() const {
    std::string uri = ros::XMLRPCManager::instance()->getServerURI();
    std::string host;
    int port = 0;
    if (!parse_http_uri(uri, host, port)) return false;
    XmlRpc::XmlRpcClient client(host.c_str(), port);
    XmlRpc::XmlRpcValue params, resp;
    params[0] = owner_;
    bool ok = client.execute("getBusInfo", params, resp);
    client.close();
    if (!ok || resp.getType() != XmlRpc::XmlRpcValue::TypeArray || resp.size() < 3) return false;
    if (static_cast<int>(resp[0]) != 1) return false;
    XmlRpc::XmlRpcValue& info = resp[2];
    if (info.getType() != XmlRpc::XmlRpcValue::TypeArray) return false;
    for (int i = 0; i < info.size(); ++i) {
      XmlRpc::XmlRpcValue& e = info[i];
      if (e.getType() != XmlRpc::XmlRpcValue::TypeArray || e.size() < 5) continue;
      if (e[1].getType() != XmlRpc::XmlRpcValue::TypeString ||
          e[2].getType() != XmlRpc::XmlRpcValue::TypeString ||
          e[4].getType() != XmlRpc::XmlRpcValue::TypeString) {
        continue;
      }
      std::string peer = static_cast<std::string>(e[1]);
      std::string dir = static_cast<std::string>(e[2]);
      std::string topic = static_cast<std::string>(e[4]);
      bool connected = true;
      if (e.size() >= 6) {
        if (e[5].getType() == XmlRpc::XmlRpcValue::TypeBoolean) {
          connected = static_cast<bool>(e[5]);
        } else if (e[5].getType() == XmlRpc::XmlRpcValue::TypeInt) {
          connected = (static_cast<int>(e[5]) != 0);
        }
      }
      if (peer == kPlanner && (dir == "o" || dir == "b") && topic == kGoal && connected) {
        return true;
      }
    }
    return false;
  }

  void audit() {
    check_graph(owner_);
    verify_core_uris(core_uris_);
    check(planner_connected(), "规划器 /global_planning_node 尚未建立目标点连接");
    last_graph_ = mono_now();
  }

  void show(const Vec3& p, double yaw) {
    geometry_msgs::Point pt;
    pt.x = p.x;
    pt.y = p.y;
    pt.z = p.z;
    point_.publish(pt);

    visualization_msgs::Marker m;
    m.header.frame_id = "camera_init";
    m.header.stamp = ros::Time::now();
    m.type = visualization_msgs::Marker::SPHERE;
    m.action = visualization_msgs::Marker::ADD;
    m.pose = make_goal_msg(p, yaw).pose;
    m.scale.x = m.scale.y = m.scale.z = 0.5;
    m.color.g = 1.0f;
    m.color.a = 1.0f;
    marker_.publish(m);
  }

  void stop() {
    bool expected = false;
    if (cancel_.compare_exchange_strong(expected, true)) {
      std::cout << "已取消后续目标。已发目标仍可能继续执行（如需立即接管请拨回 ACRO）。" << std::endl;
    }
  }

  void clear_cancel() { cancel_.store(false); }

  bool execute(const Options& opt_in, double dwell = 0.8) {
    Options opt = validate_options(opt_in);
    {
      std::lock_guard<std::recursive_mutex> lk(feed_.mutex());
      feed_.clear_fault();
      Snapshot s = feed_.snapshot(FlightReq::GuidedArmed);
      feed_.set_armed_check(true, s.pos.z);
    }
    struct Guard {
      Feed& f;
      ~Guard() { f.set_armed_check(false); }
    } guard{feed_};

    auto [p0, yaw0] = hover(dwell);
    feed_.update_start_z(p0.z);
    auto [leg_b, leg_a] = compute_endpoints(p0, yaw0, opt);

    std::string root = results_root();
    mkdir_p(root);
    std::string dir_tpl = root + "/shuttle_XXXXXX";
    std::vector<char> buf(dir_tpl.begin(), dir_tpl.end());
    buf.push_back('\0');
    check(::mkdtemp(buf.data()) != nullptr, "无法创建日志目录");
    std::string csv_path = std::string(buf.data()) + "/log.csv";
    std::cout << "日志: " << csv_path << std::endl;

    std::ofstream ofs(csv_path);
    check(ofs.is_open(), "无法写入日志文件: " + csv_path);
    ofs << "stamp,elapsed,cycle,leg,tx,ty,tz,x,y,z,xy_error,dz,speed,planner,ctrl,error,retries\n";
    ofs << std::fixed << std::setprecision(6);

    const std::array<std::pair<const char*, GoalTarget>, 2> legs = {{{"B", leg_b}, {"A", leg_a}}};
    for (int cycle = 1; cycle <= opt.cycles; ++cycle) {
      for (const auto& item : legs) {
        if (g_sigint) stop();
        if (cancel_.load() || !run_leg(cycle, item.first, item.second, opt.pause, ofs)) {
          return false;
        }
      }
    }
    std::cout << "往复完成，无人机已在原点悬停。请飞手拨回 ACRO 手动降落。" << std::endl;
    return true;
  }

 private:
  void on_goal_seen(const geometry_msgs::PoseStamped::ConstPtr& m) {
    GoalSig sig = goal_signature(*m);
    {
      std::lock_guard<std::mutex> lk(own_mtx_);
      for (const auto& s : own_goals_) {
        if (s == sig) return;
      }
    }
    char buf[160];
    std::snprintf(buf, sizeof(buf),
                  "检测到外部注入目标点 (%.2f,%.2f,%.2f)，已中止后续任务",
                  m->pose.position.x, m->pose.position.y, m->pose.position.z);
    feed_.report_external_fault(buf);
  }

  Snapshot sample(bool check_z, double z_ref) {
    check(ros::ok(), "ROS 已退出");
    if (mono_now() - last_graph_ >= 0.25) {
      audit();
    }
    Snapshot s = feed_.snapshot(FlightReq::GuidedArmed);
    if (check_z) {
      double dz = s.pos.z - z_ref;
      if (std::abs(dz) > kMaxAltitudeDev) {
        char buf[96];
        std::snprintf(buf, sizeof(buf), "高度偏差 %+.3f m 超过 0.40 m", dz);
        throw std::runtime_error(buf);
      }
    }
    return s;
  }

  std::pair<Vec3, double> hover(double dwell) {
    audit();
    Snapshot s0 = sample(false, 0.0);
    Vec3 p0 = s0.pos;
    double start = mono_now();
    while (true) {
      if (g_sigint) stop();
      check(!cancel_.load(), "已取消");
      Snapshot s = sample(false, 0.0);
      double drift = dist3(s.pos, p0);
      if (!(s.ctrl == 1 && s.planner == 1 && drift < 0.08)) {
        char buf[128];
        std::snprintf(buf, sizeof(buf),
                      "起点未稳定 ctrl=%d planner=%d drift=%.3f m",
                      s.ctrl, s.planner, drift);
        throw std::runtime_error(buf);
      }
      if (mono_now() - start >= dwell) {
        return {s.pos, s.yaw};
      }
      sleep_sec(0.05);
    }
  }

  bool send_goal(const GoalTarget& target, const std::pair<uint64_t, uint64_t>& counts) {
    audit();
    geometry_msgs::PoseStamped msg;
    {
      std::lock_guard<std::recursive_mutex> lk(feed_.mutex());
      if (g_sigint) stop();
      if (cancel_.load()) return false;
      Snapshot s = sample(true, target.pos.z);
      check(s.planner == 1 && s.ctrl == 1, "发送前控制器或规划器已离开空闲状态");
      check(counts == feed_.counters(), "规划器状态已变化，不重复设点");
      check(planner_connected(), "目标连接已中断");
      msg = make_goal_msg(target.pos, target.yaw);
      {
        std::lock_guard<std::mutex> olk(own_mtx_);
        own_goals_.push_back(goal_signature(msg));
        if (own_goals_.size() > 32) own_goals_.pop_front();
      }
    }
    // Publish outside own_mtx_ / feed_.mutex() to guarantee zero deadlock on intra-process delivery
    dest_.publish(msg);
    show(target.pos, target.yaw);
    char buf[96];
    std::snprintf(buf, sizeof(buf), "已发目标 (%.3f, %.3f, %.3f)",
                  target.pos.x, target.pos.y, target.pos.z);
    std::cout << buf << std::endl;
    return true;
  }

  bool run_leg(int cycle, const char* side, const GoalTarget& target, double pause, std::ofstream& ofs) {
    auto counts = feed_.counters();
    double start = mono_now();
    if (!send_goal(target, counts)) return false;

    int retries = 0;
    bool has_stable = false;
    double stable_t = 0.0;
    Vec3 anchor;
    bool ack = false;
    std::pair<int, int> last_pair{-999, -999};

    while (true) {
      if (g_sigint) stop();
      Snapshot s = sample(true, target.pos.z);
      double t = mono_now();
      double xy = dist2(s.pos, target.pos);
      double dz = s.pos.z - target.pos.z;
      std::pair<int, int> cur_pair{s.planner, s.ctrl};

      if (cur_pair != last_pair) {
        char buf[160];
        std::snprintf(buf, sizeof(buf),
                      "第%d圈/%s planner=%s ctrl=%d xy=%.3fm dz=%+.3fm",
                      cycle, side, planner_mode_name(s.planner).c_str(), s.ctrl, xy, dz);
        std::cout << buf << std::endl;
        last_pair = cur_pair;
      }

      ofs << ros::Time::now().toSec() << ',' << (t - start) << ',' << cycle << ',' << side << ','
          << target.pos.x << ',' << target.pos.y << ',' << target.pos.z << ','
          << s.pos.x << ',' << s.pos.y << ',' << s.pos.z << ','
          << xy << ',' << dz << ',' << s.speed << ','
          << s.planner << ',' << s.ctrl << ','
          << (s.has_err ? std::to_string(s.err) : "") << ',' << retries << '\n';
      ofs.flush();

      check(t - start < kLegTimeoutSec, "单程超过 15 s，停止后续目标");
      auto cur_counts = feed_.counters();
      ack = ack || (counts != cur_counts);
      if (!ack && t - start >= 1.5 * (retries + 1)) {
        if (cancel_.load()) return false;
        check(retries == 0 && s.planner == 1 && s.ctrl == 1 && (!s.has_err || s.err == 0),
              "未收到规划响应");
        if (!send_goal(target, counts)) return false;
        ++retries;
      }

      if (ack && cur_counts.second != counts.second && s.planner == 1 && s.ctrl == 1 &&
          xy <= 0.35 && s.speed < 0.25) {
        if (!has_stable) {
          has_stable = true;
          stable_t = t;
          anchor = s.pos;
        } else if (dist3(s.pos, anchor) >= 0.08) {
          stable_t = t;
          anchor = s.pos;
        } else if (t - stable_t >= pause) {
          return true;
        }
      } else {
        has_stable = false;
      }

      double dt = 0.05 - (mono_now() - t);
      sleep_sec(std::max(0.001, dt));
    }
  }

  Feed& feed_;
  ros::Publisher dest_, point_, marker_;
  ros::Subscriber goal_watch_;
  std::string owner_;
  std::map<std::string, std::string> core_uris_;
  std::atomic<bool> cancel_{false};
  std::mutex own_mtx_;
  std::deque<GoalSig> own_goals_;
  double last_graph_ = 0.0;
  bool closed_ = false;
};

inline void print_preview_box(const Feed& feed, const Vec3& p, const Options& opt, const Vec3& b) {
  std::cout << "========================================================" << std::endl;
  std::cout << "状态: " << feed.status_string() << std::endl;
  char buf[256];
  std::snprintf(buf, sizeof(buf),
                "参数: 距离=%.2f m (短距上限 1.0 m) | 往复=%d 次 | 方向=%s(%+.1f°) | 停顿=%.1f s | 偏航=%s",
                opt.distance, opt.cycles, opt.frame.c_str(), opt.heading_deg, opt.pause, opt.yaw_mode.c_str());
  std::cout << buf << std::endl;
  std::snprintf(buf, sizeof(buf),
                "起点 A: (%.3f, %.3f, %.3f)  [锁定当前高度 Z=%.3f m]",
                p.x, p.y, p.z, p.z);
  std::cout << buf << std::endl;
  std::snprintf(buf, sizeof(buf),
                "终点 B: (%.3f, %.3f, %.3f)  [已推送至 GUI 绿色球预览]",
                b.x, b.y, b.z);
  std::cout << buf << std::endl;
  std::cout << "========================================================" << std::endl;
}

inline size_t current_rss_kb() {
  std::ifstream ifs("/proc/self/status");
  std::string line;
  while (std::getline(ifs, line)) {
    if (line.rfind("VmRSS:", 0) == 0) {
      std::istringstream iss(line.substr(6));
      size_t kb = 0;
      iss >> kb;
      return kb;
    }
  }
  return 0;
}

}  // namespace ljt
