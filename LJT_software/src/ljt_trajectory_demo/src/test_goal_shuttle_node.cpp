#include "shuttle_core.hpp"

#include <ifaddrs.h>
#include <mavros_msgs/PositionTarget.h>
#include <ros/package.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/PointField.h>

namespace {

using namespace ljt;

std::string read_symlink(const std::string& p) {
  char buf[256];
  ssize_t n = ::readlink(p.c_str(), buf, sizeof(buf) - 1);
  if (n <= 0) return "";
  buf[n] = '\0';
  return std::string(buf);
}

void verify_isolated_namespace() {
  const char* master = std::getenv("ROS_MASTER_URI");
  const char* parent_net = std::getenv("PARENT_NET");
  std::string cur_net = read_symlink("/proc/self/ns/net");
  check(master && std::string(master) == "http://127.0.0.1:21457",
        "Use run_sim.sh in the private test namespace (ROS_MASTER_URI mismatch)");
  check(parent_net && cur_net != std::string(parent_net),
        "Use run_sim.sh in the private test namespace (netns mismatch)");

  struct ifaddrs* ifa = nullptr;
  check(::getifaddrs(&ifa) == 0 && ifa != nullptr, "getifaddrs failed");
  std::set<std::string> names;
  for (auto* p = ifa; p != nullptr; p = p->ifa_next) {
    if (p->ifa_name) names.insert(p->ifa_name);
  }
  ::freeifaddrs(ifa);
  check(names.size() == 1 && *names.begin() == "lo",
        "Isolated namespace must only have loopback interface lo");
}

sensor_msgs::PointCloud2 make_cloud(const std::vector<std::array<float, 3>>& pts) {
  sensor_msgs::PointCloud2 cloud;
  cloud.header.frame_id = "world";
  cloud.header.stamp = ros::Time::now();
  cloud.height = 1;
  cloud.width = static_cast<uint32_t>(pts.size());
  cloud.is_bigendian = false;
  cloud.point_step = 12;
  cloud.row_step = cloud.point_step * cloud.width;
  cloud.is_dense = true;
  cloud.fields.resize(3);
  const char* names[3] = {"x", "y", "z"};
  for (int i = 0; i < 3; ++i) {
    cloud.fields[i].name = names[i];
    cloud.fields[i].offset = i * 4;
    cloud.fields[i].datatype = sensor_msgs::PointField::FLOAT32;
    cloud.fields[i].count = 1;
  }
  cloud.data.resize(cloud.row_step);
  for (size_t i = 0; i < pts.size(); ++i) {
    std::memcpy(&cloud.data[i * 12], pts[i].data(), 12);
  }
  return cloud;
}

int run_competitor(int argc, char** argv) {
  ros::init(argc, argv, "ljt_fake_competitor");
  ros::NodeHandle nh;
  auto pub = nh.advertise<geometry_msgs::PoseStamped>(kGoal, 1);
  ros::spin();
  return 0;
}

int run_sensor(int argc, char** argv, const std::string& out_dir, const std::string& name) {
  ros::init(argc, argv, name);
  ros::NodeHandle nh;

  nav_msgs::Odometry od;
  od.header.frame_id = "world";
  od.pose.pose.position.x = 0.0;
  od.pose.pose.position.y = 0.0;
  od.pose.pose.position.z = 1.65;
  od.pose.pose.orientation.w = std::sqrt(0.5);
  od.pose.pose.orientation.z = std::sqrt(0.5);  // yaw = +90 deg (+Y body forward)

  std::vector<std::array<float, 3>> ground_pts;
  for (int x = -4; x <= 4; ++x) {
    for (int y = -4; y <= 4; ++y) {
      ground_pts.push_back({static_cast<float>(x), static_cast<float>(y), 0.0f});
    }
  }
  auto base_cloud = make_cloud(ground_pts);

  ros::Publisher pub_state, pub_rogue, pub_raw, pub_cloud, pub_grid, pub_odom;
  std::vector<ros::Subscriber> subs;
  std::mutex cmd_mtx;
  bool has_cmd = false;
  mavros_msgs::PositionTarget last_cmd;
  bool rogue_sent = false;

  if (name == "mavros") {
    pub_state = nh.advertise<mavros_msgs::State>(kState, 2);
    // Mirror stock /mavros: guided_target plugin silently advertises /move_base_simple/goal
    pub_rogue = nh.advertise<geometry_msgs::PoseStamped>(kGoal, 2);
    subs.push_back(nh.subscribe<mavros_msgs::PositionTarget>(
        kOut, 1, +[](const mavros_msgs::PositionTarget::ConstPtr&) {}));
  } else if (name == "laserMapping") {
    pub_raw = nh.advertise<nav_msgs::Odometry>("/Odometry", 2);
    pub_cloud = nh.advertise<sensor_msgs::PointCloud2>("/cloud_registered", 2);
  } else if (name == "tobe_grid") {
    subs.push_back(nh.subscribe<sensor_msgs::PointCloud2>(
        "/cloud_registered", 1, +[](const sensor_msgs::PointCloud2::ConstPtr&) {}));
    subs.push_back(nh.subscribe<nav_msgs::Odometry>(
        kOdom, 1, +[](const nav_msgs::Odometry::ConstPtr&) {}));
    pub_grid = nh.advertise<mapmsgs::mapodom>(kMap, 2);
  } else if (name == "odom_frequency_conversion") {
    subs.push_back(nh.subscribe<nav_msgs::Odometry>(
        "/Odometry", 1, +[](const nav_msgs::Odometry::ConstPtr&) {}));
    subs.push_back(nh.subscribe<mavros_msgs::PositionTarget>(
        kOut, 1, [&](const mavros_msgs::PositionTarget::ConstPtr& m) {
          std::lock_guard<std::mutex> lk(cmd_mtx);
          last_cmd = *m;
          has_cmd = true;
        }));
    pub_odom = nh.advertise<nav_msgs::Odometry>(kOdom, 2);
  } else {
    throw std::runtime_error("Unknown sensor: " + name);
  }

  ros::AsyncSpinner spinner(1);
  spinner.start();
  double prev = mono_now();

  while (ros::ok()) {
    double t = mono_now();
    double dt = std::min(t - prev, 0.04);
    prev = t;
    od.header.stamp = ros::Time::now();

    if (name == "mavros") {
      bool guided = path_exists(out_dir + "/guided");
      mavros_msgs::State st;
      st.header.stamp = ros::Time::now();
      st.connected = true;
      st.armed = guided;
      st.mode = guided ? "GUIDED" : "ACRO";
      pub_state.publish(st);

      bool want_rogue = path_exists(out_dir + "/rogue_goal");
      if (want_rogue && !rogue_sent) {
        pub_rogue.publish(make_goal_msg(Vec3{0.8, 0.8, 1.65}, 0.0));
        rogue_sent = true;
      } else if (!want_rogue) {
        rogue_sent = false;
      }
    } else if (name == "laserMapping") {
      pub_raw.publish(od);
      base_cloud.header.stamp = ros::Time::now();
      pub_cloud.publish(base_cloud);
    } else if (name == "tobe_grid") {
      mapmsgs::mapodom mo;
      mo.header.stamp = ros::Time::now();
      mo.Odometry = od;
      if (path_exists(out_dir + "/obstacle")) {
        std::ifstream ifs(out_dir + "/wall_point");
        float wx = 0.0f, wy = 0.0f, wz = 0.0f;
        ifs >> wx >> wy >> wz;
        mo.pointcloud = make_cloud({{wx, wy, wz}});
      } else {
        base_cloud.header.stamp = ros::Time::now();
        mo.pointcloud = base_cloud;
      }
      pub_grid.publish(mo);
    } else {
      bool apply_cmd = false;
      mavros_msgs::PositionTarget cmd;
      {
        std::lock_guard<std::mutex> lk(cmd_mtx);
        if (has_cmd && last_cmd.type_mask == 0) {
          cmd = last_cmd;
          apply_cmd = true;
        }
      }
      if (apply_cmd) {
        auto step_axis = [&](double& q, double& v, double target_q, double target_v) {
          v += (30.0 * (target_q - q) + 9.0 * (target_v - v)) * dt;
          q += v * dt;
        };
        step_axis(od.pose.pose.position.x, od.twist.twist.linear.x, cmd.position.x, cmd.velocity.x);
        step_axis(od.pose.pose.position.y, od.twist.twist.linear.y, cmd.position.y, cmd.velocity.y);
        step_axis(od.pose.pose.position.z, od.twist.twist.linear.z, cmd.position.z, cmd.velocity.z);
      } else {
        // Realistic 100 Hz finite-diff hover velocity noise (~0.11 m/s)
        od.twist.twist.linear.x = 0.09;
        od.twist.twist.linear.y = 0.06;
        od.twist.twist.linear.z = 0.02;
      }
      if (!path_exists(out_dir + "/drop")) {
        pub_odom.publish(od);
      }
    }
    sleep_sec(name == "odom_frequency_conversion" ? 0.01 : 0.06);
  }
  spinner.stop();
  return 0;
}

pid_t spawn_logged(const std::vector<std::string>& args, const std::string& log_path,
                   std::vector<pid_t>& children) {
  int fd = ::open(log_path.c_str(), O_CREAT | O_WRONLY | O_TRUNC, 0644);
  check(fd >= 0, "Cannot open log: " + log_path);
  pid_t pid = ::fork();
  check(pid >= 0, "fork failed");
  if (pid == 0) {
    ::setsid();
    ::dup2(fd, STDOUT_FILENO);
    ::dup2(fd, STDERR_FILENO);
    ::close(fd);
    std::vector<char*> cargs;
    for (const auto& a : args) cargs.push_back(const_cast<char*>(a.c_str()));
    cargs.push_back(nullptr);
    ::execvp(cargs[0], cargs.data());
    ::_exit(127);
  }
  ::close(fd);
  children.push_back(pid);
  return pid;
}

void kill_group(pid_t pid) {
  if (pid <= 0) return;
  ::kill(-pid, SIGINT);
  for (int i = 0; i < 30; ++i) {
    int st = 0;
    if (::waitpid(pid, &st, WNOHANG) == pid) return;
    sleep_sec(0.1);
  }
  ::kill(-pid, SIGTERM);
  for (int i = 0; i < 15; ++i) {
    int st = 0;
    if (::waitpid(pid, &st, WNOHANG) == pid) return;
    sleep_sec(0.1);
  }
  ::kill(-pid, SIGKILL);
  ::waitpid(pid, nullptr, 0);
}

void touch_file(const std::string& p) {
  std::ofstream ofs(p);
}

template <typename Pred>
void wait_until(Pred pred, double timeout_sec, const std::string& out_dir) {
  double end = mono_now() + timeout_sec;
  while (!pred()) {
    check(mono_now() < end, "Timed out. Inspect " + out_dir);
    sleep_sec(0.05);
  }
}

int run_tests(int argc, char** argv, const std::string& out_dir) {
  std::vector<pid_t> children;
  struct Cleaner {
    std::vector<pid_t>& ch;
    ~Cleaner() {
      for (auto it = ch.rbegin(); it != ch.rend(); ++it) {
        kill_group(*it);
      }
    }
  } cleaner{children};

  std::string self_exe = resolve_realpath("/proc/self/exe");
  std::string prod_exe = self_exe.substr(0, self_exe.rfind('/') + 1) + "goal_shuttle_node";

  // 1. Verify distance cap strictly rejects 2.0 m and accepts 0.5~1.0 m
  {
    Options bad;
    bad.distance = 2.0;
    bool rejected = false;
    try {
      validate_options(bad);
    } catch (const std::exception&) {
      rejected = true;
    }
    check(rejected, "2.0 m distance was NOT rejected!");
    Options ok1;
    ok1.distance = 1.0;
    validate_options(ok1);
    Options ok2;
    ok2.distance = 0.8;
    validate_options(ok2);
  }

  ros::init(argc, argv, "test_goal_shuttle_cpp", ros::init_options::NoSigintHandler);
  ros::NodeHandle nh;
  ros::AsyncSpinner spinner(1);
  spinner.start();

  // Prepare isolated vendor global_planning.launch with reduced RRT pool (50000)
  std::string gcopter_path = ros::package::getPath("gcopter");
  check(!gcopter_path.empty(), "Cannot resolve gcopter package path");
  std::string vendor_launch = gcopter_path + "/launch/global_planning.launch";
  std::ifstream ifs(vendor_launch);
  check(ifs.is_open(), "Cannot open vendor global_planning.launch");
  std::stringstream ss;
  ss << ifs.rdbuf();
  std::string xml = ss.str();
  size_t pos = xml.find("10000000");
  check(pos != std::string::npos, "Check vendor RRT pool");
  xml.replace(pos, 8, "50000");
  std::string iso_launch = out_dir + "/isolated_planner.launch";
  {
    std::ofstream ofs(iso_launch);
    ofs << xml;
  }

  spawn_logged({"roslaunch", iso_launch}, out_dir + "/planner.log", children);
  spawn_logged({"roslaunch", "gcopter", "traj.launch"}, out_dir + "/traj.log", children);
  spawn_logged({"roslaunch", "posctrl", "posctrl.launch"}, out_dir + "/posctrl.log", children);
  for (const char* s : {"mavros", "laserMapping", "tobe_grid", "odom_frequency_conversion"}) {
    spawn_logged({self_exe, out_dir, s}, out_dir + "/" + s + ".log", children);
  }

  Feed feed(nh);
  // Wait for /planner_state before starting goal_rc_node (mirrors real ROFLY boot order)
  wait_until([&]() { int p = -1; return feed.raw_plan(p); }, 20.0, out_dir);
  spawn_logged({"roslaunch", "goal_rc", "goal_rc.launch"}, out_dir + "/goal_rc.log", children);

  wait_until([&]() {
    try {
      auto g = check_chain();
      feed.snapshot(FlightReq::DisarmedAcro);
      return rc_online(&g) && g.pubs.count(kGoal) && vec_contains(g.pubs.at(kGoal), kMavros);
    } catch (...) {
      return false;
    }
  }, 24.0, out_dir);

  std::cout << "Stock-like stack online (C++ harness): " << feed.status_string() << std::endl;

  // Test production C++ binary `status` & `preview` read-only while stack is running
  {
    int rc1 = ::system((prod_exe + " status").c_str());
    check(rc1 == 0, "Production C++ status failed");
    int rc2 = ::system((prod_exe + " preview 1.0 body").c_str());
    check(rc2 == 0, "Production C++ preview 1.0 failed");
    int rc3 = ::system((prod_exe + " preview 2.0 body >/dev/null 2>&1").c_str());
    check(rc3 != 0, "Production C++ preview 2.0 should be rejected");
  }

  // Simulate pilot switching to GUIDED in air without stopping stock stack
  touch_file(out_dir + "/guided");
  wait_until([&]() { int c = -1; return feed.raw_ctrl(c) && c == 1; }, 15.0, out_dir);
  sleep_sec(0.3);

  bool stopped = stop_goal_rc_if_running(&feed);
  check(stopped, "Expected /goal_rc_node to be auto-stopped");
  {
    auto g = query_graph();
    check(g.pubs.count(kGoal) && g.pubs.at(kGoal).size() == 1 && g.pubs.at(kGoal)[0] == kMavros,
          "Expected only silent /mavros remaining on GOAL");
  }

  // Verify non-MAVROS competitor is blocked
  {
    pid_t cpid = spawn_logged({self_exe, out_dir, "__competitor__"}, out_dir + "/competitor.log", children);
    wait_until([&]() {
      auto g = query_graph();
      return g.pubs.count(kGoal) && vec_contains(g.pubs.at(kGoal), "/ljt_fake_competitor");
    }, 10.0, out_dir);
    bool blocked = false;
    try {
      check_graph("");
    } catch (const std::exception& e) {
      blocked = std::string(e.what()).find(kGoal) != std::string::npos;
    }
    check(blocked, "Competitor accepted!");
    kill_group(cpid);
    children.pop_back();
    wait_until([&]() {
      auto g = query_graph();
      return g.pubs.count(kGoal) && g.pubs.at(kGoal).size() == 1 && g.pubs.at(kGoal)[0] == kMavros;
    }, 10.0, out_dir);
  }

  std::mutex rec_mtx;
  std::vector<Vec3> goals;
  auto sub_goals = nh.subscribe<geometry_msgs::PoseStamped>(
      kGoal, 20, [&](const geometry_msgs::PoseStamped::ConstPtr& m) {
        std::lock_guard<std::mutex> lk(rec_mtx);
        goals.push_back(Vec3{m->pose.position.x, m->pose.position.y, m->pose.position.z});
      });

  std::vector<int> plan_tr, ctrl_tr;
  int last_p = -999, last_c = -999;
  auto sub_p = nh.subscribe<std_msgs::Int32>(kPlan, 100, [&](const std_msgs::Int32::ConstPtr& m) {
    std::lock_guard<std::mutex> lk(rec_mtx);
    if (m->data != last_p) { last_p = m->data; plan_tr.push_back(m->data); }
  });
  auto sub_c = nh.subscribe<std_msgs::Int32>(kCtrl, 100, [&](const std_msgs::Int32::ConstPtr& m) {
    std::lock_guard<std::mutex> lk(rec_mtx);
    if (m->data != last_c) { last_c = m->data; ctrl_tr.push_back(m->data); }
  });

  auto goal_count = [&]() {
    std::lock_guard<std::mutex> lk(rec_mtx);
    return goals.size();
  };

  Shuttle app(nh, feed);
  Options opt;
  opt.distance = 1.0;
  opt.cycles = 1;
  opt.frame = "body";
  opt.pause = 0.55;
  opt.heading_deg = 0.0;
  opt.yaw_mode = "hold";

  sleep_sec(0.3);
  check(goal_count() == 0, "Goal sent before execute");
  check(app.execute(opt), "1.0m round trip incomplete");
  {
    std::lock_guard<std::mutex> lk(rec_mtx);
    check(std::find(plan_tr.begin(), plan_tr.end(), 2) != plan_tr.end() &&
              std::find(plan_tr.begin(), plan_tr.end(), 5) != plan_tr.end() &&
              !plan_tr.empty() && plan_tr.back() == 1,
          "Missing planning transitions");
    check(std::count(ctrl_tr.begin(), ctrl_tr.end(), 2) >= 2 && !ctrl_tr.empty() && ctrl_tr.back() == 1,
          "Missing control transitions");
    check(goals.size() == 2 &&
              dist3(goals[0], Vec3{0.0, 1.0, 1.65}) < 0.01 &&
              dist3(goals[1], Vec3{0.0, 0.0, 1.65}) < 0.01,
          "Unexpected 1.0m shuttle goals");
  }

  // Preview must not send to GOAL; stop cancels subsequent legs
  app.show(Vec3{0.0, 0.0, 1.65}, 0.0);
  sleep_sec(0.15);
  check(goal_count() == 2, "Preview published a goal");

  std::thread cancel_thr([&]() {
    wait_until([&]() { return goal_count() == 3; }, 10.0, out_dir);
    app.stop();
  });
  Options stop_opt;
  stop_opt.distance = 0.8;
  stop_opt.cycles = 2;
  stop_opt.frame = "world";
  stop_opt.pause = 0.5;
  check(!app.execute(stop_opt), "stop ignored");
  cancel_thr.join();
  check(goal_count() == 3, "stop sent another leg");
  app.clear_cancel();

  auto run_fault = [&](const std::string& name, const std::string& expected_sub) {
    size_t before = goal_count();
    bool caught = false;
    try {
      app.execute(opt);
    } catch (const std::exception& exc) {
      std::cout << name << " " << exc.what() << std::endl;
      check(std::string(exc.what()).find(expected_sub) != std::string::npos, exc.what());
      caught = true;
    }
    check(caught, "Fault ignored: " + name);
    sleep_sec(0.2);
    check(goal_count() >= before + 1, "Expected leg to start before fault");
  };

  // Obstacle error guard (wall at 1.0m ahead in +Y)
  {
    Vec3 cur;
    double cy = 0.0, cs = 0.0;
    check(feed.get_valid_odom(cur, cy, cs), "Missing odom before obstacle test");
    {
      std::ofstream ofs(out_dir + "/wall_point");
      ofs << cur.x << " " << (cur.y + 1.0) << " " << cur.z << "\n";
    }
    touch_file(out_dir + "/obstacle");
    sleep_sec(0.35);
    run_fault("obstacle_error_guard", "障碍");
    ::unlink((out_dir + "/obstacle").c_str());
    wait_until([&]() { uint64_t pts = 0; return feed.raw_map_points(pts) && pts > 1; }, 5.0, out_dir);
    check(!feed.fault().empty(), "fault should remain visible until next execute");
  }

  // Rogue external /mavros goal injection guard
  {
    size_t before_rogue = goal_count();
    std::thread rogue_thr([&]() {
      wait_until([&]() { return goal_count() > before_rogue; }, 10.0, out_dir);
      sleep_sec(0.25);
      touch_file(out_dir + "/rogue_goal");
    });
    run_fault("rogue_mavros_goal_guard", "外部注入目标点");
    rogue_thr.join();
    ::unlink((out_dir + "/rogue_goal").c_str());
    wait_until([&]() {
      int p = -1, c = -1;
      return feed.raw_plan(p) && feed.raw_ctrl(c) && p == 1 && c == 1;
    }, 18.0, out_dir);
  }

  // Odom dropout guard reusing the same Feed
  {
    size_t before_drop = goal_count();
    std::thread drop_thr([&]() {
      wait_until([&]() { return goal_count() > before_drop; }, 10.0, out_dir);
      sleep_sec(0.35);
      touch_file(out_dir + "/drop");
    });
    run_fault("odom_dropout_guard", kOdom);
    drop_thr.join();
    ::unlink((out_dir + "/drop").c_str());
    wait_until([&]() {
      int p = -1, c = -1;
      return feed.raw_plan(p) && feed.raw_ctrl(c) && p == 1 && c == 1;
    }, 18.0, out_dir);
  }

  // Test production C++ binary `restore` in ground disarmed ACRO
  ::unlink((out_dir + "/guided").c_str());
  wait_until([&]() { int c = -1; return feed.raw_ctrl(c) && c == 0; }, 10.0, out_dir);
  app.close();
  wait_until([&]() {
    auto g = query_graph();
    return g.pubs.count(kGoal) && g.pubs.at(kGoal).size() == 1 && g.pubs.at(kGoal)[0] == kMavros;
  }, 10.0, out_dir);

  int rc_restore = ::system((prod_exe + " restore").c_str());
  check(rc_restore == 0, "Production C++ restore failed");
  check_graph(kRc);

  // Gracefully shut down restored /goal_rc_node
  stop_goal_rc_if_running();

  std::string summary =
      "{\"distance_cap_rejects_2m\":\"PASS\","
      "\"mavros_silent_coexist_and_auto_stop_rc\":\"PASS\","
      "\"non_mavros_competitor_guard\":\"PASS\","
      "\"shuttle_1m_any_height\":\"PASS\","
      "\"preview_and_stop\":\"PASS\","
      "\"obstacle_error_guard\":\"PASS\","
      "\"rogue_mavros_goal_guard\":\"PASS\","
      "\"odom_dropout_guard\":\"PASS\","
      "\"fault_recovery_reuse_feed\":\"PASS\","
      "\"goal_rc_restore\":\"PASS\","
      "\"cpp_test_rss_mib\":" + std::to_string(current_rss_kb() / 1024.0) + "}";
  std::cout << summary << std::endl;
  {
    std::ofstream ofs(out_dir + "/summary.json");
    ofs << summary << "\n";
  }

  spinner.stop();
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    verify_isolated_namespace();
    check(argc >= 2, "Expected output directory argument");
    std::string out_dir = argv[1];
    if (argc >= 3) {
      std::string role = argv[2];
      if (role == "__competitor__") return run_competitor(argc, argv);
      return run_sensor(argc, argv, out_dir, role);
    }
    return run_tests(argc, argv, out_dir);
  } catch (const std::exception& exc) {
    std::cerr << "TEST FAILED: " << exc.what() << std::endl;
    return 1;
  }
}
