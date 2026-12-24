#include "shuttle_core.hpp"

#include <sstream>

namespace {

using namespace ljt;

Options parse_pos_args(const std::vector<std::string>& pos_args, const Options& defaults, bool allow_cycles) {
  std::vector<std::string> args = pos_args;
  Options opt = defaults;
  if (!args.empty() && (args.back() == "body" || args.back() == "world")) {
    opt.frame = args.back();
    args.pop_back();
  }
  check(args.size() <= (allow_cycles ? 2u : 1u), "位置参数过多，用法: [距离m(0.5~1.0)] [往复次数] [body|world]");
  if (!args.empty()) {
    opt.distance = std::stod(args[0]);
  }
  if (allow_cycles && args.size() > 1) {
    opt.cycles = std::stoi(args[1]);
  }
  return validate_options(opt);
}

bool read_confirm_line(std::string& out) {
  out.clear();
  char ch = 0;
  while (!g_sigint && ros::ok()) {
    ssize_t n = ::read(STDIN_FILENO, &ch, 1);
    if (n == 1) {
      if (ch == '\n') return true;
      if (ch != '\r') out.push_back(ch);
    } else if (n == 0) {
      return false;  // EOF
    } else {
      if (errno == EINTR) return false;
      return false;
    }
  }
  return false;
}

bool confirm_and_run(Shuttle& app, Feed& feed, const Options& opt) {
  app.audit();
  Snapshot s = feed.snapshot(FlightReq::GuidedArmed);
  check(s.planner == 1 && s.ctrl == 1,
        "请先确认 GUIDED 原地稳悬 (planner=" + std::to_string(s.planner) +
            ", ctrl=" + std::to_string(s.ctrl) + ")");
  auto leg_b = compute_endpoints(s.pos, s.yaw, opt).first;
  app.show(leg_b.pos, leg_b.yaw);
  print_preview_box(feed, s.pos, opt, leg_b.pos);

  std::cout << "核对起终点与净空无误后，按 Enter 直接开飞（输入其他字符或 Ctrl+C 取消）: " << std::flush;
  g_sigint = 0;
  std::string ans;
  bool got_line = read_confirm_line(ans);
  if (!got_line || !ans.empty() || g_sigint) {
    std::cout << "\n已取消，未发送任何飞行目标。" << std::endl;
    g_sigint = 0;
    return false;
  }

  app.clear_cancel();
  g_sigint = 0;
  try {
    return app.execute(opt);
  } catch (const std::exception& exc) {
    std::cout << "任务终止，已停止后续设点（已发目标仍可能继续执行，必要时请拨回 ACRO 接管）: "
              << exc.what() << std::endl;
    return false;
  }
}

std::vector<std::string> split_ws(const std::string& s) {
  std::istringstream iss(s);
  std::vector<std::string> out;
  std::string tok;
  while (iss >> tok) out.push_back(tok);
  return out;
}

void print_usage() {
  std::cout << "用法: shuttle.sh [go [米(0.5~1.0)] [次数] [body|world] | console | preview | status | watch | restore | test]\n"
            << "可选参数: --distance <0.5~1.0> --cycles <1~10> --pause <0.5~5.0> "
            << "--heading-deg <deg> --frame <body|world> --yaw-mode <hold|toward_goal>" << std::endl;
}

}  // namespace

int main(int argc, char** argv) {
  install_sigint_handler();

  // Filter ROS remapping args first via ros::init
  ros::init(argc, argv, "ljt_goal_shuttle",
            ros::init_options::AnonymousName | ros::init_options::NoSigintHandler);

  std::string mode = "go";
  Options defaults;
  std::vector<std::string> positional;
  bool mode_set = false;

  try {
    for (int i = 1; i < argc; ++i) {
      std::string arg = argv[i];
      if (arg == "-h" || arg == "--help") {
        print_usage();
        return 0;
      } else if (arg == "--watch") {
        mode = "watch";
        mode_set = true;
      } else if (arg == "--distance" && i + 1 < argc) {
        defaults.distance = std::stod(argv[++i]);
      } else if (arg == "--cycles" && i + 1 < argc) {
        defaults.cycles = std::stoi(argv[++i]);
      } else if (arg == "--pause" && i + 1 < argc) {
        defaults.pause = std::stod(argv[++i]);
      } else if (arg == "--heading-deg" && i + 1 < argc) {
        defaults.heading_deg = std::stod(argv[++i]);
      } else if (arg == "--frame" && i + 1 < argc) {
        defaults.frame = argv[++i];
      } else if (arg == "--yaw-mode" && i + 1 < argc) {
        defaults.yaw_mode = argv[++i];
      } else if (!arg.empty() && arg[0] == '-') {
        throw std::runtime_error("未知参数: " + arg);
      } else if (!mode_set &&
                 (arg == "go" || arg == "console" || arg == "start" ||
                  arg == "preview" || arg == "status" || arg == "watch" || arg == "restore")) {
        mode = (arg == "start") ? "console" : arg;
        mode_set = true;
      } else {
        positional.push_back(arg);
      }
    }

    check(ros::master::check(), "ROS Master 未运行");
    ros::NodeHandle nh;
    ros::AsyncSpinner spinner(1);
    spinner.start();
    Feed feed(nh);

    if (mode == "watch") {
      while (ros::ok() && !g_sigint) {
        std::cout << feed.status_string() << std::endl;
        sleep_sec(0.25);
      }
      spinner.stop();
      return 0;
    }

    feed.wait_ready(3.0);

    if (mode == "status") {
      GraphState g = query_graph();
      auto it = g.pubs.find(kGoal);
      std::vector<std::string> sources = (it != g.pubs.end()) ? it->second : std::vector<std::string>{};
      std::cout << "目标发布者: " << format_vec_str(sources) << " | " << feed.status_string() << std::endl;
      char rss_buf[64];
      std::snprintf(rss_buf, sizeof(rss_buf), "C++ 节点内存占用 (VmRSS): %.2f MiB", current_rss_kb() / 1024.0);
      std::cout << rss_buf << std::endl;
      try {
        check_chain(&g);
        std::vector<std::string> non_mavros;
        for (const auto& n : sources) {
          if (n != kMavros) non_mavros.push_back(n);
        }
        if (!(non_mavros.empty() || (non_mavros.size() == 1 && non_mavros[0] == kRc))) {
          std::cout << "未就绪：当前目标源被其他节点占用: " << format_vec_str(non_mavros) << std::endl;
        } else {
          feed.snapshot(FlightReq::ConnectedOnly);
          std::cout << "就绪：原厂 9 模块与定位/建图正常；无需关停原厂栈，手飞切 GUIDED 后直接执行 shuttle.sh go 即可（默认短距 1.0 m）。"
                    << std::endl;
        }
      } catch (const std::exception& exc) {
        std::string warn = feed.last_warn();
        std::cout << "未就绪（请先确认定位/建图正常，若 FAST-LIO 发散请重启原厂程序）: "
                  << exc.what() << (warn.empty() ? "" : " （最近告警: " + warn + "）") << std::endl;
      }
      spinner.stop();
      return 0;
    }

    if (mode == "preview") {
      Options opt = parse_pos_args(positional, defaults, false);
      Vec3 p;
      double yaw = 0.0, speed = 0.0;
      check(feed.get_valid_odom(p, yaw, speed), "无有效定位");
      auto leg_b = compute_endpoints(p, yaw, opt).first;
      char buf[256];
      std::snprintf(buf, sizeof(buf),
                    "只读预览 | 方向=%s(%+.1f°) | 距离=%.2fm (短距上限 1.0m) | A=(%.3f,%.3f,%.3f) -> B=(%.3f,%.3f,%.3f)",
                    opt.frame.c_str(), opt.heading_deg, opt.distance,
                    p.x, p.y, p.z, leg_b.pos.x, leg_b.pos.y, leg_b.pos.z);
      std::cout << buf << std::endl;
      spinner.stop();
      return 0;
    }

    bool use_sim_time = false;
    nh.param("/use_sim_time", use_sim_time, false);
    check(!use_sim_time, "实机入口不接受仿真时钟");
    ExclusiveLock lock;
    check_chain();

    if (mode == "restore") {
      restore_goal_rc(feed);
      spinner.stop();
      return 0;
    }

    if (mode == "go") {
      Options opt = parse_pos_args(positional, defaults, true);
      feed.snapshot(FlightReq::GuidedArmed);
      stop_goal_rc_if_running(&feed);
      Shuttle app(nh, feed);
      confirm_and_run(app, feed, opt);
      app.close();
      spinner.stop();
      return 0;
    }

    // Interactive console mode
    validate_options(defaults);
    stop_goal_rc_if_running(&feed);
    Shuttle app(nh, feed);
    std::cout << "命令: status | preview [米(0.5~1.0)] [body|world] | go [米(0.5~1.0)] [次数] [body|world] | quit\n"
              << "提示: 默认短距 1.0 m；输入 go 后打印 A/B 起终点并推送绿球预览，按一下 Enter 即开飞。" << std::endl;
    while (ros::ok() && !g_sigint) {
      std::cout << "shuttle> " << std::flush;
      std::string line;
      if (!read_confirm_line(line)) break;
      auto words = split_ws(line);
      if (words.empty()) continue;
      std::string cmd = words[0];
      std::vector<std::string> args(words.begin() + 1, words.end());
      try {
        if (cmd == "status") {
          std::cout << feed.status_string() << " | VmRSS=" << (current_rss_kb() / 1024.0) << "MiB" << std::endl;
          app.audit();
        } else if (cmd == "quit" || cmd == "exit") {
          break;
        } else if (cmd == "preview") {
          Options opt = parse_pos_args(args, defaults, false);
          Vec3 p;
          double yaw = 0.0, speed = 0.0;
          check(feed.get_valid_odom(p, yaw, speed), "无有效定位");
          auto leg_b = compute_endpoints(p, yaw, opt).first;
          app.show(leg_b.pos, leg_b.yaw);
          print_preview_box(feed, p, opt, leg_b.pos);
        } else if (cmd == "go") {
          Options opt = parse_pos_args(args, defaults, true);
          confirm_and_run(app, feed, opt);
        } else {
          throw std::runtime_error("未知命令: " + cmd);
        }
      } catch (const std::exception& exc) {
        std::cout << "未执行: " << exc.what() << std::endl;
      }
    }
    app.close();
    spinner.stop();
    return 0;
  } catch (const std::exception& exc) {
    std::cerr << "STOP: " << exc.what() << std::endl;
    return 1;
  }
}
