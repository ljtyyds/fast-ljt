#include <cv_bridge/cv_bridge.h>
#include <sstream>

#include "headless_vis/font_data.h"
#include "headless_vis/font_renderer.h"
#include "headless_vis/headless_visualizer.h"
#include "headless_vis/web_app.h"
#include "ros/transport_hints.h"

#define FMT_HEADER_ONLY
#include <fmt/format.h>

constexpr int DEFAULT_JPEG_QUALITY = 25;
constexpr int SERVER_PORT = 8080;
constexpr const char *SERVER_ADDRESS = "0.0.0.0";
constexpr double TEXT_CRITICAL_SCALE = 1.2;
static const cv::Scalar COLOR_RED(0, 0, 255);
static const cv::Scalar COLOR_GREEN(0, 255, 0);
static const cv::Scalar COLOR_BLUE(255, 0, 0);
static const cv::Scalar COLOR_CYAN(255, 255, 0);
static const cv::Scalar COLOR_WHITE(255, 255, 255);

void HeadlessVisualizer::initializeVisualComponents() {
  center_ = cv::Point2i(params_.image_width / 2, params_.image_height / 2);
  canvas_ = cv::Mat::zeros(params_.image_height, params_.image_width, CV_8UC3);
  // canvas_.setTo(COLOR_WHITE);

  if (!font_renderer_.initializeFromMemory(SimSunFont::data,
                                           SimSunFont::size)) {
    ROS_ERROR("Failed to initialize font renderer - text rendering disabled");
    font_available_ = false;
  }

  image_pub_ = it_.advertise(params_.output_image_topic, 1);
  render_timer_ = nh_.createTimer(ros::Duration(1.0 / params_.frequency),
                                  &HeadlessVisualizer::renderCallback, this);
}

void HeadlessVisualizer::setupSubscribers() {
  auto create_sub = [this](auto &sub, const std::string &topic, auto callback) {
    sub = nh_.subscribe(topic, 1, callback, this,
                        ros::TransportHints().tcpNoDelay());
  };

  create_sub(pointcloud_sub_, params_.pointcloud_topic,
             &HeadlessVisualizer::pointcloudCallback);
  create_sub(odom_sub_, params_.odom_topic, &HeadlessVisualizer::odomCallback);
  create_sub(drone_info_sub_, params_.drone_info_topic,
             &HeadlessVisualizer::droneInfoCallback);
  create_sub(system_state_sub_, params_.system_state_topic,
             &HeadlessVisualizer::systemStateCallback);
  create_sub(Udisk_copy_info_sub_, params_.Udisk_copy_info_topic,
             &HeadlessVisualizer::UdiskCallback);
  create_sub(Emer_info_sub_, params_.Emer_info_topic,
              &HeadlessVisualizer::EmerCallback);
  create_sub(planned_path_sub_, params_.planned_path_topic,
             &HeadlessVisualizer::plannedPathCallback);
  create_sub(rc_goal_marker_sub_, params_.rc_goal_marker_topic,
             &HeadlessVisualizer::rcGoalMarkerCallback);

  // Image transport subscribers
  corner_image_sub_ =
      it_.subscribe(params_.box_image_topic, 1,
                    &HeadlessVisualizer::cornerImageCallback, this);
  forward_image_sub_ =
      it_.subscribe(params_.forward_camera_topic, 1,
                    &HeadlessVisualizer::forwardImageCallback, this);
  down_image_sub_ = it_.subscribe(params_.down_camera_topic, 1,
                                  &HeadlessVisualizer::downImageCallback, this);

  toggle_enlarging_corner_image_srv_ = nh_.advertiseService(
      "toggle_enlarging_corner_image",
      &HeadlessVisualizer::toggleEnlargingCornerImageCallback, this);

  exchange_pointcloud_corner_image_srv_ = nh_.advertiseService(
      "exchange_pointcloud_corner_image",
      &HeadlessVisualizer::exchangePointcloudCornerImageCallback, this);
}

void HeadlessVisualizer::setupWebServer() {
  web_html_src_ = fmt::format(WebApp::formatted_src, params_.my_ip.c_str());

  svr_.Get("/", [this](const httplib::Request &, httplib::Response &res) {
    res.set_header("Access-Control-Allow-Origin", "*");
    res.set_content(web_html_src_, "text/html");
  });

  svr_.Get("/visualization", [this](const httplib::Request &req,
                                    httplib::Response &res) {
    res.set_header("Access-Control-Allow-Origin", "*");

    const int quality = req.has_param("quality")
                            ? std::stoi(req.get_param_value("quality"))
                            : DEFAULT_JPEG_QUALITY;

    auto streamCanvasUpdates = [this](httplib::DataSink &sink, int quality) {
      while (ros::ok() && sink.is_writable()) {
        std::vector<uchar> jpeg_buffer;
        {
          std::unique_lock<std::mutex> lock(canvas_mutex_);
          canvas_ready_cv_.wait(lock, [this] { return canvas_ready_; });
          jpeg_buffer = matToJpeg(canvas_, quality);
          canvas_ready_ = false;
        }

        const std::string header = fmt::format(
            "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: {}\r\n\r\n",
            jpeg_buffer.size());

        sink.write(header.data(), header.size());
        sink.write(reinterpret_cast<const char *>(jpeg_buffer.data()),
                   jpeg_buffer.size());
        sink.write("\r\n", 2);
      }
    };

    res.set_content_provider(
        "multipart/x-mixed-replace; boundary=frame",
        [this, quality, streamCanvasUpdates](size_t, httplib::DataSink &sink) {
          streamCanvasUpdates(sink, quality);
          return true;
        });
  });

  svr_.Get("/ping", [](const httplib::Request &, httplib::Response &res) {
    res.set_header("Access-Control-Allow-Origin", "*");
    res.set_content("pong", "text/plain");
  });

  svr_.set_tcp_nodelay(true);
}

HeadlessVisualizer::HeadlessVisualizer(ros::NodeHandle &nh) : nh_(nh), it_(nh) {
  // Load parameters
  params_.loadFromROS(nh);
  initializeVisualComponents();
  setupSubscribers();
  setupWebServer();
  server_thread_ =
      std::thread([this] { svr_.listen(SERVER_ADDRESS, SERVER_PORT); });
}

HeadlessVisualizer::~HeadlessVisualizer() {
  canvas_ready_ = true;
  canvas_ready_cv_.notify_all();
  svr_.stop();
  if (server_thread_.joinable()) {
    server_thread_.join();
  }
}

bool HeadlessVisualizer::toggleEnlargingCornerImageCallback(
    std_srvs::Empty::Request &req, std_srvs::Empty::Response &res) {
  is_enlarging_corner_image_ = !is_enlarging_corner_image_;
  return true;
}

bool HeadlessVisualizer::exchangePointcloudCornerImageCallback(
    std_srvs::Empty::Request &req, std_srvs::Empty::Response &res) {
      is_exchange_pointcloud_corner_image_ = !is_exchange_pointcloud_corner_image_;
  return true;
}

void HeadlessVisualizer::rcGoalMarkerCallback(
    const visualization_msgs::Marker::ConstPtr &msg) {
  rc_goal_ = msg;
}

void HeadlessVisualizer::cornerImageCallback(
    const sensor_msgs::ImageConstPtr &msg) {
  corner_image_ = msg;
}

void HeadlessVisualizer::forwardImageCallback(
    const sensor_msgs::ImageConstPtr &msg) {
  forward_image_ = msg;
}

void HeadlessVisualizer::downImageCallback(
    const sensor_msgs::ImageConstPtr &msg) {
  down_image_ = msg;
}

void HeadlessVisualizer::plannedPathCallback(
    const visualization_msgs::Marker::ConstPtr &msg) {
  planned_path_ = msg;
}

void HeadlessVisualizer::pointcloudCallback(
    const sensor_msgs::PointCloud2::ConstPtr &msg) {
  pointcloud_ = msg;
}

void HeadlessVisualizer::odomCallback(const nav_msgs::Odometry::ConstPtr &msg) {
  odom_ = msg;
}

void HeadlessVisualizer::droneInfoCallback(
    const jsk_rviz_plugins::OverlayText::ConstPtr &msg) {
  drone_info_ = msg;
}

void HeadlessVisualizer::systemStateCallback(
    const jsk_rviz_plugins::OverlayText::ConstPtr &msg) {
  system_state_ = msg;
}

void HeadlessVisualizer::UdiskCallback(
    const jsk_rviz_plugins::OverlayText::ConstPtr &msg) {
  Udisk_copy_info_ = msg;
}

void HeadlessVisualizer::EmerCallback(
    const jsk_rviz_plugins::OverlayText::ConstPtr &msg) {
  Emergency_info_ = msg;
}

std::string removeHtmlTags(std::string input) {
  size_t pos = 0;
  while ((pos = input.find('<', pos)) != std::string::npos) {
    size_t end = input.find('>', pos);
    if (end == std::string::npos)
      break;
    input.erase(pos, end - pos + 1);
  }
  return input;
}

void HeadlessVisualizer::drawOverlayText(
    cv::Mat &img, const jsk_rviz_plugins::OverlayText::ConstPtr &text, bool is_copy = false) {

  if (!text || !font_available_)
    return;

  std::string input_text = text->text;

  static cv::Scalar color_fine_(params_.color_fine[0], params_.color_fine[1], params_.color_fine[2]);
  static cv::Scalar color_normal_(params_.color_normal[0], params_.color_normal[1], params_.color_normal[2]);
  static cv::Scalar color_critical_(params_.color_critical[0], params_.color_critical[1], params_.color_critical[2]);
  static cv::Scalar color_copy_(params_.color_copy[0], params_.color_copy[1], params_.color_copy[2]);

  // Remove all HTML markup
  input_text = removeHtmlTags(input_text);

  int y = text->top;
  std::istringstream stream(input_text);
  std::string line;
  bool is_last_critical = false;
  while (std::getline(stream, line)) {
    if (line.empty())
      continue;

    // Check if line contains any of the critical prefixes
    const bool is_critical = line.find("电压") == 0 ||
                             line.find("离地高度") == 0 ||
                            //  line.find("顶部距离") == 0 ||
                             line.find("ERROR") != std::string::npos ||
                             line.find("ERR: 1") != std::string::npos ||
                             line.find("ERR: 2") != std::string::npos ||
                             line.find("定高模式") != std::string::npos ||
                             line.find("应急机制") != std::string::npos ||
                             line.find("错误码") != std::string::npos;

    cv::Scalar color = is_critical ? color_critical_ : color_normal_;
    
    if(is_copy) {
      color = color_copy_;
      // std::cout << "drawOverlayText: IS_WHITE" << std::endl;
    }

    if(line.find("OK") != std::string::npos) color = color_fine_;

    // Draw the line with appropriate color using FontRenderer
    if (is_critical) {
      y += params_.text_line_spacing_critical;
      font_renderer_.renderText(img, line, text->left, y,
                                text->text_size * params_.text_size_scale *
                                    TEXT_CRITICAL_SCALE,
                                color);
      is_last_critical = is_critical;
    } else {
      y += is_last_critical ? params_.text_line_spacing_critical
                            : params_.text_line_spacing;
      font_renderer_.renderText(img, line, text->left, y,
                                text->text_size * params_.text_size_scale,
                                color);
      is_last_critical = false;
    }
    // // If the line is critical, add extra line spacing for separation
    // if (is_critical) {
    //   y += line_spacing;
    // }
  }
}

void HeadlessVisualizer::drawPointCloud(cv::Mat &img, cv::Rect &roi) {
  if (!pointcloud_ || !odom_) {
    ROS_WARN_THROTTLE(1.0, "Missing points or odom data");
    return;
  }
  const uint8_t *data_ptr = pointcloud_->data.data();
  const uint8_t *data_end = data_ptr + pointcloud_->data.size();
  const size_t point_step = pointcloud_->point_step;
  const size_t downsample_factor = params_.pointcloud_downsample_factor;

  // Get current drone position from odometry
  const auto &drone_pos = odom_->pose.pose.position;

  // Virtual camera parameters
  double camera_height = params_.virtual_camera_height;
  double fov = params_.virtual_camera_fov;
  double aspect_ratio = params_.virtual_camera_aspect_ratio;

  // Calculate projection matrix parameters
  double f = params_.image_height /
             (2.0f * tan(params_.virtual_camera_fov * M_PI / 360.0f));

  Eigen::Vector3d cam_pos;
  if (params_.virtual_camera_is_following) {
    cam_pos =
        Eigen::Vector3d(drone_pos.x, drone_pos.y, drone_pos.z + camera_height);
  } else {
    cam_pos = Eigen::Vector3d(0.0, 0.0, camera_height);
  }

  // draw the point cloud
  for (const uint8_t *ptr = data_ptr; ptr < data_end;
       ptr += point_step * downsample_factor) {
    float x =
        *reinterpret_cast<const float *>(ptr + pointcloud_->fields[0].offset);
    float y =
        *reinterpret_cast<const float *>(ptr + pointcloud_->fields[1].offset);
    float z =
        *reinterpret_cast<const float *>(ptr + pointcloud_->fields[2].offset);

    // Transform point to camera coordinates
    double cam_x = x - cam_pos.x();
    double cam_y = y - cam_pos.y();
    double cam_z = z - cam_pos.z();

    // Project point to image plane
    // high probability
    if (__builtin_expect(cam_z < 0, 1)) {
      double px = (cam_x * f / -cam_z) * aspect_ratio; // u' aligned with x_C
      double py = (cam_y * f / -cam_z);                // v' aligned with y_c

      // Convert to image coordinates
      int screen_x = static_cast<int>(-py + center_.x);
      int screen_y = static_cast<int>(-px + center_.y);

      // Check if point is within image bounds
      if (screen_x >= 0 && screen_x < params_.image_width && screen_y >= 0 &&
          screen_y < params_.image_height) {
        // skip (screen_x, screen_y) if it is already occupied
        // if (img.at<cv::Vec3b>(screen_y, screen_x) != cv::Vec3b(0, 0, 0)) {
        //   continue;
        // }
        // skip (screen_x, screen_y) if it is not white
        if (img.at<cv::Vec3b>(screen_y, screen_x) != cv::Vec3b(255, 255, 255)) {
          continue;
        }

        // Color based on Z height (BGR format)
        // Ensure minimum brightness while still showing height variation
        double height_normalized =
            std::min(1.0, std::abs(z) / params_.pointcloud_max_z_height);
        cv::Scalar color(
            0.0,                          // Blue
            height_normalized * 255,      // Green (minimum brightness of ~31%)
            (1 - height_normalized) * 255 // Red
        );

        // cv::circle(img, cv::Point(screen_x, screen_y), 1.0, color, -1);
        img.at<cv::Vec3b>(screen_y, screen_x) =
            cv::Vec3b(color[0], color[1], color[2]);
      }
    }
  }

  // draw global axes
  drawGlobalAxes(img, cam_pos, f, aspect_ratio);

  // draw planned path

  if (!planned_path_) {
    ROS_WARN_THROTTLE(1.0, "Missing planned path data");
  }
  else {
    // Draw path points
    for (size_t i = 1; i < planned_path_->points.size(); i++) {
      const auto &p1 = planned_path_->points[i - 1];
      const auto &p2 = planned_path_->points[i];

      // Project points to image plane
      Eigen::Vector3d pt1_cam = Eigen::Vector3d(p1.x, p1.y, p1.z) - cam_pos;
      Eigen::Vector3d pt2_cam = Eigen::Vector3d(p2.x, p2.y, p2.z) - cam_pos;

      // Skip if points are behind camera
      if (pt1_cam.z() >= 0 || pt2_cam.z() >= 0)
        continue;

      // Project to image coordinates
      double px1 = (pt1_cam.x() * f / -pt1_cam.z()) * aspect_ratio;
      double py1 = (pt1_cam.y() * f / -pt1_cam.z());
      double px2 = (pt2_cam.x() * f / -pt2_cam.z()) * aspect_ratio;
      double py2 = (pt2_cam.y() * f / -pt2_cam.z());

      int x1 = static_cast<int>(-py1 + center_.x);
      int y1 = static_cast<int>(-px1 + center_.y);
      int x2 = static_cast<int>(-py2 + center_.x);
      int y2 = static_cast<int>(-px2 + center_.y);

      // Draw line segment if within bounds
      if (x1 >= 0 && x1 < params_.image_width && y1 >= 0 &&
          y1 < params_.image_height && x2 >= 0 && x2 < params_.image_width &&
          y2 >= 0 && y2 < params_.image_height) {
        cv::line(img, cv::Point(x1, y1), cv::Point(x2, y2), cv::Scalar(255, 0, 0),
                params_.planned_path_thickness); // Blue color
      }
    }
  }

  drawRcGoalMarker(img, cam_pos, f, aspect_ratio);
  // drawLocalAxes(img, cam_pos,
  //               Eigen::Vector3d(drone_pos.x, drone_pos.y, drone_pos.z),
  //               Eigen::Quaterniond(odom_->pose.pose.orientation.w,
  //                                  odom_->pose.pose.orientation.x,
  //                                  odom_->pose.pose.orientation.y,
  //                                  odom_->pose.pose.orientation.z),
  //               f, aspect_ratio);
  drawLocalMarker(img, cam_pos,
                Eigen::Vector3d(drone_pos.x, drone_pos.y, drone_pos.z),
                Eigen::Quaterniond(odom_->pose.pose.orientation.w,
                                   odom_->pose.pose.orientation.x,
                                   odom_->pose.pose.orientation.y,
                                   odom_->pose.pose.orientation.z),
                f, aspect_ratio);

  cv::Mat resized_img;
  cv::resize(img, resized_img, cv::Size(roi.width, roi.height));
  resized_img.copyTo(canvas_(roi));
}

void HeadlessVisualizer::drawGlobalAxes(cv::Mat &img,
                                        const Eigen::Vector3d &cam_pos,
                                        double f, double aspect_ratio) {

  // origin
  double o_px = (-cam_pos.x() * f / cam_pos.z()) * aspect_ratio;
  double o_py = (-cam_pos.y() * f / cam_pos.z());
  int o_screen_x = static_cast<int>(-o_py + center_.x);
  int o_screen_y = static_cast<int>(-o_px + center_.y);

  // x axis
  double x_px = ((params_.global_axis_length - cam_pos.x()) * f / cam_pos.z()) *
                aspect_ratio;
  double x_py = (-cam_pos.y() * f / cam_pos.z());
  int x_screen_x = static_cast<int>(-x_py + center_.x);
  int x_screen_y = static_cast<int>(-x_px + center_.y);

  // y axis
  double y_px = (-cam_pos.x() * f / cam_pos.z()) * aspect_ratio;
  double y_py = ((params_.global_axis_length - cam_pos.y()) * f / cam_pos.z());
  int y_screen_x = static_cast<int>(-y_py + center_.x);
  int y_screen_y = static_cast<int>(-y_px + center_.y);

  // z axis
  double z_px =
      (-cam_pos.x() * f / (cam_pos.z() - params_.global_axis_length)) *
      aspect_ratio;
  double z_py = (-cam_pos.y() * f / (cam_pos.z() - params_.global_axis_length));
  int z_screen_x = static_cast<int>(-z_py + center_.x);
  int z_screen_y = static_cast<int>(-z_px + center_.y);

  // make the axes the same length
  cv::Point origin = cv::Point(o_screen_x, o_screen_y);
  cv::Point x_axis = cv::Point(x_screen_x, x_screen_y);
  cv::Point y_axis = cv::Point(y_screen_x, y_screen_y);
  cv::Point z_axis = cv::Point(z_screen_x, z_screen_y);

  // BGR
  cv::line(img, origin, x_axis, cv::Scalar(0, 0, 255),
           params_.global_axis_thickness);
  cv::line(img, origin, y_axis, cv::Scalar(0, 255, 0),
           params_.global_axis_thickness);
  cv::line(img, origin, z_axis, cv::Scalar(255, 0, 0),
           params_.global_axis_thickness);
}

void HeadlessVisualizer::drawLocalAxes(cv::Mat &img,
                                       const Eigen::Vector3d &cam_pos,
                                       const Eigen::Vector3d &local_pos,
                                       const Eigen::Quaterniond &local_quat,
                                       double f, double aspect_ratio) {
  Eigen::Vector3d origin_in_cam = local_pos - cam_pos;
  Eigen::Vector3d x_axis_in_cam =
      local_quat * Eigen::Vector3d(params_.local_axis_length, 0, 0) +
      local_pos - cam_pos;
  Eigen::Vector3d y_axis_in_cam =
      local_quat * Eigen::Vector3d(0, params_.local_axis_length, 0) +
      local_pos - cam_pos;
  Eigen::Vector3d z_axis_in_cam =
      local_quat * Eigen::Vector3d(0, 0, params_.local_axis_length) +
      local_pos - cam_pos;

  // origin
  double o_px = (-origin_in_cam.x() * f / origin_in_cam.z()) * aspect_ratio;
  double o_py = (-origin_in_cam.y() * f / origin_in_cam.z());
  int o_screen_x = static_cast<int>(-o_py + center_.x);
  int o_screen_y = static_cast<int>(-o_px + center_.y);

  // x axis
  double x_px = (-x_axis_in_cam.x() * f / x_axis_in_cam.z()) * aspect_ratio;
  double x_py = (-x_axis_in_cam.y() * f / x_axis_in_cam.z());
  int x_screen_x = static_cast<int>(-x_py + center_.x);
  int x_screen_y = static_cast<int>(-x_px + center_.y);

  // y axis
  double y_px = (-y_axis_in_cam.x() * f / y_axis_in_cam.z()) * aspect_ratio;
  double y_py = (-y_axis_in_cam.y() * f / y_axis_in_cam.z());
  int y_screen_x = static_cast<int>(-y_py + center_.x);
  int y_screen_y = static_cast<int>(-y_px + center_.y);

  // z axis
  double z_px = (-z_axis_in_cam.x() * f / z_axis_in_cam.z()) * aspect_ratio;
  double z_py = (-z_axis_in_cam.y() * f / z_axis_in_cam.z());
  int z_screen_x = static_cast<int>(-z_py + center_.x);
  int z_screen_y = static_cast<int>(-z_px + center_.y);

  // BGR
  cv::line(img, cv::Point(o_screen_x, o_screen_y),
           cv::Point(x_screen_x, x_screen_y), cv::Scalar(0, 0, 255),
           params_.local_axis_thickness);
  cv::line(img, cv::Point(o_screen_x, o_screen_y),
           cv::Point(y_screen_x, y_screen_y), cv::Scalar(0, 255, 0),
           params_.local_axis_thickness);
  cv::line(img, cv::Point(o_screen_x, o_screen_y),
           cv::Point(z_screen_x, z_screen_y), cv::Scalar(255, 0, 0),
           params_.local_axis_thickness);
}

void HeadlessVisualizer::drawLocalMarker(cv::Mat &img,
  const Eigen::Vector3d &cam_pos,
  const Eigen::Vector3d &local_pos,
  const Eigen::Quaterniond &local_quat,
  double f, double aspect_ratio) {
// 计算odom原点在相机坐标系中的位置
Eigen::Vector3d origin_in_cam = local_pos - cam_pos;

// 计算odom指向方向（假设指向X轴正方向）
Eigen::Vector3d direction_in_world = local_quat * Eigen::Vector3d(1, 0, 0);
Eigen::Vector3d pointer_tip_in_cam = local_pos + direction_in_world * params_.pointer_size * 0.5 - cam_pos;

// 计算odom指向的两侧方向（用于构建梭标形状）
Eigen::Vector3d perpendicular_in_world1 = local_quat * Eigen::Vector3d(-0.5, sqrt(3.0) * 0.5, 0);
Eigen::Vector3d perpendicular_in_world2 = local_quat * Eigen::Vector3d(-0.5, -sqrt(3.0) * 0.5, 0);
Eigen::Vector3d pointer_side1_in_cam = local_pos + perpendicular_in_world1 * params_.pointer_size * 0.5 - cam_pos;
Eigen::Vector3d pointer_side2_in_cam = local_pos + perpendicular_in_world2 * params_.pointer_size * 0.5 - cam_pos;

// 投影到图像平面
auto project = [&](const Eigen::Vector3d& point_in_cam) -> cv::Point {

double px = (-point_in_cam.x() * f / point_in_cam.z()) * aspect_ratio;
double py = (-point_in_cam.y() * f / point_in_cam.z());
int screen_x = static_cast<int>(-py + center_.x);
int screen_y = static_cast<int>(-px + center_.y);
return cv::Point(screen_x, screen_y);
};

// 计算各点在图像上的位置
cv::Point o_screen = project(origin_in_cam);
cv::Point tip_screen = project(pointer_tip_in_cam);
cv::Point side1_screen = project(pointer_side1_in_cam);
cv::Point side2_screen = project(pointer_side2_in_cam);

// std::cout << "o_screen: " << o_screen << std::endl;
// std::cout << "tip_screen: " << tip_screen << std::endl;
// std::cout << "side1_screen: " << side1_screen << std::endl;
// std::cout << "side2_screen: " << side2_screen << std::endl;

// 绘制梭标形状（三角形）
cv::line(img, o_screen, side1_screen, COLOR_BLUE, params_.line_thickness);
cv::line(img, tip_screen, side1_screen, COLOR_BLUE, params_.line_thickness);
cv::line(img, tip_screen, side2_screen, COLOR_BLUE, params_.line_thickness);
cv::line(img, o_screen, side2_screen, COLOR_BLUE, params_.line_thickness);

std::vector<cv::Point> poly_points = {tip_screen, side2_screen, o_screen, side1_screen};
cv::fillPoly(img, std::vector<std::vector<cv::Point >>{poly_points}, COLOR_BLUE);
}

void HeadlessVisualizer::drawRcGoalMarker(cv::Mat &img,
                                          const Eigen::Vector3d &cam_pos,
                                          double f, double aspect_ratio) {
  if (!rc_goal_) {
    ROS_WARN_THROTTLE(1.0, "Missing RC goal data");
    return;
  }

  // Get goal position from marker
  const auto &goal_pos = rc_goal_->pose.position;

  // Transform goal position to camera coordinates
  Eigen::Vector3d goal_cam =
      Eigen::Vector3d(goal_pos.x, goal_pos.y, goal_pos.z) - cam_pos;

  // Project goal to image plane
  double px = (goal_cam.x() * f / -goal_cam.z()) * aspect_ratio;
  double py = (goal_cam.y() * f / -goal_cam.z());

  // Convert to image coordinates
  int screen_x = static_cast<int>(-py + center_.x);
  int screen_y = static_cast<int>(-px + center_.y);

  // Draw goal marker if within image bounds
  if (screen_x >= 0 && screen_x < params_.image_width && screen_y >= 0 &&
      screen_y < params_.image_height) {
    cv::circle(img, cv::Point(screen_x, screen_y), params_.rc_goal_marker_size,
               cv::Scalar(0, 255, 0), -1);
  }
}

void HeadlessVisualizer::renderCallback(const ros::TimerEvent &event) {
  std::lock_guard<std::mutex> lock(canvas_mutex_);
  // Clear canvas
  canvas_ = cv::Mat::zeros(params_.image_height, params_.image_width, CV_8UC3);
  canvas_.setTo(COLOR_WHITE);

  // std::cout << canvas_ << std::endl;

  int corner_image_width =
      params_.corner_image_width *
      (is_enlarging_corner_image_ ? params_.corner_image_enlarge_factor : 1);
  int corner_image_height =
      params_.corner_image_height *
      (is_enlarging_corner_image_ ? params_.corner_image_enlarge_factor : 1);

  // Draw point cloud
  cv::Mat pc_img_ = cv::Mat::zeros(params_.image_height, params_.image_width, CV_8UC3);
  pc_img_.setTo(COLOR_WHITE);

  cv::Rect pc_roi;
  if(is_exchange_pointcloud_corner_image_)
  {
    pc_roi.x = 0;
    pc_roi.y = 0;
    pc_roi.height = params_.image_height;
    pc_roi.width = params_.image_width;
  }
  else
  {
    pc_roi.x = params_.image_width - corner_image_width;
    pc_roi.y = 0;
    pc_roi.height = corner_image_height;
    pc_roi.width = corner_image_width;
  }
  drawPointCloud(pc_img_, pc_roi);

  // Draw corner images
  if (corner_image_) {
    if(is_exchange_pointcloud_corner_image_)
    {
      cv::Rect corner_roi(params_.image_width - corner_image_width, 0,
                          corner_image_width, corner_image_height);
      drawCameraImage(corner_image_, corner_roi);
    }
    else
    {
      cv::Rect corner_roi((params_.image_width - params_.image_height)/2, 0,
                          params_.image_height, params_.image_height);
      drawCameraImage(corner_image_, corner_roi);
    }
  }

  if (forward_image_) {
    cv::Rect forward_roi(params_.image_width - 3 * corner_image_width, 0,
                         corner_image_width, corner_image_height);
    drawCameraImage(forward_image_, forward_roi);
  }

  if (down_image_) {
    cv::Rect down_roi(params_.image_width - 2 * corner_image_width, 0,
                      corner_image_width, corner_image_height);
    drawCameraImage(down_image_, down_roi);
  }

  // Draw overlay texts
  if (drone_info_) {
    drawOverlayText(canvas_, drone_info_);
  }
  if (system_state_) {
    drawOverlayText(canvas_, system_state_);
  }
  if(Udisk_copy_info_) {
    drawOverlayText(canvas_, Udisk_copy_info_, true);
  }
  if(Emergency_info_) {
    drawOverlayText(canvas_, Emergency_info_);
  }

  canvas_ready_ = true;
  canvas_ready_cv_.notify_all();

  // Publish image
  sensor_msgs::ImagePtr msg =
      cv_bridge::CvImage(std_msgs::Header(), "bgr8", canvas_).toImageMsg();
  msg->header.stamp = ros::Time::now();
  image_pub_.publish(msg);
}

void HeadlessVisualizer::drawCameraImage(const sensor_msgs::ImageConstPtr &img,
                                         const cv::Rect &roi) {
  // not handing the error, removed the try-catch
  cv::Mat resized_img;
  cv_bridge::CvImagePtr cv_ptr =
      cv_bridge::toCvCopy(img, sensor_msgs::image_encodings::BGR8);
  cv::resize(cv_ptr->image, resized_img, cv::Size(roi.width, roi.height));
  resized_img.copyTo(canvas_(roi));
}