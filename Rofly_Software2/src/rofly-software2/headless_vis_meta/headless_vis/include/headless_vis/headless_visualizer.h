/*
 * @Brief: The headless_visualizer.h file defines a header for a class that
 * facilitates visualizing various types of sensor data (e.g., point clouds,
 * images, odometry) in a headless environment (i.e., without a graphical user
 * interface). This is done by subscribing to relevant ROS topics, rendering the
 * data onto an OpenCV canvas, and publishing the rendered output as image
 * topics. The visualizer is designed to be used in scenarios where a GUI is not
 * available but visualization is still needed, such as in remote or embedded
 * systems.
 * @Author: Baozhe ZHANG
 * @Date: 2025-01-13 18:07:37
 * @Last Modified by: Baozhe ZHANG
 * @Last Modified time: 2025-01-18 15:58:58
 */

#ifndef HEADLESS_VISUALIZER_H
#define HEADLESS_VISUALIZER_H

#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.h>
#include <jsk_rviz_plugins/OverlayText.h>
#include <nav_msgs/Odometry.h>
#include <opencv2/opencv.hpp>
#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/PointCloud2.h>
#include <visualization_msgs/Marker.h>
#include <std_srvs/Empty.h>

#include <Eigen/Eigen>
// #define CPPHTTPLIB_THREAD_POOL_COUNT 2
// #define CPPHTTPLIB_ZLIB_SUPPORT
#include <httplib.h>

#include "headless_vis/font_renderer.h"
#include "headless_vis/visualizer_params.h"

#include <condition_variable>

/**
 * @brief Converts an OpenCV matrix to a JPEG image.
 *
 * @param image The OpenCV matrix representing the image.
 * @param quality The JPEG compression quality (default is 90).
 * @return A vector of unsigned chars containing the JPEG image data.
 */
inline std::vector<uchar> matToJpeg(const cv::Mat &image, int quality = 90) {
  std::vector<uchar> buf;
  cv::imencode(".jpg", image, buf, {cv::IMWRITE_JPEG_QUALITY, quality});
  return buf;
}

/**
 * @class HeadlessVisualizer
 * @brief A class for visualizing point clouds, text overlays, and coordinate
 * frames on a canvas without a GUI.
 *
 * The HeadlessVisualizer class subscribes to ROS topics to receive point cloud
 * data, odometry, system state, and additional information, then renders this
 * data onto an OpenCV canvas. The visualization is published as an image topic,
 * making it accessible even in headless environments.
 */
class HeadlessVisualizer {
public:
  /**
   * @brief Constructor for the HeadlessVisualizer class.
   *
   * Initializes subscribers, publishers, and timers for rendering and sets up
   * the canvas.
   *
   * @param nh The ROS node handle used for managing subscribers and publishers.
   */
  HeadlessVisualizer(ros::NodeHandle &nh);

  /**
   * @brief Destructor for the HeadlessVisualizer class.
   *
   * Cleans up resources such as ROS subscribers and publishers.
   */
  ~HeadlessVisualizer();

private:
  // ROS related
  ros::NodeHandle nh_; /**< The ROS node handle used for ROS communication. */
  image_transport::ImageTransport
      it_; /**< ROS image transport for image messages. */
  ros::Timer
      render_timer_; /**< Timer for rendering at the specified frequency. */

  // Publishers
  image_transport::Publisher
      image_pub_; /**< Publisher for the visualization image. */

  // Subscribers
  ros::Subscriber pointcloud_sub_; /**< Subscriber for point cloud data. */
  ros::Subscriber odom_sub_;       /**< Subscriber for odometry data. */
  ros::Subscriber
      drone_info_sub_; /**< Subscriber for drone information overlay. */
  ros::Subscriber
      system_state_sub_; /**< Subscriber for system state overlay. */
  ros::Subscriber
      Udisk_copy_info_sub_; /**< Subscriber for Udisk copy info overlay. */
  ros::Subscriber
      Emer_info_sub_;       /**< Subscriber for emergency info */
  ros::Subscriber
      planned_path_sub_; /**< Subscriber for planned path markers. */
  image_transport::Subscriber
      corner_image_sub_; /**< Subscriber for corner camera images. */
  image_transport::Subscriber
      forward_image_sub_; /**< Subscriber for forward camera images. */
  image_transport::Subscriber
      down_image_sub_; /**< Subscriber for downward camera images. */
  ros::Subscriber rc_goal_marker_sub_; /**< Subscriber for goal marker. */

  ros::ServiceServer toggle_enlarging_corner_image_srv_; /**< Service for
                                                             toggling corner
                                                             image enlargement. */

  ros::ServiceServer exchange_pointcloud_corner_image_srv_; /**< Service for
                                                             exchange pointcloud and 
                                                             corner image enlargement. */

  // Cached messages
  sensor_msgs::PointCloud2ConstPtr
      pointcloud_;                    /**< Cached point cloud message. */
  nav_msgs::Odometry::ConstPtr odom_; /**< Cached odometry message. */
  jsk_rviz_plugins::OverlayText::ConstPtr
      drone_info_; /**< Cached drone information overlay. */
  jsk_rviz_plugins::OverlayText::ConstPtr
      system_state_; /**< Cached system state overlay. */
  jsk_rviz_plugins::OverlayText::ConstPtr
      Udisk_copy_info_; /**< Cached Udisk copy info overlay. */
  jsk_rviz_plugins::OverlayText::ConstPtr
      Emergency_info_; /**< Cached Udisk copy info overlay. */
  visualization_msgs::Marker::ConstPtr
      planned_path_;                        /**< Cached planned path markers. */
  sensor_msgs::ImageConstPtr corner_image_; /**< Cached corner camera image. */
  sensor_msgs::ImageConstPtr
      forward_image_;                     /**< Cached forward camera image. */
  sensor_msgs::ImageConstPtr down_image_; /**< Cached downward camera image. */
  visualization_msgs::Marker::ConstPtr rc_goal_; /**< Cached goal marker. */

  // Parameters
  VisualizerParams params_; /**< Parameters for the visualizer. */

  // Canvas settings
  cv::Mat canvas_; /**< The OpenCV canvas for rendering the visualization. */
  cv::Point2i center_;         /**< The center point of the canvas. */
  FontRenderer font_renderer_; /**< Font renderer for overlay text. */

  bool font_available_ = true; /**< Flag indicating if font rendering is
                                  available. */
  bool is_enlarging_corner_image_ =
      false; /**< Flag indicating if the corner image is enlarged. */
  bool is_exchange_pointcloud_corner_image_ =
      true; /**< Flag indicating if the pc and corner image is exchanged. */

  void initializeVisualComponents();

  void setupSubscribers();

  void setupWebServer();

  // Callback functions

  bool toggleEnlargingCornerImageCallback(std_srvs::Empty::Request &req,
                                          std_srvs::Empty::Response &res);

  bool exchangePointcloudCornerImageCallback(std_srvs::Empty::Request &req,
                                          std_srvs::Empty::Response &res);

  void rcGoalMarkerCallback(const visualization_msgs::Marker::ConstPtr &msg);

  /**
   * @brief Callback for processing point cloud data.
   *
   * @param msg The point cloud message.
   */
  void pointcloudCallback(const sensor_msgs::PointCloud2ConstPtr &msg);

  /**
   * @brief Callback for processing odometry data.
   *
   * @param msg The odometry message.
   */
  void odomCallback(const nav_msgs::Odometry::ConstPtr &msg);

  /**
   * @brief Callback for processing drone information overlay.
   *
   * @param msg The overlay text message for drone info.
   */
  void droneInfoCallback(const jsk_rviz_plugins::OverlayText::ConstPtr &msg);

  /**
   * @brief Callback for processing system state overlay.
   *
   * @param msg The overlay text message for system state.
   */
  void systemStateCallback(const jsk_rviz_plugins::OverlayText::ConstPtr &msg);

  /**
   * @brief Callback for processing Udisk copy info overlay.
   *
   * @param msg The overlay text message for Udisk copy info.
   */
  void UdiskCallback(const jsk_rviz_plugins::OverlayText::ConstPtr &msg);

  /**
   * @brief Callback for processing emergency info overlay.
   *
   * @param msg The overlay text message for emergency info.
   */
  void EmerCallback(const jsk_rviz_plugins::OverlayText::ConstPtr &msg);

  /**
   * @brief Callback for processing planned path markers.
   *
   * @param msg The planned path marker message.
   */
  void plannedPathCallback(const visualization_msgs::Marker::ConstPtr &msg);

  /**
   * @brief Callback for processing corner camera images.
   *
   * @param msg The corner camera image message.
   */
  void cornerImageCallback(const sensor_msgs::ImageConstPtr &msg);

  /**
   * @brief Callback for processing forward camera images.
   *
   * @param msg The forward camera image message.
   */
  void forwardImageCallback(const sensor_msgs::ImageConstPtr &msg);

  /**
   * @brief Callback for processing downward camera images.
   *
   * @param msg The downward camera image message.
   */
  void downImageCallback(const sensor_msgs::ImageConstPtr &msg);

  /**
   * @brief Timer callback to trigger the rendering process at regular
   * intervals.
   *
   * @param event The timer event triggering the render callback.
   */
  void renderCallback(const ros::TimerEvent &event);

  // Drawing functions
  /**
   * @brief Draws the point cloud on the image.
   *
   * @param img The OpenCV image where the point cloud will be drawn.
   */
  void drawPointCloud(cv::Mat &img, cv::Rect &roi);

  /**
   * @brief Draws the planned path on the image.
   *
   * @param img The OpenCV image where the planned path will be drawn.
   */
  void drawPlannedPath(cv::Mat &img);

  /**
   * @brief Draws global axes on the image.
   *
   * @param img The OpenCV image where the axes will be drawn.
   * @param cam_pos The camera position.
   * @param f The focal length of the camera.
   * @param aspect_ratio The aspect ratio of the camera.
   */
  void drawGlobalAxes(cv::Mat &img, const Eigen::Vector3d &cam_pos, double f,
                      double aspect_ratio);

  /**
   * @brief Draws local marker
   *
   * @param img The OpenCV image where the axes will be drawn.
   * @param cam_pos The camera position.
   * @param local_pos The local position.
   * @param local_quat The local quaternion orientation.
   * @param f The focal length of the camera.
   * @param aspect_ratio The aspect ratio of the camera.
   */
  void drawLocalAxes(cv::Mat &img, const Eigen::Vector3d &cam_pos,
                     const Eigen::Vector3d &local_pos,
                     const Eigen::Quaterniond &local_quat, double f,
                     double aspect_ratio);

void drawLocalMarker(cv::Mat &img,
                     const Eigen::Vector3d &cam_pos,
                     const Eigen::Vector3d &local_pos,
                     const Eigen::Quaterniond &local_quat,
                     double f, double aspect_ratio);

  /**
   * @brief Draws overlay text on the image.
   *
   * @param img The OpenCV image where the text will be drawn.
   * @param text The overlay text message.
   */
  void drawOverlayText(cv::Mat &img,
                       const jsk_rviz_plugins::OverlayText::ConstPtr &text, bool is_white);

  /**
   * @brief Draws a camera image on the specified region of interest.
   *
   * @param img The OpenCV image.
   * @param roi The region of interest where the camera image will be drawn.
   */
  void drawCameraImage(const sensor_msgs::ImageConstPtr &img,
                       const cv::Rect &roi);

  void drawRcGoalMarker(cv::Mat &img, const Eigen::Vector3d &cam_pos, double f,
                        double aspect_ratio);

  std::string web_html_src_; /**< HTML source for the web interface. */
  httplib::Server svr_;      /**< HTTP server for serving visualization data. */
  std::thread server_thread_; /**< Thread for running the HTTP server. */
  std::mutex
      canvas_mutex_; /**< Mutex for synchronizing access to the canvas. */
  std::condition_variable canvas_ready_cv_;
  bool canvas_ready_ = false;
};

#endif // HEADLESS_VISUALIZER_H
