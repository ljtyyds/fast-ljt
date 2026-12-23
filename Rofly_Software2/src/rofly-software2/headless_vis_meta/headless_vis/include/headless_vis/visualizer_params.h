#pragma once

#include <string>
#include <ros/ros.h>
#include <vector>

/**
 * @struct VisualizerParams
 * @brief A structure to hold configuration parameters for the
 * HeadlessVisualizer.
 *
 * This structure contains settings for text size, virtual camera, point cloud,
 * axis, and image visualization as well as ROS topic names.
 */
struct VisualizerParams {
  double frequency;  /**< Frequency of visualization updates. */
  std::string my_ip; /**< IP address of the visualizer. */

  // Text settings
  double text_size_scale; /**< Scaling factor for the text size. */
  int text_line_spacing;  /**< Line spacing for overlay text. */
  int text_line_spacing_critical; /**< Line spacing for critical overlay text. */
  std::vector<double> color_fine;  /**< Text color for fine overlay text. */
  std::vector<double> color_normal;  /**< Text color for normal overlay text. */
  std::vector<double> color_critical;  /**< Text color for critical overlay text. */
  std::vector<double> color_copy;  /**< Text color for copy_info overlay text. */

  // Virtual camera settings
  double virtual_camera_height; /**< Height of the virtual camera. */
  double virtual_camera_fov;    /**< Field of view of the virtual camera. */
  double
      virtual_camera_aspect_ratio;  /**< Aspect ratio of the virtual camera. */
  bool virtual_camera_is_following; /**< Flag to determine if the virtual camera
                                       follows the drone. */

  // Pointcloud settings
  int pointcloud_downsample_factor; /**< Factor to downsample the point cloud
                                       data. */
  double pointcloud_max_z_height; /**< Maximum Z height to display in the point
                                     cloud. */

  // Axis settings
  double global_axis_length;     /**< Length of the global axis. */
  double global_axis_thickness;  /**< Thickness of the global axis. */
  double local_axis_length;      /**< Length of the local axis. */
  double local_axis_thickness;   /**< Thickness of the local axis. */
  double line_thickness;         /**< Thickness of the local marker. */
  double pointer_size;            /**< Size of the local marker */
  double planned_path_thickness; /**< Thickness of the planned path
                                    visualization. */

  // Image settings
  int corner_image_width;  /**< Width of the corner image. */
  int corner_image_height; /**< Height of the corner image. */
  int image_width;         /**< Width of the main visualization image. */
  int image_height;        /**< Height of the main visualization image. */

  int rc_goal_marker_size; /**< Size of the goal marker. */
  double corner_image_enlarge_factor; /**< Factor to enlarge the corner image. */

  // Topics
  std::string pointcloud_topic;     /**< ROS topic for point cloud data. */
  std::string odom_topic;           /**< ROS topic for odometry data. */
  std::string drone_info_topic;     /**< ROS topic for drone info. */
  std::string system_state_topic;   /**< ROS topic for system state. */
  std::string Udisk_copy_info_topic;   /**< ROS topic for Udisk copy info. */
  std::string Emer_info_topic;            /**< ROS topic for Emergency info. */
  std::string box_image_topic;      /**< ROS topic for box images. */
  std::string forward_camera_topic; /**< ROS topic for forward camera image. */
  std::string down_camera_topic;    /**< ROS topic for downward camera image. */
  std::string planned_path_topic;   /**< ROS topic for planned path data. */
  std::string output_image_topic;   /**< ROS topic for publishing the
                                       visualization image. */
  std::string rc_goal_marker_topic; /**< ROS topic for publishing the goal
                                       marker. */

  /**
   * @brief Constructor for VisualizerParams.
   *
   * Initializes the parameters with default values.
   */
  VisualizerParams() {
    frequency = 10;
    my_ip = "127.0.0.1";

    // Text settings
    text_size_scale = 1.5;
    text_line_spacing = 50;
    text_line_spacing_critical = 50 * 1.5;
    color_fine = {0.0, 255.0, 0.0};
    color_normal = {255.0, 0.0, 0.0};
    color_critical = {0.0, 0.0, 255.0};
    color_copy = {128.0, 0.0, 0.0};

    // Virtual camera settings
    virtual_camera_height = 75;
    virtual_camera_fov = 60;
    virtual_camera_aspect_ratio = 1.0;
    virtual_camera_is_following = true;

    // Pointcloud settings
    pointcloud_downsample_factor = 4;
    pointcloud_max_z_height = 25;

    // Axis settings
    global_axis_length = 5.0;
    global_axis_thickness = 8.0;
    local_axis_length = 5.0;
    local_axis_thickness = 8.0;
    line_thickness = 8.0;
    pointer_size = 8.0;
    planned_path_thickness = 8.0;

    // Image settings
    corner_image_width = 240;
    corner_image_height = 240;
    image_width = 1920;
    image_height = 1080;

    rc_goal_marker_size = 5;
    corner_image_enlarge_factor = 1.5;

    // Topics
    pointcloud_topic = "/acc_map";
    odom_topic = "/Odometry";
    drone_info_topic = "/drone_info";
    system_state_topic = "/system_state";
    Udisk_copy_info_topic = "/Udisk_copy_info";
    Emer_info_topic = "/emer_info";
    box_image_topic = "/box_image";
    forward_camera_topic = "/forward/usb_cam/image_raw";
    down_camera_topic = "/down/usb_cam/image_raw";
    planned_path_topic = "/planned_path";
    output_image_topic = "visualization/image";
    rc_goal_marker_topic = "/preview_goal_marker";
  }

  /**
   * @brief Loads parameters from the ROS parameter server.
   *
   * This method retrieves values for visualization settings and topics
   * from the ROS parameter server and updates the corresponding fields.
   *
   * @param nh The ROS node handle to use for parameter retrieval.
   */
  void loadFromROS(ros::NodeHandle &nh) {
    nh.param<double>("frequency", frequency, frequency);
    nh.param<std::string>("my_ip", my_ip, my_ip);
    // Text settings
    nh.param<double>("text_size_scale", text_size_scale, text_size_scale);
    nh.param<int>("text_line_spacing", text_line_spacing, text_line_spacing);
    nh.param<int>("text_line_spacing_critical", text_line_spacing_critical,
                  text_line_spacing_critical);
    nh.param<std::vector<double>>("color_fine", color_fine,
                  color_fine);
    nh.param<std::vector<double>>("color_normal", color_normal,
                  color_normal);
    nh.param<std::vector<double>>("color_critical", color_critical,
                  color_critical);
    nh.param<std::vector<double>>("color_copy", color_copy,
                  color_copy);

    // Virtual camera settings
    nh.param<double>("virtual_camera_height", virtual_camera_height,
                     virtual_camera_height);
    nh.param<double>("virtual_camera_fov", virtual_camera_fov,
                     virtual_camera_fov);
    nh.param<double>("virtual_camera_aspect_ratio", virtual_camera_aspect_ratio,
                     virtual_camera_aspect_ratio);
    nh.param<bool>("virtual_camera_is_following", virtual_camera_is_following,
                   virtual_camera_is_following);

    // Pointcloud settings
    nh.param<int>("pointcloud_downsample_factor", pointcloud_downsample_factor,
                  pointcloud_downsample_factor);
    nh.param<double>("pointcloud_max_z_height", pointcloud_max_z_height,
                     pointcloud_max_z_height);

    // Axis settings
    nh.param<double>("global_axis_length", global_axis_length,
                     global_axis_length);
    nh.param<double>("global_axis_thickness", global_axis_thickness,
                     global_axis_thickness);
    nh.param<double>("local_axis_length", local_axis_length, local_axis_length);
    nh.param<double>("local_axis_thickness", local_axis_thickness,
                     local_axis_thickness);
    nh.param<double>("line_thickness", line_thickness,
                      line_thickness);
    nh.param<double>("pointer_size", pointer_size,
                      pointer_size);
    nh.param<double>("planned_path_thickness", planned_path_thickness,
                     planned_path_thickness);

    // Image settings
    nh.param<int>("corner_image_width", corner_image_width, corner_image_width);
    nh.param<int>("corner_image_height", corner_image_height,
                  corner_image_height);
    nh.param<int>("image_width", image_width, image_width);
    nh.param<int>("image_height", image_height, image_height);

    nh.param<int>("rc_goal_marker_size", rc_goal_marker_size, rc_goal_marker_size);
    nh.param<double>("corner_image_enlarge_factor", corner_image_enlarge_factor,
                     corner_image_enlarge_factor);

    // Topics
    nh.param<std::string>("pointcloud_topic", pointcloud_topic,
                          pointcloud_topic);
    nh.param<std::string>("odom_topic", odom_topic, odom_topic);
    nh.param<std::string>("drone_info_topic", drone_info_topic,
                          drone_info_topic);
    nh.param<std::string>("system_state_topic", system_state_topic,
                          system_state_topic);
    nh.param<std::string>("Udisk_copy_info_topic", Udisk_copy_info_topic,
                          Udisk_copy_info_topic);
    nh.param<std::string>("Emer_info_topic", Emer_info_topic,
                          Emer_info_topic);
    nh.param<std::string>("box_image_topic", box_image_topic, box_image_topic);
    nh.param<std::string>("forward_camera_topic", forward_camera_topic,
                          forward_camera_topic);
    nh.param<std::string>("down_camera_topic", down_camera_topic,
                          down_camera_topic);
    nh.param<std::string>("planned_path_topic", planned_path_topic,
                          planned_path_topic);
    nh.param<std::string>("output_image_topic", output_image_topic,
                          output_image_topic);
    nh.param<std::string>("rc_goal_marker_topic", rc_goal_marker_topic, 
                          rc_goal_marker_topic);
  }
};