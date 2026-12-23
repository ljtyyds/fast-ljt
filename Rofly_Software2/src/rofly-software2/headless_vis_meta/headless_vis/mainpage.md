# Package headless_vis 

Welcome to the documentation for the **headless_vis** ROS package, which provides visualization tools for working in headless environments, particularly for rendering point clouds, odometry, camera images, and system information without the need for a graphical interface.

## Table of Contents

- [Introduction](#introduction)
- [Installation](#installation)
- [Features](#features)
- [Configuration](#configuration)
- [Usage](#usage)
- [Client side](#client-side)

## Introduction

The **headless_vis** package is designed to provide visualizations of various sensor data in ROS systems, such as point clouds, odometry, and camera images, in environments where a GUI is not available. This package is particularly useful for remote systems or embedded platforms, where rendering and visual debugging are essential but the overhead of running a graphical user interface is undesirable. The package offers:

- **Point Cloud Visualization**: Renders point clouds on a canvas for visual inspection.
- **Odometry & System State Overlay**: Displays odometry information and system state in overlay text.
- **Camera Image Visualization**: Incorporates images from various cameras (forward, down, etc.) into the visualization.
- **Customizable Rendering**: The package supports customizable rendering for various parameters like text size, camera settings, and image dimensions.
- **Headless Operation**: Designed specifically for environments where a GUI is not available.

## Installation

### Requirements

To run **headless_vis**, you need the following dependencies:

- ROS (Robot Operating System) Noetic or later
- OpenCV (for image manipulation)
- FreeType (for rendering text using custom fonts)
- Eigen (for matrix operations and transformations)
- jsk_rviz_plugins (for overlay text rendering)
- cpphttplib (for HTTP communication)

### Installation Steps (Now it locates at `fast_lio_rofly_ros_ws/src/headless_vis_meta/headless_vis`)

1. Install the dependencies:
    ```bash
    sudo apt-get install ros-noetic-jsk-rviz-plugins libeigen3-dev libopencv-dev
    sudo apt-get install libfreetype6-dev
    sudo apt-get install libcpphttplib-dev
    ```

2. Build the package:
    ```bash
    cd ~/catkin_ws/src
    catkin_make
    ```

3. Source your workspace:
    ```bash
    source ~/catkin_ws/devel/setup.bash
    ```

4. Make sure that the `cpp-httplib` is located in `external` directory (we use that for serving HTTP)
   

## Features

### Key Features of **headless_vis**:

- **Point Cloud Visualization**: Efficient rendering of point cloud data from ROS topics such as `/acc_map`.
- **Odometry Visualization**: Displays odometry data overlay on images for debugging and analysis.
- **Camera Image Display**: Supports camera image streams for forward, down, and corner cameras.
- **Text Overlay**: Renders text overlays such as drone status and system state for easy diagnostics.
- **Customizable Parameters**: Fine-tune rendering parameters such as text size, camera height, field of view, and more.
- **Headless Operation**: Designed specifically for environments where a GUI is not available.

## Configuration

The **headless_vis** package allows you to configure various parameters through the `param.yaml` file. Here are the key configurable parameters:

### General Settings:

- **frequency**: Controls the visualization update frequency in Hz.  
  Example: `frequency: 10`

- **my_ip**: Specifies the IP address of the node.  
  Example: `my_ip: 10.200.1.113`

### Text and Image Settings:

- **text_size_scale**: Adjusts the text size for rendering.  
  Example: `text_size_scale: 1.5` (typical: 1.5)
  
- **text_line_spacing**: Controls the spacing between lines of text.  
  Example: `text_line_spacing: 50` (typical: 50)

- **image_width** and **image_height**: Define the resolution of the output images.  
  Example: `image_width: 1920`, `image_height: 1080`

- **corner_image_width** and **corner_image_height**: Set the resolution for corner images.  
  Example: `corner_image_width: 240`, `corner_image_height: 240`

### Camera Settings:

- **virtual_camera_height**: Defines the height of the virtual camera.  
  Example: `virtual_camera_height: 75` (typical: 75 m)

- **virtual_camera_fov**: Sets the field of view for the virtual camera.  
  Example: `virtual_camera_fov: 60` (typical: 60°)

- **virtual_camera_aspect_ratio**: Defines the aspect ratio of the virtual camera.  
  Example: `virtual_camera_aspect_ratio: 1.0` (typical: 1.0)

- **virtual_camera_is_following**: Determines whether the virtual camera follows the drone.  
  Example: `virtual_camera_is_following: true` (typical: true)

### Point Cloud Settings:

- **pointcloud_downsample_factor**: Controls the number of points skipped during point cloud rendering.  
  Example: `pointcloud_downsample_factor: 8.0` (typical: 2.0)

- **pointcloud_max_z_height**: Sets the maximum z-height for color scaling of point clouds.  
  Example: `pointcloud_max_z_height: 25` (anything above this height will be rendered as green)

### Axis and Path Settings:

- **global_axis_length** and **global_axis_thickness**: Set the length and thickness of the global axis.  
  Example: `global_axis_length: 5.0`, `global_axis_thickness: 8.0`
  The length represents an actual 5 meters in the real world.

- **local_axis_length** and **local_axis_thickness**: Set the length and thickness of the local axis.  
  Example: `local_axis_length: 5.0`, `local_axis_thickness: 8.0`
  The length represents an actual 5 meters in the real world.


- **planned_path_thickness**: Controls the thickness of the planned path in the visualization.  
  Example: `planned_path_thickness: 8.0`

### ROS Topics:

- **pointcloud_topic**: Topic for point cloud data (e.g., `/acc_map`).
- **odom_topic**: Topic for odometry data (e.g., `/Odometry`).
- **drone_info_topic**: Topic for drone information (e.g., `/drone_info`).
- **system_state_topic**: Topic for system state (e.g., `/system_state`).
- **box_image_topic**: Topic for image data (e.g., `/box_image`).
- **forward_camera_topic**: Topic for forward-facing camera images (e.g., `/forward/usb_cam/image_raw`).
- **down_camera_topic**: Topic for downward-facing camera images (e.g., `/down/usb_cam/image_raw`).
- **planned_path_topic**: Topic for planned path (e.g., `/planned_path`).
- **output_image_topic**: Topic for the output visualization image (e.g., `visualization/image`).

## Usage

### Example Usage

Below is an example of how to use the **headless_vis** package to visualize point cloud data and odometry, while integrating HTTP server functionality using the **cpphttplib** library for communication:

```cpp
#include "headless_vis/HeadlessVisualizer.h"
#include <cpphttplib/httplib.h>

int main() {
    ros::init(argc, argv, "headless_visualizer_node");
    ros::NodeHandle nh;

    // Create the visualizer instance
    headless_vis::HeadlessVisualizer visualizer(nh)

    ros::spin();  // Keeps the node running and subscribing to topics
}
```

You can use `roslaunch headless_vis headless_vis.launch` to launch this node.


## Client side
The user needs to open `http://ip:8080` in the browser to do the visualization.

```html
<!-- index.html -->
<!DOCTYPE html>
<html lang="en">
  <head>
    <meta charset="UTF-8" />
    <meta name="viewport" content="width=device-width, initial-scale=1.0" />
    <title>RoFly Visualization</title>
    <style>
      body {
        margin: 0; /* Remove any default body margin */
        overflow: hidden; /* Hide any overflow outside the screen */
        background-color: #000;
      }
      .class-image {
        width: 100vw; /* Full viewport width */
        height: 100vh; /* Full viewport height */
        object-fit: fill; /* Scale the image to maintain aspect ratio */
        position: absolute;
        top: 0;
        left: 0;
      }
    </style>
  </head>
  <body>
    <img class="class-image" src="http://%1%:8080/visualization" />
    <script>
      let G_quality = 10;
      async function updateQuality() {
        const startTime = Date.now();
        try {
          const response = await fetch("http://%2%:8080/ping");

          // If the fetch was successful
          if (response.ok) {
            const endTime = Date.now();
            const rtt = endTime - startTime; // RTT in ms

            // Based on the RTT, return the quality level
            if (rtt < 50) {
              G_quality = 90; // High-quality for fast connections
            } else if (rtt < 150) {
              G_quality =  70; // Medium-quality for stable connections
            } else if (rtt < 300) {
              G_quality = 50; // Lower-quality for slower connections
            } else {
              G_quality = 10; // Very low quality for poor connections
            }
          } else {
            console.error("Failed to ping. HTTP Error:", response.status);
          }
        } catch (error) {
          console.error("Error ping:", error);
        }
      }
      async function reloadImage() {
        const img = document.getElementsByClassName("class-image")[0];

        // Check if the image element exists
        if (!img) {
          console.error("Image element not found");
          return;
        }

        try {
          // Fetch the image as a Blob
          const response = await fetch("http://%3%:8080/visualization?quality=" + G_quality);

          if (response.ok) {
            // Convert the response to a Blob (binary data)
            const imageBlob = await response.blob();

            // Create a local URL for the Blob
            const imageObjectURL = URL.createObjectURL(imageBlob);

            // Revoke the old object URL to free up memory
            URL.revokeObjectURL(img.src);

            // Update the img src with the new object URL
            img.src = imageObjectURL;
          } else {
            console.error("Failed to fetch image:", response.statusText);
          }
        } catch (error) {
          console.error("Error fetching image:", error);
        }
      }

      // Wait until the DOM is fully loaded before setting up the interval
      window.onload = function () {
        // Reload the image every 1000 ms (1 second)
        setInterval(reloadImage, 1000 / 10);
        setInterval(updateQuality, 1000);
      };
    </script>
  </body>
</html>
```

The RoFly Visualization page visualizes images on a full-screen canvas. The image is fetched from a server and rendered using an `<img>` element that adjusts to fill the entire viewport. The image's quality dynamically adjusts based on network performance (Round Trip Time - RTT) to optimize the viewing experience.

- Image Rendering: The image is loaded in full-screen mode, with its quality adjusted based on the network speed.
- Quality Adjustment: The quality is updated every second based on the RTT measured by sending a "ping" to the server.
  - <50ms: Set quality to 90% (high quality).
  - 50-150ms: Set quality to 70% (medium quality).
  - 150-300ms: Set quality to 50% (low quality).
  - >300ms: Set quality to 10% (very low quality).
- Dynamic Image Updates: The image is refreshed at a fixed interval (10 FPS by default), based on the current network quality setting.