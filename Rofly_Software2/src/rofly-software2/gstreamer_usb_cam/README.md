# ROS GStreamer USB Camera Node Documentation

## Overview
This ROS node captures video streams from USB cameras using GStreamer pipelines and publishes them as ROS Image messages. It supports multiple cameras running in parallel threads and is optimized for NVIDIA Jetson platforms.

## Features
- Dual camera support with separate threads
- Configurable GStreamer pipelines
- Dynamic parameter loading via ROS parameters
- Graceful shutdown handling
- MJPEG decoding optimized for Jetson hardware

## Node Name
`gstreamer_usb_cam`

## Published Topics
- `camera0/image_raw` (sensor_msgs/Image)
- `camera1/image_raw` (sensor_msgs/Image)

## Parameters

### Camera-Specific Parameters
Replace `{camera_name}` with `camera{X}` (X can be any int corresponding to the device name):

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `~{camera_name}/platform` | string | "jetson" | Hardware platform ("jetson" or "rk3588") |
| `~{camera_name}/device` | string | "/dev/video{index}" | Video device path |
| `~{camera_name}/codec` | string | "mjpeg" | Input video codec (currently only MJPEG supported) |
| `~{camera_name}/width` | int | 1920 | Capture width in pixels |
| `~{camera_name}/height` | int | 1080 | Capture height in pixels |
| `~{camera_name}/framerate` | int | 30 | Capture framerate in Hz |

## GStreamer Pipeline (Jetson)
The default pipeline for MJPEG decoding on Jetson:
```bash
v4l2src device=/dev/videoX ! image/jpeg,format=MJPG,width=W,height=H,framerate=F/1 
! nvv4l2decoder mjpeg=1 
! nvvidconv 
! appsink
```
Where:

- X: Camera index

- W: Configured width

- H: Configured height

- F: Configured framerate

## Requirements
### Hardware
- NVIDIA Jetson platform (tested on Xavier/TX2 series)
- USB cameras supporting MJPEG encoding

### Software
- ROS (tested on Noetic)

- OpenCV 4.x with GStreamer support

- cv_bridge ROS package

- GStreamer plugins:

    - v4l2src

    - nvv4l2decoder

    - nvvidconv

    - appsink

## Usage
Launch the node:

```bash
rosrun your_package gstreamer_usb_cam.py
```
Configure parameters via launch file:

```xml
<launch>
    <node pkg="gstreamer_usb_cam" type="usb_cam_node.py" name="gstreamer_usb_cam" output="screen">
        <!-- Camera 0 Parameters -->
        <param name="camera0/device" value="/dev/video0" />
        <param name="camera0/codec" value="mjpeg" />
        <param name="camera0/width" value="1920" />
        <param name="camera0/height" value="1080" />
        <param name="camera0/framerate" value="30" />

        <!-- Camera 1 Parameters -->
        <param name="camera1/device" value="/dev/video1" />
        <param name="camera1/codec" value="mjpeg" />
        <param name="camera1/width" value="1920" />
        <param name="camera1/height" value="1080" />
        <param name="camera1/framerate" value="30" />
    </node>
</launch>
```
## Threading Model
```mermaid
graph TD
    Main[Main Thread] -->|Starts| Thread0[Camera 0 Thread]
    Main -->|Starts| Thread1[Camera 1 Thread]
    Thread0 -->|Publishes| Topic0[camera0/image_raw]
    Thread1 -->|Publishes| Topic1[camera1/image_raw]
```
## Shutdown Behavior
1. ROS shutdown signal received

2. Stop event set for all camera threads

3. Camera resources released

4. Threads joined

5. Node exits cleanly

## Error Handling
- Camera open failures terminate node initialization

- Frame read errors stop individual camera streams

- Image conversion errors logged without stopping acquisition

## Limitations
- RK3588 platform not implemented

- Only MJPEG codec currently supported

- Fixed to two cameras (modifiable in code)

- No calibration or distortion support

## Example Diagnostic Tools
```bash
# View camera topics
rostopic hz camera0/image_raw

# Display camera stream
rosrun image_view image_view image:=camera0/image_raw
```
## Troubleshooting
### Camera fails to open:

1. Verify device path exists (ls /dev/video*)

2. Check camera supports MJPEG format:

```bash
v4l2-ctl -d /dev/video0 --list-formats
Verify user has video device permissions
```

### GStreamer pipeline errors:

1. Test pipeline directly with gst-launch-1.0

2. Verify all GStreamer plugins are installed

3. Check for hardware acceleration compatibility

