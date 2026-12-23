#!/usr/bin/env python3
import rospy
import cv2
import threading
from sensor_msgs.msg import CompressedImage
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import numpy as np

cv2.useOptimized()

class USBCamNode:
    def __init__(self, index, stop_event):
        self.index = index
        self.stop_event = stop_event
        self.bridge = CvBridge()
        self.camera_name = f"camera{index}"
        self.load_parameters()
        self.pipeline = self.build_pipeline()
        self.cap = cv2.VideoCapture(self.pipeline, cv2.CAP_GSTREAMER)
        if not self.cap.isOpened():
            rospy.logerr(f"Failed to open camera {self.index} with pipeline: {self.pipeline}")
            raise RuntimeError("Camera open failed")
        self.image_pub = rospy.Publisher(f"{self.camera_name}/image_raw/compressed", CompressedImage, queue_size=1)
        self.image_raw_pub = rospy.Publisher(f"{self.camera_name}/image_raw", Image, queue_size=1)

    def load_parameters(self):
        param_prefix = f"{self.camera_name}/"
        self.platform = rospy.get_param(f"~{param_prefix}platform", "jetson")
        self.device = rospy.get_param(f"~{param_prefix}device", f"/dev/video{self.index}")
        self.codec = rospy.get_param(f"~{param_prefix}codec", "mjpeg")
        self.width = rospy.get_param(f"~{param_prefix}width", 1920)
        self.height = rospy.get_param(f"~{param_prefix}height", 1080)
        self.framerate = rospy.get_param(f"~{param_prefix}framerate", 30)

    def build_pipeline(self):
        if self.codec == 'mjpeg':
            if self.platform == 'jetson':
                return (
                    f"v4l2src device={self.device} "
                    f"! image/jpeg,format=MJPG,width={self.width},height={self.height},framerate={self.framerate}/1 "
                    "! nvv4l2decoder mjpeg=1 "
                    "! nvvidconv "
                    "! appsink"
                )
            elif self.platform == 'rk3588':
                raise NotImplementedError("RK3588 platform not supported")  
            else:
                raise ValueError(f"Unsupported platform: {self.platform}")
        else:
            rospy.logerr(f"Unsupported codec: {self.codec}")
            raise ValueError(f"Unsupported codec: {self.codec}")

    def run(self):
        while not self.stop_event.is_set() and not rospy.is_shutdown():
            now_fps = self.cap.get(1)
            if (now_fps % 3 != 0):
                self.cap.grab()
                continue
            ret, frame = self.cap.read()
            if not ret:
                rospy.logerr(f"Camera {self.index} read failed")
                break
            try:
                if frame.ndim == 2:
                    frame = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
                elif frame.shape[2] == 4:
                    frame = cv2.cvtColor(frame, cv2.COLOR_BGRA2BGR)
                elif frame.shape[2] != 3:
                    rospy.logerr(f"Unsupported channels number: {frame.shape[2]}")
                    continue
                _, compressed_image = cv2.imencode('.jpg', frame)
                img_msg = CompressedImage()
                img_msg.header.stamp = rospy.Time.now()
                img_msg.header.frame_id = self.camera_name
                img_msg.format = "jpeg"
                img_msg.data = np.array(compressed_image).tobytes()
                self.image_pub.publish(img_msg)

                img_raw_msg = self.bridge.cv2_to_imgmsg(frame, "bgr8")
                img_raw_msg.header.stamp = rospy.Time.now()
                img_raw_msg.header.frame_id = self.camera_name
                self.image_raw_pub.publish(img_raw_msg)
            except Exception as e:
                rospy.logerr(f"Error processing frame: {e}")

def main():
    rospy.init_node('gstreamer_usb_cam')
    stop_event = threading.Event()
    cam0, cam1 = None, None

    try:
        cam0 = USBCamNode(0, stop_event) # Can change the index here /dev/video2 <-> USBCamNode(2, stop_event)
        cam1 = USBCamNode(2, stop_event)
    except Exception as e:
        rospy.logerr(f"Camera initialization failed: {e}")
        return

    t0 = threading.Thread(target=cam0.run)
    t1 = threading.Thread(target=cam1.run)
    t0.start()
    t1.start()

    def shutdown_hook():
        stop_event.set()
        if cam0:
            cam0.cap.release()
        if cam1:
            cam1.cap.release()

    rospy.on_shutdown(shutdown_hook)
    rospy.spin()

    t0.join()
    t1.join()
    rospy.loginfo("Node shutdown")

if __name__ == '__main__':
    main()
