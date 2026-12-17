#!/usr/bin/env python3
"""
YOLO detector node for the Polo robot.

Publishes:
  /object_detected (Bool)    True while the other robot is considered visible
  /object_error    (Float32) horizontal offset of the target, -1.0 (far left)
                             to +1.0 (far right), 0.0 = centered
"""

import rospy, rospkg, os
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float32
from ultralytics import YOLO
from cv_bridge import CvBridge
import traceback


class ObjectDetector:
    def __init__(self):
        rospy.init_node('yolo_detector')

        pkg_path = rospkg.RosPack().get_path('marco_polo')
        data_path = os.path.join(pkg_path, 'data')

        # Parameters (override with rosparam / launch file if needed)
        model_path = rospy.get_param('~model_path', os.path.join(data_path, 'best_ncnn_model'))
        self.conf_thresh = rospy.get_param('~conf_thresh', 0.2)
        self.imgsz = rospy.get_param('~imgsz', 416)
        self.miss_limit = rospy.get_param('~miss_limit', 2)       # frames before "lost"
        self.error_alpha = rospy.get_param('~error_alpha', 0.5)   # 1.0 = no smoothing

        self.bridge = CvBridge()
        self.model = YOLO(model_path)

        # Warm up so the first real frame isn't slow
        try:
            import numpy as np
            self.model(np.zeros((self.imgsz, self.imgsz, 3), dtype='uint8'),
                       imgsz=self.imgsz, verbose=False)
        except Exception as e:
            rospy.logwarn("Model warm-up failed: %s", e)

        # State
        self.detected = False
        self.miss_count = 0
        self.error = 0.0

        self.detected_pub = rospy.Publisher('/object_detected', Bool, queue_size=1)
        self.error_pub = rospy.Publisher('/object_error', Float32, queue_size=1)

        # queue_size=1 + large buff_size drops stale frames instead of lagging
        self.image_sub = rospy.Subscriber('/usb_cam_node/image_raw', Image,
                                          self.image_callback,
                                          queue_size=1, buff_size=2**24)

        rospy.loginfo("YOLO detector ready (model: %s)", model_path)

    def image_callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            width = frame.shape[1]

            results = self.model(frame, imgsz=self.imgsz,
                                 conf=self.conf_thresh, verbose=False)

            # Pick the highest-confidence box across all results
            best_conf = 0.0
            best_x = None
            for result in results:
                for box in result.boxes:
                    conf = float(box.conf[0])
                    if conf > best_conf:
                        best_conf = conf
                        best_x = float(box.xywh[0][0])

            if best_x is not None:
                raw_error = (best_x - width / 2.0) / (width / 2.0)
                if self.detected:
                    # Smooth only while tracking; snap on first sighting
                    self.error = (self.error_alpha * raw_error
                                  + (1.0 - self.error_alpha) * self.error)
                else:
                    self.error = raw_error
                self.detected = True
                self.miss_count = 0
            else:
                # Hysteresis: tolerate a few missed frames before declaring lost
                self.miss_count += 1
                if self.miss_count >= self.miss_limit:
                    self.detected = False
                    self.error = 0.0
                # else: keep last detected state and last error

            self.detected_pub.publish(self.detected)
            self.error_pub.publish(self.error)

        except Exception as e:
            rospy.logerr("Vision Detection Error: %s\n%s", e, traceback.format_exc())


if __name__ == '__main__':
    try:
        ObjectDetector()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
