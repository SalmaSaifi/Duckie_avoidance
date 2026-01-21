#!/usr/bin/env python3
"""
Object Detection Node with Avoidance.

This overrides the recipe's object_detection_node to implement
avoidance instead of stopping.
"""

import cv2
import numpy as np
import rospy

from duckietown.dtros import DTROS, NodeType, TopicType
from duckietown_msgs.msg import Twist2DStamped, EpisodeStart
from cv_bridge import CvBridge
from sensor_msgs.msg import CompressedImage

from nn_model.constants import IMAGE_SIZE
from nn_model.model import Wrapper

from solution.integration_activity import (
    NUMBER_FRAMES_SKIPPED,
    filter_by_classes,
    filter_by_scores,
    filter_by_bboxes,
)


class ObjectDetectionNode(DTROS):
    def __init__(self, node_name):
        super(ObjectDetectionNode, self).__init__(node_name=node_name, node_type=NodeType.PERCEPTION)
        self.initialized = False
        self.log("Initializing ObjectDetectionNode with AVOIDANCE!")
        
        self.veh = rospy.get_namespace().strip("/")
        
        # Publishers
        car_cmd_topic = f"/{self.veh}/joy_mapper_node/car_cmd"
        self.pub_car_cmd = rospy.Publisher(
            car_cmd_topic,
            Twist2DStamped,
            queue_size=1,
            dt_topic_type=TopicType.CONTROL
        )
        
        self.pub_detections_image = rospy.Publisher(
            "~image/compressed",
            CompressedImage,
            queue_size=1,
            dt_topic_type=TopicType.DEBUG
        )
        
        # Subscribers
        rospy.Subscriber(
            f"/{self.veh}/episode_start",
            EpisodeStart,
            self.cb_episode_start,
            queue_size=1
        )
        
        self.sub_image = rospy.Subscriber(
            f"/{self.veh}/camera_node/image/compressed",
            CompressedImage,
            self.image_cb,
            buff_size=10000000,
            queue_size=1,
        )
        
        self.bridge = CvBridge()
        
        # Parameters
        self.v_cruise = rospy.get_param("~speed", 0.4)
        self.v_avoid = 0.2
        self._debug = rospy.get_param("~debug", False)
        
        # YOLO model
        aido_eval = rospy.get_param("~AIDO_eval", False)
        self.log("AIDO EVAL VAR: " + str(aido_eval))
        self.log("Starting model loading!")
        self.model_wrapper = Wrapper(aido_eval)
        self.log("Finished model loading!")
        
        # State
        self.avoid_duckies = False
        self.frame_id = 0
        self.last_omega = 0.0
        
        self.initialized = True
        self.log("Initialized with AVOIDANCE mode!")
    
    def cb_episode_start(self, msg):
        self.avoid_duckies = False
        self.last_omega = 0.0
    
    def image_cb(self, image_msg):
        if not self.initialized:
            return
        
        # Frame skipping
        self.frame_id += 1
        self.frame_id = self.frame_id % (1 + NUMBER_FRAMES_SKIPPED())
        if self.frame_id != 0:
            # Continue with last command
            self.pub_car_cmd_avoidance(self.avoid_duckies, self.last_omega, image_msg.header)
            return
        
        # Decode image
        try:
            bgr = self.bridge.compressed_imgmsg_to_cv2(image_msg)
        except ValueError as e:
            self.logerr(f"Could not decode image: {e}")
            return
        
        rgb = bgr[..., ::-1]
        H, W = rgb.shape[:2]
        
        # Resize for YOLO
        rgb_resized = cv2.resize(rgb, (IMAGE_SIZE, IMAGE_SIZE))
        
        # Run YOLO
        bboxes, classes, scores = self.model_wrapper.predict(rgb_resized)
        
        # Filter detections
        detected_bboxes = []
        for i, (bbox, cls, score) in enumerate(zip(bboxes, classes, scores)):
            if not filter_by_classes(int(cls)):
                continue
            if not filter_by_scores(float(score)):
                continue
            if not filter_by_bboxes(tuple(map(int, bbox))):
                continue
            
            # Scale bbox to original size
            scale_x = W / IMAGE_SIZE
            scale_y = H / IMAGE_SIZE
            scaled_bbox = [
                bbox[0] * scale_x,
                bbox[1] * scale_y,
                bbox[2] * scale_x,
                bbox[3] * scale_y
            ]
            detected_bboxes.append((scaled_bbox, int(cls)))
        
        # Decide avoidance
        if len(detected_bboxes) > 0:
            # Compute omega based on duckie position
            omega = self._compute_avoidance_omega(detected_bboxes, W)
            self.avoid_duckies = True
            self.last_omega = omega
            self.log(f"Duckie detected! Avoiding with omega={omega:.2f}")
        else:
            self.avoid_duckies = False
            self.last_omega = 0.0
        
        # Publish command
        self.pub_car_cmd_avoidance(self.avoid_duckies, self.last_omega, image_msg.header)
        
        # Debug image
        if self._debug:
            self._publish_debug_image(rgb, detected_bboxes, H, W)
    
    def _compute_avoidance_omega(self, bboxes, image_width):
        """
        Compute steering based on duckie position.
        Duckie on left -> turn right (negative omega)
        Duckie on right -> turn left (positive omega)
        """
        center_x_sum = 0
        for bbox, _ in bboxes:
            x1, y1, x2, y2 = bbox
            center_x = (x1 + x2) / 2
            center_x_sum += center_x
        
        avg_center_x = center_x_sum / len(bboxes)
        
        # Normalize: left=-1, center=0, right=1
        normalized_x = (avg_center_x - image_width / 2) / (image_width / 2)
        
        # Invert and apply gain
        omega = normalized_x * 3.0
        
        return omega
    
    def pub_car_cmd_avoidance(self, avoid, omega, header):
        msg = Twist2DStamped()
        msg.header = header
        
        if avoid:
            msg.v = self.v_avoid
            msg.omega = omega
        else:
            msg.v = self.v_cruise
            msg.omega = 0.0
        
        self.pub_car_cmd.publish(msg)
    
    def _publish_debug_image(self, rgb, detected_bboxes, H, W):
        colors = {0: (0, 255, 255), 1: (0, 165, 255), 2: (0, 250, 0), 3: (0, 0, 255)}
        debug_img = rgb.copy()
        font = cv2.FONT_HERSHEY_SIMPLEX
        
        for bbox, cls in detected_bboxes:
            x1, y1, x2, y2 = map(int, bbox)
            color = colors.get(cls, (255, 255, 255))
            cv2.rectangle(debug_img, (x1, y1), (x2, y2), color, 2)
        
        # State text
        state = "AVOID" if self.avoid_duckies else "CRUISE"
        state_color = (0, 0, 255) if self.avoid_duckies else (0, 255, 0)
        cv2.putText(debug_img, f"State: {state}", (10, 30), font, 1, state_color, 2)
        
        bgr = debug_img[..., ::-1]
        msg = self.bridge.cv2_to_compressed_imgmsg(bgr)
        self.pub_detections_image.publish(msg)


if __name__ == "__main__":
    node = ObjectDetectionNode(node_name="object_detection_node")
    rospy.spin()
